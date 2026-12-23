"""
중앙 관제 상태 머신 (FactoryCoordinator).

PDF 4~6페이지의 전체 물류 공정 및 ROS 2 Action 기반 순차 제어를 구현합니다:
  IDLE
   -> DETECTING (Depth 카메라 인식 + Dobot 좌표 변환)
   -> DOBOT_PICK_PLACE (Dobot 피킹 및 컨베이어 시작점 적재)
   -> RAIL_TRANSFER (컨베이어 벨트 이송)
   -> [선택] TURTLEBOT_OUTBOUND (1번 이동: start -> point1 -> point2 -> goal, 도착 확인)
   -> SOARM_SORT (SO-ARM ACT/Diffusion 모방학습 추론 트리거 및 적재)
   -> [선택] TURTLEBOT_DELIVERY (2번 복귀: goal -> point2 -> point1 -> start, 복귀 확인)
   -> [다음 사이클: DETECTING -> DOBOT_PICK_PLACE ...] -> COMPLETED

실패/타임아웃/장비 미준비 시 즉시 후속 공정을 중단하고 ERROR로 전환하며,
사용자 비상 정지 시 모든 장비에 emergency_stop()을 전송하고 ABORTED로 전환합니다.
"""

from __future__ import annotations

import asyncio
import time
from collections import deque
from collections.abc import Awaitable, Callable
from typing import Any

from adapters.base import AdapterBundle
from config import ServerConfig
from core.calibration import (
    WorkspaceRangeError,
    calibration_manager,
    camera_to_dobot,
    is_calibrated,
    pose_m_to_dobot_mm,
)
from models.schemas import (
    CoordinatorStatus,
    JobRecord,
    LogEntry,
    Pose3D,
    TargetColor,
    TriggerSource,
    WorkflowRequest,
    WorkflowState,
    utc_now_iso,
)

BroadcastFn = Callable[[dict[str, Any]], Awaitable[None]]


class WorkflowConflictError(RuntimeError):
    """이미 공정이 실행 중이거나 복구(Reset)가 필요한 상태에서 새 작업을 시작하려 할 때."""


class FactoryCoordinator:
    def __init__(
        self,
        cfg: ServerConfig,
        adapters: AdapterBundle,
        broadcast_fn: BroadcastFn | None = None,
        robodk_twin: Any | None = None,
    ) -> None:
        self.cfg = cfg
        self.adapters = adapters
        self._broadcast_fn = broadcast_fn
        self.robodk_twin = robodk_twin

        self.state: WorkflowState = WorkflowState.IDLE
        self.active_job_id: str | None = None
        self.active_source: TriggerSource | None = None
        self.target_color: TargetColor | None = None
        self.current_step_message: str = "대기 중 (음성 LLM JSON 또는 웹 버튼 입력 대기)"
        self.camera_pose: Pose3D | None = None
        self.dobot_pose: Pose3D | None = None
        self.last_error: str | None = None
        self.updated_at: str = utc_now_iso()

        self.logs: deque[LogEntry] = deque(maxlen=200)
        self.history: deque[JobRecord] = deque(maxlen=50)

        self._lock = asyncio.Lock()
        self._task: asyncio.Task[None] | None = None

    def set_broadcaster(self, broadcast_fn: BroadcastFn) -> None:
        self._broadcast_fn = broadcast_fn

    def get_status(self) -> CoordinatorStatus:
        return CoordinatorStatus(
            state=self.state,
            active_job_id=self.active_job_id,
            active_source=self.active_source,
            target_color=self.target_color,
            current_step_message=self.current_step_message,
            camera_pose=self.camera_pose,
            dobot_pose=self.dobot_pose,
            dobot_pose_mm=pose_m_to_dobot_mm(self.dobot_pose) if self.dobot_pose else None,
            enable_turtlebot_step=self.cfg.enable_turtlebot_step,
            adapter_modes=self.adapters.modes_summary(),
            last_error=self.last_error,
            updated_at=self.updated_at,
        )

    def get_logs(self, limit: int = 80) -> list[LogEntry]:
        items = list(self.logs)
        return items[-limit:]

    def get_history(self, limit: int = 20) -> list[JobRecord]:
        items = list(self.history)
        return list(reversed(items[-limit:]))

    async def _emit_log(self, level: str, stage: str, message: str) -> None:
        entry = LogEntry(level=level, stage=stage, message=message)
        self.logs.append(entry)
        self.current_step_message = message
        self.updated_at = entry.timestamp
        if self._broadcast_fn:
            await self._broadcast_fn(
                {
                    "type": "log",
                    "log": entry.model_dump(),
                    "status": self.get_status().model_dump(),
                }
            )

    async def _set_state(self, new_state: WorkflowState, message: str, level: str = "INFO") -> None:
        self.state = new_state
        await self._emit_log(level, new_state.value, message)

    async def start_workflow(self, req: WorkflowRequest) -> CoordinatorStatus:
        """새 물류 공정을 비동기 백그라운드 태스크로 시작합니다."""
        async with self._lock:
            if self.state in {WorkflowState.ERROR, WorkflowState.ABORTED}:
                raise WorkflowConflictError(
                    f"현재 상태가 {self.state.value}입니다. 안전 확인 후 Reset 버튼을 눌러 IDLE로 복귀하세요."
                )
            if self._task is not None and not self._task.done():
                raise WorkflowConflictError(
                    f"이미 작업({self.active_job_id})이 진행 중입니다. (현재 단계: {self.state.value})"
                )

            self.active_job_id = req.job_id
            self.active_source = req.source
            self.target_color = req.target_color
            self.camera_pose = None
            self.dobot_pose = None
            self.last_error = None

            source_label = "Whisper+LLM JSON" if req.source == TriggerSource.LLM else "웹 수동 버튼"
            extra = f" | 원문: \"{req.raw_text}\"" if req.raw_text else ""
            await self._emit_log(
                "INFO",
                "SYSTEM",
                f"작업 수락 [{req.job_id}] — 입력: {source_label}, 대상: {req.target_color.value}, 수량: {req.quantity}{extra}",
            )
            self._task = asyncio.create_task(self._run_pipeline(req), name=f"workflow-{req.job_id}")
            return self.get_status()

    async def abort(self, reason: str = "사용자 비상 정지 요청") -> CoordinatorStatus:
        """진행 중인 공정을 즉시 취소하고 모든 장비에 정지 신호를 전송합니다."""
        async with self._lock:
            self.last_error = reason
            task = self._task
            if task and not task.done():
                task.cancel()
                try:
                    await asyncio.wait_for(asyncio.shield(task), timeout=1.0)
                except (asyncio.CancelledError, asyncio.TimeoutError):
                    pass

            await self._stop_all_devices()
            await self._set_state(WorkflowState.ABORTED, f"비상 정지 완료: {reason}", level="WARN")
            return self.get_status()

    async def reset(self) -> CoordinatorStatus:
        """ERROR / ABORTED / COMPLETED 상태에서 대기(IDLE) 상태로 복귀합니다."""
        async with self._lock:
            if self._task is not None and not self._task.done():
                raise WorkflowConflictError("공정이 실행 중입니다. 먼저 비상 정지(ABORT)를 실행하세요.")

            self.active_job_id = None
            self.active_source = None
            self.target_color = None
            self.camera_pose = None
            self.dobot_pose = None
            self.last_error = None
            await self._set_state(
                WorkflowState.IDLE,
                "시스템 초기화 완료 — 새 명령 대기 중",
                level="INFO",
            )
            return self.get_status()

    async def set_turtlebot_enabled(self, enabled: bool) -> CoordinatorStatus:
        self.cfg.enable_turtlebot_step = enabled
        label = "활성화(7단계 왕복: 출발+SO-ARM+복귀)" if enabled else "비활성화(SO-ARM 분류 후 완료)"
        await self._emit_log("INFO", "CONFIG", f"TurtleBot 운반 단계 설정 변경: {label}")
        return self.get_status()

    async def _stop_all_devices(self) -> None:
        if self.robodk_twin is not None:
            try:
                self.robodk_twin.emergency_stop()
            except Exception:
                pass
        await asyncio.gather(
            self.adapters.dobot.emergency_stop(),
            self.adapters.rail.emergency_stop(),
            self.adapters.soarm.emergency_stop(),
            self.adapters.turtlebot.emergency_stop(),
            return_exceptions=True,
        )

    async def _run_with_twin(self, device_coro: Awaitable[Any], twin_coro: Awaitable[Any] | None) -> Any:
        """실제 장비 작업과 RoboDK 디지털 트윈 애니메이션을 병렬 실행하되 트윈 실패는 무시합니다."""
        if twin_coro is None or self.robodk_twin is None or not getattr(self.robodk_twin, "enabled", False):
            if asyncio.iscoroutine(twin_coro):
                twin_coro.close()
            return await device_coro

        twin_task = asyncio.create_task(twin_coro)  # type: ignore[arg-type]
        try:
            dev_res = await device_coro
        except BaseException:
            if not twin_task.done():
                self.robodk_twin.emergency_stop()
                twin_task.cancel()
            raise
        if not twin_task.done():
            try:
                await twin_task
            except Exception:
                pass
        return dev_res

    async def _run_turtlebot_leg(
        self,
        route: str,
        job_id: str,
        goal_pose: Pose3D,
        stage_name: str,
        twin_coro: Awaitable[Any] | None,
    ) -> Any:
        """TurtleBot 왕복 한 구간(outbound/return)을 실행하며 미구현 어댑터는 deliver()로 폴백합니다."""

        async def _call_leg() -> Any:
            fb = lambda m: self._emit_log("INFO", stage_name, m)
            try:
                return await self.adapters.turtlebot.run_route(
                    route,
                    execute=True,
                    on_feedback=fb,
                )
            except NotImplementedError:
                return await self.adapters.turtlebot.deliver(
                    job_id=f"route:{route}:{job_id}",
                    goal_pose=goal_pose,
                    on_feedback=fb,
                )

        return await asyncio.wait_for(
            self._run_with_twin(_call_leg(), twin_coro),
            timeout=self.cfg.timeout_turtlebot_sec,
        )

    async def _run_pipeline(self, req: WorkflowRequest) -> None:
        started_iso = utc_now_iso()
        started_mono = time.monotonic()
        final_state = WorkflowState.COMPLETED
        err_msg: str | None = None

        try:
            for cycle in range(1, req.quantity + 1):
                prefix = f"[{cycle}/{req.quantity}] " if req.quantity > 1 else ""

                # =============================================================
                # STEP 02: Depth 카메라 물체 감지 + Dobot 좌표 변환
                # =============================================================
                await self._set_state(
                    WorkflowState.DETECTING,
                    f"{prefix}Depth 카메라로 물체({req.target_color.value}) 감지 요청 중...",
                )
                vision_res = await asyncio.wait_for(
                    self.adapters.vision.detect_object(
                        req.target_color,
                        on_feedback=lambda m: self._emit_log("INFO", WorkflowState.DETECTING.value, m),
                    ),
                    timeout=self.cfg.timeout_detect_sec,
                )
                if not vision_res.detected or vision_res.pose is None:
                    raise RuntimeError(f"물체 감지 실패: {vision_res.message}")

                self.camera_pose = vision_res.pose
                await self._emit_log(
                    "INFO",
                    WorkflowState.DETECTING.value,
                    (
                        f"{prefix}감지 성공 ({vision_res.color_label}) — 카메라 좌표: "
                        f"({vision_res.pose.x:.3f}, {vision_res.pose.y:.3f}, {vision_res.pose.z:.3f}) m "
                        f"[{vision_res.pose.frame_id}]"
                    ),
                )

                if not is_calibrated():
                    await self._emit_log(
                        "WARN",
                        WorkflowState.DETECTING.value,
                        "좌표 변환에 임시 더미 캘리브레이션 행렬(core/calibration.py)이 사용 중입니다.",
                    )

                dobot_pick_pose = camera_to_dobot(vision_res.pose, include_hover_offset=True)
                self.dobot_pose = dobot_pick_pose
                mm = pose_m_to_dobot_mm(dobot_pick_pose)
                await self._emit_log(
                    "INFO",
                    WorkflowState.DETECTING.value,
                    (
                        f"{prefix}Dobot 좌표 변환 완료: "
                        f"({dobot_pick_pose.x:.4f}, {dobot_pick_pose.y:.4f}, {dobot_pick_pose.z:.4f}) m "
                        f"= ({mm['x_mm']}, {mm['y_mm']}, {mm['z_mm']}) mm"
                    ),
                )

                if self.robodk_twin is not None and getattr(self.robodk_twin, "enabled", False):
                    try:
                        await self.robodk_twin.prepare_cycle(vision_res.color_label)
                    except Exception:
                        pass

                # =============================================================
                # STEP 03: Dobot Pick & Place -> 컨베이어 벨트 시작점 적재
                # =============================================================
                if not await self.adapters.dobot.is_ready():
                    raise RuntimeError("Dobot 장비가 준비 상태가 아닙니다.")

                rail_drop_pose = calibration_manager.get_conveyor_place_pose_m()
                await self._set_state(
                    WorkflowState.DOBOT_PICK_PLACE,
                    f"{prefix}Dobot Pick & Place 실행 중 (컨베이어 시작점 적재)...",
                )
                async def _on_dobot_fb(msg: str) -> None:
                    if self.robodk_twin is not None and hasattr(self.robodk_twin, "set_live_suction"):
                        if "GRASPING" in msg:
                            self.robodk_twin.set_live_suction(True, target_color=vision_res.color_label)
                        elif "RELEASING" in msg:
                            self.robodk_twin.set_live_suction(False, target_color=vision_res.color_label)
                    await self._emit_log("INFO", WorkflowState.DOBOT_PICK_PLACE.value, msg)

                dobot_res = await asyncio.wait_for(
                    self._run_with_twin(
                        self.adapters.dobot.pick_and_place(
                            job_id=req.job_id,
                            pick_pose=dobot_pick_pose,
                            place_pose=rail_drop_pose,
                            on_feedback=_on_dobot_fb,
                        ),
                        (
                            self.robodk_twin.run_dobot_pick_place(vision_res.color_label, include_place=True)
                            if self.robodk_twin is not None
                            else None
                        ),
                    ),
                    timeout=self.cfg.timeout_dobot_sec,
                )
                if not dobot_res.success:
                    raise RuntimeError(f"Dobot Pick & Place 실패: {dobot_res.message}")
                await self._emit_log("SUCCESS", WorkflowState.DOBOT_PICK_PLACE.value, f"{prefix}{dobot_res.message}")

                # =============================================================
                # STEP 04: 컨베이어 벨트(레일) 이송 -> SO-ARM 분류 구역 종점
                # =============================================================
                if not await self.adapters.rail.is_ready():
                    raise RuntimeError("컨베이어 레일이 준비 상태가 아닙니다.")

                await self._set_state(
                    WorkflowState.RAIL_TRANSFER,
                    f"{prefix}컨베이어 벨트 이송 중 (반대편 SO-ARM 분류 구역으로 이동)...",
                )
                rail_res = await asyncio.wait_for(
                    self._run_with_twin(
                        self.adapters.rail.transfer(
                            job_id=req.job_id,
                            target_zone="SOARM_SORT_ZONE",
                            on_feedback=lambda m: self._emit_log("INFO", WorkflowState.RAIL_TRANSFER.value, m),
                        ),
                        (
                            self.robodk_twin.run_rail_transfer(
                                vision_res.color_label,
                                move_waffle_to_dock=not self.cfg.enable_turtlebot_step,
                            )
                            if self.robodk_twin is not None
                            else None
                        ),
                    ),
                    timeout=self.cfg.timeout_rail_sec,
                )
                if not rail_res.success:
                    raise RuntimeError(f"컨베이어 벨트 이송 실패: {rail_res.message}")
                await self._emit_log("SUCCESS", WorkflowState.RAIL_TRANSFER.value, f"{prefix}{rail_res.message}")

                # =============================================================
                # STEP 04-B (설정값 ON/OFF): TurtleBot3 1번 이동 (start -> point1 -> point2 -> goal)
                # =============================================================
                if self.cfg.enable_turtlebot_step:
                    if not await self.adapters.turtlebot.is_ready():
                        raise RuntimeError("TurtleBot3가 대기/준비 상태가 아닙니다.")

                    dock_goal_pose = Pose3D(**self.cfg.turtlebot_dock_b_pose_m, frame_id="map")
                    await self._set_state(
                        WorkflowState.TURTLEBOT_OUTBOUND,
                        f"{prefix}TurtleBot3 1번 이동 중 (start → point1 → point2 → goal)...",
                    )
                    out_res = await self._run_turtlebot_leg(
                        route="outbound",
                        job_id=req.job_id,
                        goal_pose=dock_goal_pose,
                        stage_name=WorkflowState.TURTLEBOT_OUTBOUND.value,
                        twin_coro=(
                            self.robodk_twin.run_rail_transfer(None, move_waffle_to_dock=True)
                            if self.robodk_twin is not None
                            else None
                        ),
                    )
                    if not out_res.success:
                        raise RuntimeError(f"TurtleBot3 1번 이동(outbound) 실패: {out_res.message}")
                    await self._emit_log(
                        "SUCCESS",
                        WorkflowState.TURTLEBOT_OUTBOUND.value,
                        f"{prefix}TurtleBot3 1번 이동(start→goal) 완료 확인 → SO-ARM 적재 진행 ({out_res.message})",
                    )

                # =============================================================
                # STEP 05: SO-ARM 모방학습(ACT/Diffusion) 추론 트리거 및 적재
                # =============================================================
                if not await self.adapters.soarm.is_ready():
                    raise RuntimeError("SO-ARM 장비가 준비 상태가 아닙니다.")

                await self._set_state(
                    WorkflowState.SOARM_SORT,
                    f"{prefix}TurtleBot 도착 확인 -> SO-ARM(ACT/Diffusion) 추론 트리거 및 적재 중...",
                )
                soarm_res = await asyncio.wait_for(
                    self._run_with_twin(
                        self.adapters.soarm.trigger_sort(
                            job_id=req.job_id,
                            color_label=vision_res.color_label,
                            on_feedback=lambda m: self._emit_log("INFO", WorkflowState.SOARM_SORT.value, m),
                        ),
                        (
                            self.robodk_twin.run_soarm_sort(vision_res.color_label)
                            if self.robodk_twin is not None
                            else None
                        ),
                    ),
                    timeout=self.cfg.timeout_soarm_sec,
                )
                if not soarm_res.success:
                    raise RuntimeError(f"SO-ARM 분류/적재 실패: {soarm_res.message}")
                await self._emit_log("SUCCESS", WorkflowState.SOARM_SORT.value, f"{prefix}{soarm_res.message}")

                # =============================================================
                # STEP 06 (설정값 ON/OFF): TurtleBot3 2번 복귀 (goal -> point2 -> point1 -> start)
                # =============================================================
                if self.cfg.enable_turtlebot_step:
                    if not await self.adapters.turtlebot.is_ready():
                        raise RuntimeError("TurtleBot3가 대기/준비 상태가 아닙니다.")

                    home_pose = Pose3D(**self.cfg.turtlebot_home_pose_m, frame_id="map")
                    await self._set_state(
                        WorkflowState.TURTLEBOT_DELIVERY,
                        f"{prefix}TurtleBot3 2번 복귀 이동 중 (goal → point2 → point1 → start)...",
                    )
                    tb_res = await self._run_turtlebot_leg(
                        route="return",
                        job_id=req.job_id,
                        goal_pose=home_pose,
                        stage_name=WorkflowState.TURTLEBOT_DELIVERY.value,
                        twin_coro=(
                            self.robodk_twin.run_turtlebot_return()
                            if self.robodk_twin is not None
                            else None
                        ),
                    )
                    if not tb_res.success:
                        raise RuntimeError(f"TurtleBot3 2번 복귀(return) 실패: {tb_res.message}")
                    next_note = (
                        " → 다음 사이클 Dobot 피킹 시작"
                        if cycle < req.quantity
                        else ""
                    )
                    await self._emit_log(
                        "SUCCESS",
                        WorkflowState.TURTLEBOT_DELIVERY.value,
                        f"{prefix}TurtleBot3 2번 복귀(goal→start) 완료{next_note} ({tb_res.message})",
                    )
                else:
                    await self._emit_log(
                        "INFO",
                        "SYSTEM",
                        f"{prefix}TurtleBot 왕복 단계가 설정에서 비활성화되어 생략합니다.",
                    )

            duration = round(time.monotonic() - started_mono, 2)
            await self._set_state(
                WorkflowState.COMPLETED,
                f"전체 물류 공정 완료 [{req.job_id}] (소요 시간: {duration}초)",
                level="SUCCESS",
            )
        except asyncio.CancelledError:
            final_state = WorkflowState.ABORTED
            err_msg = self.last_error or "작업이 취소되었습니다."
            raise
        except asyncio.TimeoutError:
            final_state = WorkflowState.ERROR
            err_msg = f"단계 타임아웃 발생 (현재 단계: {self.state.value})"
            self.last_error = err_msg
            await self._stop_all_devices()
            await self._set_state(WorkflowState.ERROR, err_msg, level="ERROR")
        except WorkspaceRangeError as exc:
            final_state = WorkflowState.ERROR
            err_msg = str(exc)
            self.last_error = err_msg
            await self._set_state(WorkflowState.ERROR, f"안전 영역 초과: {err_msg}", level="ERROR")
        except Exception as exc:
            final_state = WorkflowState.ERROR
            err_msg = str(exc)
            self.last_error = err_msg
            await self._stop_all_devices()
            await self._set_state(WorkflowState.ERROR, f"공정 오류 발생: {err_msg}", level="ERROR")
        finally:
            duration = round(time.monotonic() - started_mono, 2)
            self.history.append(
                JobRecord(
                    job_id=req.job_id,
                    source=req.source,
                    target_color=req.target_color,
                    raw_text=req.raw_text,
                    final_state=final_state,
                    camera_pose=self.camera_pose,
                    dobot_pose=self.dobot_pose,
                    started_at=started_iso,
                    finished_at=utc_now_iso(),
                    duration_sec=duration,
                    error_message=err_msg,
                )
            )
            if self._broadcast_fn:
                await self._broadcast_fn(
                    {
                        "type": "history_update",
                        "history": [rec.model_dump() for rec in self.get_history()],
                        "status": self.get_status().model_dump(),
                    }
                )
