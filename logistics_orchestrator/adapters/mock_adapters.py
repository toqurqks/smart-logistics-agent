"""
Mock(모의/가상) 장비 어댑터 구현체.

실제 Dobot, 컨베이어 벨트, SO-ARM, TurtleBot, Depth 카메라가 연결되지 않은 환경에서도
전체 통신 흐름, 상태 머신, 좌표 변환, 웹 대시보드, 예외/비상정지 동작을
실제처럼 시뮬레이션하고 검증할 수 있게 해줍니다.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass

from adapters.base import (
    DobotAdapter,
    FeedbackCallback,
    RailAdapter,
    SoArmAdapter,
    TurtleBotAdapter,
    VisionAdapter,
)
from core.calibration import WorkspaceRangeError, camera_to_dobot, pose_m_to_dobot_mm
from models.schemas import (
    DetectedObjectInfo,
    MockSimulationConfig,
    Pose3D,
    StepActionResult,
    TargetColor,
    VisionDetectResult,
    VisionInspectionResponse,
    VisionRuntimeConfig,
    VisionRuntimeConfigUpdate,
    utc_now_iso,
)


@dataclass
class MockRuntimeState:
    """웹 UI에서 실시간으로 조정 가능한 Mock 시뮬레이션 파라미터."""

    config: MockSimulationConfig


async def _simulate_work(
    total_sec: float,
    messages: list[str],
    on_feedback: FeedbackCallback | None,
) -> None:
    """단계 진행 피드백을 일정 간격으로 발행하며 대기 (취소 시 즉시 CancelledError 전파)."""
    if not messages:
        await asyncio.sleep(total_sec)
        return
    interval = max(total_sec / len(messages), 0.02)
    for msg in messages:
        if on_feedback:
            await on_feedback(msg)
        await asyncio.sleep(interval)


class MockVisionAdapter(VisionAdapter):
    mode = "mock"

    def __init__(self, runtime: MockRuntimeState) -> None:
        self.runtime = runtime
        self._detector_mode: str = "hybrid"
        self._roi_xyxy: list[int] | None = None
        self._show_depth: bool = False

    def _build_mock_objects(self, target_color: TargetColor) -> list[DetectedObjectInfo]:
        cfg = self.runtime.config
        if cfg.fail_stage == "DETECTING":
            return []

        specs: list[tuple[str, str, float, float, float, list[int]]] = []
        if target_color in {TargetColor.ALL, TargetColor.RED}:
            specs.append(
                (
                    "red_block",
                    "RED",
                    cfg.override_camera_x,
                    cfg.override_camera_y,
                    cfg.override_camera_z,
                    [260, 170, 330, 240],
                )
            )
        if target_color in {TargetColor.ALL, TargetColor.BLUE}:
            bx = cfg.override_camera_x if target_color == TargetColor.BLUE else round(cfg.override_camera_x - 0.06, 4)
            by = cfg.override_camera_y if target_color == TargetColor.BLUE else round(cfg.override_camera_y + 0.04, 4)
            specs.append(
                (
                    "blue_block",
                    "BLUE",
                    bx,
                    by,
                    cfg.override_camera_z,
                    [360, 240, 430, 310],
                )
            )

        objects: list[DetectedObjectInfo] = []
        for cls_name, color_lbl, cx, cy, cz, bbox in specs:
            cam_pose = Pose3D(
                x=cx,
                y=cy,
                z=cz,
                roll=0.0,
                pitch=0.0,
                yaw=0.0,
                frame_id="camera_color_optical_frame",
            )
            in_ws = True
            warn = None
            try:
                dob_pose = camera_to_dobot(cam_pose, enforce_workspace_limits=True)
            except WorkspaceRangeError as exc:
                in_ws = False
                warn = str(exc)
                dob_pose = camera_to_dobot(cam_pose, enforce_workspace_limits=False)

            objects.append(
                DetectedObjectInfo(
                    class_name=cls_name,
                    color_label=color_lbl,
                    confidence=0.97 if color_lbl == "RED" else 0.94,
                    bbox_xyxy=bbox,
                    center_px=[(bbox[0] + bbox[2]) // 2, (bbox[1] + bbox[3]) // 2],
                    camera_pose=cam_pose,
                    dobot_pose=dob_pose,
                    dobot_pose_mm=pose_m_to_dobot_mm(dob_pose),
                    in_workspace=in_ws,
                    workspace_warning=warn,
                    source="mock",
                    valid_depth_pixels=121,
                )
            )
        return objects

    async def inspect_scene(
        self,
        target_color: TargetColor = TargetColor.ALL,
        *,
        refresh: bool = True,
    ) -> VisionInspectionResponse:
        objs = self._build_mock_objects(target_color)
        return VisionInspectionResponse(
            adapter_mode=self.mode,
            target_color=target_color.value,
            detector_mode=self._detector_mode,
            roi_xyxy=self._roi_xyxy,
            count=len(objs),
            objects=objs,
            captured_at=utc_now_iso(),
            message=(
                f"[Mock Vision] 가상 시야 내 {len(objs)}개 물체 탐지됨"
                if objs
                else "[Mock Vision] 강제 실패(DETECTING) 설정으로 탐지 물체 없음"
            ),
        )

    async def get_snapshot_jpeg(
        self,
        target_color: TargetColor = TargetColor.ALL,
        *,
        refresh: bool = True,
        show_depth: bool | None = None,
    ) -> bytes | None:
        try:
            import cv2
            import numpy as np
        except ImportError:
            return None

        canvas = np.full((480, 640, 3), (24, 34, 54), dtype=np.uint8)
        # 가상 작업 매트 격자
        for gx in range(40, 640, 40):
            cv2.line(canvas, (gx, 32), (gx, 479), (38, 52, 78), 1)
        for gy in range(40, 480, 40):
            cv2.line(canvas, (0, gy), (639, gy), (38, 52, 78), 1)

        if self._roi_xyxy and len(self._roi_xyxy) == 4:
            x1, y1, x2, y2 = self._roi_xyxy
            cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 220, 120), 2)
            cv2.putText(canvas, "ROI", (x1 + 6, max(48, y1 + 18)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 120), 1)

        objs = self._build_mock_objects(target_color)
        for obj in objs:
            x1, y1, x2, y2 = obj.bbox_xyxy
            bgr = (55, 65, 235) if obj.color_label == "RED" else (235, 130, 55)
            cv2.rectangle(canvas, (x1, y1), (x2, y2), bgr, -1)
            cv2.rectangle(canvas, (x1, y1), (x2, y2), (255, 255, 255), 2)
            cx, cy = obj.center_px
            cv2.circle(canvas, (cx, cy), 4, (0, 255, 0), -1)
            cv2.putText(
                canvas,
                f"[{obj.color_label}] {obj.class_name} {obj.confidence:.2f}",
                (max(8, x1 - 10), max(46, y1 - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )
            p = obj.camera_pose
            cv2.putText(
                canvas,
                f"X:{p.x:+.3f} Y:{p.y:+.3f} Z:{p.z:.3f}m",
                (max(8, x1 - 10), min(470, y2 + 18)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.46,
                (167, 243, 208),
                1,
                cv2.LINE_AA,
            )

        cv2.rectangle(canvas, (0, 0), (640, 28), (12, 18, 32), -1)
        cv2.putText(
            canvas,
            f"MOCK CAMERA PREVIEW | Target:{target_color.value} | Detected:{len(objs)}",
            (10, 19),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (180, 220, 255),
            1,
            cv2.LINE_AA,
        )
        ok, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        return bytes(buf.tobytes()) if ok else None

    def get_vision_config(self) -> VisionRuntimeConfig:
        return VisionRuntimeConfig(
            adapter_mode=self.mode,
            detector_mode=self._detector_mode,
            roi_xyxy=self._roi_xyxy,
            show_depth=self._show_depth,
        )

    def update_vision_config(self, update: VisionRuntimeConfigUpdate) -> VisionRuntimeConfig:
        if update.detector_mode is not None:
            mode = update.detector_mode.strip().lower()
            if mode not in {"hybrid", "hsv", "yolo"}:
                raise ValueError(f"지원하지 않는 detector_mode입니다: {update.detector_mode}")
            self._detector_mode = mode
        if update.roi_xyxy is not None:
            if len(update.roi_xyxy) == 0:
                self._roi_xyxy = None
            elif len(update.roi_xyxy) == 4 and update.roi_xyxy[2] > update.roi_xyxy[0] and update.roi_xyxy[3] > update.roi_xyxy[1]:
                self._roi_xyxy = [int(v) for v in update.roi_xyxy]
            else:
                raise ValueError("roi_xyxy는 [x1, y1, x2, y2] (x2>x1, y2>y1) 또는 빈 리스트 []여야 합니다.")
        if update.show_depth is not None:
            self._show_depth = bool(update.show_depth)
        return self.get_vision_config()

    async def detect_object(
        self,
        target_color: TargetColor,
        on_feedback: FeedbackCallback | None = None,
    ) -> VisionDetectResult:
        cfg = self.runtime.config
        await _simulate_work(
            cfg.step_delay_sec,
            [
                f"[Mock Vision] Depth 카메라 프레임 캡처 중 (목표 색상: {target_color.value})",
                "[Mock Vision] RGB-D 색상 세그멘테이션 및 3D 포인트 클라우드 중심점 계산 중...",
            ],
            on_feedback,
        )

        if cfg.fail_stage == "DETECTING":
            return VisionDetectResult(
                detected=False,
                color_label="NONE",
                pose=None,
                confidence=0.0,
                message="[Mock Vision] 강제 실패 시뮬레이션: 시야 내 목표 물체를 찾지 못했습니다.",
            )

        detected_color = "RED" if target_color == TargetColor.ALL else target_color.value
        pose = Pose3D(
            x=cfg.override_camera_x,
            y=cfg.override_camera_y,
            z=cfg.override_camera_z,
            roll=0.0,
            pitch=0.0,
            yaw=0.0,
            frame_id="camera_color_optical_frame",
        )
        return VisionDetectResult(
            detected=True,
            color_label=detected_color,
            pose=pose,
            confidence=0.97,
            message=f"[Mock Vision] {detected_color} 블록 감지 완료 (x={pose.x}, y={pose.y}, z={pose.z} m)",
        )


class MockDobotAdapter(DobotAdapter):
    mode = "mock"

    def __init__(self, runtime: MockRuntimeState) -> None:
        self.runtime = runtime
        self._mock_pose: dict[str, float] = {
            "x_mm": 200.0,
            "y_mm": 0.0,
            "z_mm": 80.0,
            "r_deg": 0.0,
            "j1_deg": 0.0,
            "j2_deg": 25.0,
            "j3_deg": 45.0,
            "j4_deg": 0.0,
        }
        self._suction_active: bool = False

    async def is_ready(self) -> bool:
        return True

    async def get_current_pose(self) -> dict[str, object]:
        return {
            "connected": True,
            "mode": self.mode,
            "port": "mock://dobot",
            **self._mock_pose,
        }

    async def set_suction(self, active: bool) -> dict[str, object]:
        self._suction_active = active
        return {"ok": True, "tool": "suction", "active": active}

    async def home(self) -> dict[str, object]:
        self._mock_pose.update({"x_mm": 200.0, "y_mm": 0.0, "z_mm": 80.0, "r_deg": 0.0})
        return {"ok": True, "message": "[Mock Dobot] 홈 복귀 완료", "pose": await self.get_current_pose()}

    async def execute_waypoints(
        self,
        waypoints: list[dict[str, object]],
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        cfg = self.runtime.config
        delay = max(0.02, cfg.step_delay_sec / max(1, len(waypoints)))
        for wp in waypoints:
            if on_feedback:
                await on_feedback(f"[Mock Dobot] {wp.get('name')}: {wp.get('command')}")
            if wp.get("motion") in {"MoveJ", "MoveL", "MoveC"}:
                self._mock_pose["x_mm"] = float(wp["x_mm"])  # type: ignore[arg-type]
                self._mock_pose["y_mm"] = float(wp["y_mm"])  # type: ignore[arg-type]
                self._mock_pose["z_mm"] = float(wp["z_mm"])  # type: ignore[arg-type]
                self._mock_pose["r_deg"] = float(wp.get("r_deg", 0.0))  # type: ignore[arg-type]
            elif wp.get("motion") == "IO_WAIT":
                self._suction_active = bool(wp.get("suction", False))
            await asyncio.sleep(delay)
        return StepActionResult(
            success=True,
            stage="DOBOT_PICK_PLACE",
            message=f"[Mock Dobot] MoveL {len(waypoints)}단계 시뮬레이션 완료",
            details={"executed_steps": len(waypoints), "final_pose": await self.get_current_pose()},
        )

    async def pick_and_place(
        self,
        job_id: str,
        pick_pose: Pose3D,
        place_pose: Pose3D,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        cfg = self.runtime.config
        pick_mm = pose_m_to_dobot_mm(pick_pose)
        place_mm = pose_m_to_dobot_mm(place_pose)

        await _simulate_work(
            cfg.step_delay_sec,
            [
                f"[Mock Dobot] MoveL(상승) -> MoveL(수평 이동) -> MoveL(하강) (x={pick_mm['x_mm']}mm, y={pick_mm['y_mm']}mm, z={pick_mm['z_mm']}mm)",
                "[Mock Dobot] 물체 파지(Suction/Gripper ON) 및 MoveL 안전 고도 상승 중...",
                f"[Mock Dobot] MoveL(수평 이동) -> MoveL(하강) 고정 컨베이어 적재 중 (x={place_mm['x_mm']}mm, y={place_mm['y_mm']}mm, z={place_mm['z_mm']}mm)",
            ],
            on_feedback,
        )

        if cfg.fail_stage == "DOBOT_PICK_PLACE":
            return StepActionResult(
                success=False,
                stage="DOBOT_PICK_PLACE",
                message="[Mock Dobot] 강제 실패 시뮬레이션: 파지 실패 또는 작업 한계 오류.",
            )

        return StepActionResult(
            success=True,
            stage="DOBOT_PICK_PLACE",
            message="[Mock Dobot] Pick & Place 및 컨베이어 시작점 적재 완료.",
            details={"job_id": job_id, "pick_mm": pick_mm, "place_mm": place_mm},
        )

    async def emergency_stop(self) -> None:
        return None


class MockRailAdapter(RailAdapter):
    mode = "mock"

    def __init__(self, runtime: MockRuntimeState) -> None:
        self.runtime = runtime
        self._running: bool = False
        self._direction: str = "CCW"
        self._angle: int = 135
        self._transfer_sec: float = 4.0

    async def is_ready(self) -> bool:
        return True

    async def get_status(self) -> dict[str, object]:
        return {
            "connected": True,
            "mode": self.mode,
            "host": "mock://rail",
            "port": 0,
            "running": self._running,
            "direction": self._direction,
            "angle": self._angle,
            "transfer_sec": self._transfer_sec,
            "message": "[Mock Rail] 가상 컨베이어 연결됨",
        }

    async def start(self, direction: str | None = None) -> dict[str, object]:
        self._running = True
        if direction:
            self._direction = "CW" if direction.upper() == "CW" else "CCW"
        return {"ok": True, "mode": self.mode, "running": True, "direction": self._direction, "message": f"[Mock Rail] 연속 가동 시작 ({self._direction})"}

    async def stop(self) -> dict[str, object]:
        self._running = False
        return {"ok": True, "mode": self.mode, "running": False, "message": "[Mock Rail] 정지 완료"}

    async def set_servo(self, angle: int) -> dict[str, object]:
        self._angle = max(90, min(180, int(angle)))
        return {"ok": True, "mode": self.mode, "angle": self._angle, "message": f"[Mock Rail] 서보 {self._angle}°"}

    async def transfer(
        self,
        job_id: str,
        target_zone: str = "SOARM_SORT_ZONE",
        on_feedback: FeedbackCallback | None = None,
        duration_sec: float | None = None,
        direction: str | None = None,
    ) -> StepActionResult:
        cfg = self.runtime.config
        delay = float(duration_sec) if duration_sec is not None else cfg.step_delay_sec
        self._running = True
        try:
            await _simulate_work(
                min(delay, 5.0),
                [
                    "[Mock Rail] 컨베이어 벨트 구동 시작 (시작점 -> 분류 구역)",
                    f"[Mock Rail] 물체 이송 중... 목표 구역: {target_zone} (진행률 50%)",
                    f"[Mock Rail] {target_zone} 종점 도달 센서 감지 -> 벨트 정지",
                ],
                on_feedback,
            )
        finally:
            self._running = False

        if cfg.fail_stage == "RAIL_TRANSFER":
            return StepActionResult(
                success=False,
                stage="RAIL_TRANSFER",
                message="[Mock Rail] 강제 실패 시뮬레이션: 컨베이어 종점 도달 신호 미수신(타임아웃).",
            )

        return StepActionResult(
            success=True,
            stage="RAIL_TRANSFER",
            message=f"[Mock Rail] 컨베이어 벨트 이송 완료 ({target_zone} 도착).",
            details={"job_id": job_id, "target_zone": target_zone},
        )

    async def emergency_stop(self) -> None:
        self._running = False
        return None


class MockSoArmAdapter(SoArmAdapter):
    mode = "mock"

    def __init__(self, runtime: MockRuntimeState) -> None:
        self.runtime = runtime

    async def is_ready(self) -> bool:
        return True

    async def trigger_sort(
        self,
        job_id: str,
        color_label: str,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        cfg = self.runtime.config
        slot_name = "구역 A (빨강)" if color_label == "RED" else "구역 B (파랑)"
        await _simulate_work(
            cfg.step_delay_sec,
            [
                f"[Mock SO-ARM] ACT/Diffusion 정책 추론 트리거 수신 (색상: {color_label})",
                "[Mock SO-ARM] 자체 카메라 관측 및 모방학습 액션 시퀀스 실행 중...",
                f"[Mock SO-ARM] 컨베이어 위 물체 파지 -> TurtleBot 적재함 '{slot_name}' 분류 적재 완료",
            ],
            on_feedback,
        )

        if cfg.fail_stage == "SOARM_SORT":
            return StepActionResult(
                success=False,
                stage="SOARM_SORT",
                message="[Mock SO-ARM] 강제 실패 시뮬레이션: 모방학습 파지/분류 적재 검증 실패.",
            )

        return StepActionResult(
            success=True,
            stage="SOARM_SORT",
            message=f"[Mock SO-ARM] 모방학습 분류 및 적재 검증 완료 ({slot_name}).",
            details={"job_id": job_id, "color_label": color_label, "slot": slot_name, "loaded_verified": True},
        )

    async def emergency_stop(self) -> None:
        return None


class MockTurtleBotAdapter(TurtleBotAdapter):
    mode = "mock"

    def __init__(self, runtime: MockRuntimeState) -> None:
        self.runtime = runtime

    async def is_ready(self) -> bool:
        return True

    async def deliver(
        self,
        job_id: str,
        goal_pose: Pose3D,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        cfg = self.runtime.config
        is_outbound = str(job_id).startswith("route:outbound")
        stage = "TURTLEBOT_OUTBOUND" if is_outbound else "TURTLEBOT_DELIVERY"
        route_label = (
            "start → point1 → point2 → goal"
            if is_outbound
            else "goal → point2 → point1 → start"
        )
        await _simulate_work(
            cfg.step_delay_sec,
            [
                f"[Mock TurtleBot] 출발 전 안전/적재 상태 확인 완료 ({route_label})",
                f"[Mock TurtleBot] 자율주행 중 -> 목표 (x={goal_pose.x}m, y={goal_pose.y}m)",
                (
                    "[Mock TurtleBot] SO-ARM 도착점(goal) 도달 및 정지 완료"
                    if is_outbound
                    else "[Mock TurtleBot] Dobot 출발점(start) 복귀 및 정지 완료"
                ),
            ],
            on_feedback,
        )

        if is_outbound and cfg.fail_stage == "TURTLEBOT_OUTBOUND":
            return StepActionResult(
                success=False,
                stage=stage,
                message="[Mock TurtleBot] 강제 실패 시뮬레이션: 1번 이동(outbound) 경로 차단 또는 목표 도달 실패.",
            )
        if (not is_outbound) and cfg.fail_stage == "TURTLEBOT_DELIVERY":
            return StepActionResult(
                success=False,
                stage=stage,
                message="[Mock TurtleBot] 강제 실패 시뮬레이션: 2번 복귀(return) 경로 차단 또는 목표 도달 실패.",
            )

        return StepActionResult(
            success=True,
            stage=stage,
            message=(
                "[Mock TurtleBot] 1번 이동(start→goal) 완료."
                if is_outbound
                else "[Mock TurtleBot] 2번 복귀(goal→start) 완료."
            ),
            details={"job_id": job_id, "goal_pose": goal_pose.model_dump()},
        )

    async def get_status(self) -> dict[str, object]:
        return {
            "connected": True,
            "mode": self.mode,
            "backend": "mock",
            "dry_run": True,
            "busy": False,
            "ros_domain_id": 36,
            "map_file": "soarm_map.yaml",
            "pose_a": {"name": "start", "x": -0.0477, "y": 0.0480, "yaw_rad": -0.0099},
            "pose_b": {"name": "goal", "x": -0.1731, "y": -0.5693, "yaw_rad": 0.5607},
            "message": "TurtleBot3 MOCK 모드 연결됨 (Odom_AMCL_Kit start↔goal 좌표 반영)",
        }

    async def check_route(self, route: str = "outbound") -> dict[str, object]:
        return {
            "ok": True,
            "route": route,
            "message": f"[Mock TurtleBot] {route} 무이동 사전 점검 통과 (A↔wp_1↔wp_2↔B)",
        }

    async def align_at_a(self, apply: bool = False) -> dict[str, object]:
        return {
            "ok": True,
            "applied": False,
            "message": "[Mock TurtleBot] A 지점 정지 LiDAR 정렬 점검 통과 (이동 없음)",
        }

    async def run_route(
        self,
        route: str,
        *,
        execute: bool = False,
        phase: str | None = None,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        eff_route = "return" if route.strip().lower() == "return" else "outbound"
        eff_phase = phase or ("B" if eff_route == "return" else "candidate")
        if not execute:
            msg = f"[Mock TurtleBot] {eff_route}({eff_phase}) 무이동 사전 점검 통과 (execute=False)"
            if on_feedback:
                await on_feedback(msg)
            return StepActionResult(
                success=True,
                stage="TURTLEBOT_DELIVERY",
                message=msg,
                details={"route": eff_route, "phase": eff_phase, "execute": False},
            )
        target = (
            Pose3D(x=-0.0477, y=0.0480, z=0.0, yaw=-0.0099, frame_id="map")
            if eff_route == "return"
            else Pose3D(x=-0.1731, y=-0.5693, z=0.0, yaw=0.5607, frame_id="map")
        )
        return await self.deliver(f"route:{eff_route}:{eff_phase}", target, on_feedback=on_feedback)

    async def emergency_stop(self) -> None:
        return None
