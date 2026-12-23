"""
Dobot Magician USB Serial 어댑터 (`DOBOT_MODE=magician`).

중앙 관제 서버(`FactoryCoordinator`)와 웹 대시보드에서
실제 Dobot Magician을 `MoveL -> MoveL -> MoveL` (알람 시 `MoveJ` 자동 폴백) 및 흡착컵으로 직접 제어합니다.
"""

from __future__ import annotations

import asyncio
from typing import Any

from adapters.base import DobotAdapter, FeedbackCallback
from adapters.dobot_magician_driver import (
    DobotMagicianDriver,
    PTPMode,
    compute_reachable_safe_z_mm,
)
from config import ServerConfig
from core.calibration import calibration_manager, pose_m_to_dobot_mm
from models.schemas import Pose3D, StepActionResult


class DobotMagicianAdapter(DobotAdapter):
    """USB Serial 기반 Dobot Magician 실기기 어댑터."""

    mode = "magician"

    def __init__(self, cfg: ServerConfig) -> None:
        self.cfg = cfg
        self.tool_type = cfg.dobot_tool.lower()  # "suction" 또는 "gripper"
        self.driver = DobotMagicianDriver(
            port=cfg.dobot_port,
            velocity_ratio=cfg.dobot_velocity_ratio,
            acceleration_ratio=cfg.dobot_velocity_ratio,
            tool_radial_offset_mm=cfg.dobot_tool_radial_offset_mm,
            movec_fallback_policy=cfg.dobot_movec_fallback_policy,
        )

    async def is_ready(self) -> bool:
        try:
            await asyncio.to_thread(self.driver.get_pose)
            return True
        except Exception:
            return False

    async def get_current_pose(self) -> dict[str, Any]:
        pose = await asyncio.to_thread(self.driver.get_pose)
        return {
            "connected": True,
            "mode": self.mode,
            "port": self.driver.port,
            **pose.to_dict(),
        }

    def _apply_tool_sync(self, active: bool) -> str:
        try:
            self.driver.clear_alarms()
        except Exception:
            pass
        if self.tool_type == "gripper":
            self.driver.set_gripper(enable=True, grip=active, queued=False, wait_ms=350, wait=False)
            if not active:
                self.driver.set_gripper(enable=False, grip=False, queued=False, wait_ms=100, wait=False)
            return f"gripper={active}"
        # magician_ros2 suction_cup_server.py 와 동일한 즉시 실행 패턴 (ON: True/True, OFF: False/False, 500ms 대기)
        if active:
            self.driver.set_suction_cup(enable=True, suck=True, queued=False, wait_ms=500, wait=False)
        else:
            self.driver.set_suction_cup(enable=False, suck=False, queued=False, wait_ms=500, wait=False)
        try:
            en, sk = self.driver.get_suction_cup_state()
            return f"enable={en}, suck={sk}"
        except Exception as exc:
            return f"상태 확인 실패({exc})"

    async def set_suction(self, active: bool) -> dict[str, Any]:
        state_info = await asyncio.to_thread(self._apply_tool_sync, active)
        return {
            "ok": True,
            "tool": self.tool_type,
            "active": active,
            "firmware_state": state_info,
            "message": f"Dobot 흡착 {'ON' if active else 'OFF'} 완료 ({state_info})",
        }

    async def home(self) -> dict[str, Any]:
        await asyncio.to_thread(self.driver.home, wait=True, timeout_sec=35.0)
        pose = await self.get_current_pose()
        return {"ok": True, "message": "Dobot Magician 홈(원점 복귀) 완료", "pose": pose}

    async def execute_waypoints(
        self,
        waypoints: list[dict[str, Any]],
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        """생성된 `MoveL` / `MoveC` / `IO_WAIT` 웨이포인트 시퀀스를 순차 실행합니다."""
        try:
            # 모션 시작 전 알람 상태(빨간 LED) 자동 해제
            await asyncio.to_thread(self.driver.clear_alarms)

            # 안전 가드: 첫 웨이포인트가 LIFT_TO_SAFE_Z가 아닐 경우,
            # 현재 Z가 목표 접근 높이보다 낮으면 제자리에서 먼저 수직 상승(MoveL)
            first_wp = waypoints[0] if waypoints else None
            if first_wp is not None and first_wp.get("name") != "LIFT_TO_SAFE_Z":
                first_move = next((w for w in waypoints if w.get("motion") in {"MoveJ", "MoveL", "MoveC"}), None)
                if first_move is not None:
                    cur = await asyncio.to_thread(self.driver.get_pose, as_tip=True)
                    target_safe_z = float(first_move["z_mm"])
                    if cur.z_mm < target_safe_z - 3.0:
                        if on_feedback:
                            await on_feedback(
                                f"[Dobot Magician] 안전 선상승: 현재 Z({cur.z_mm:.1f}mm) -> {target_safe_z:.1f}mm"
                            )
                        await asyncio.to_thread(
                            self.driver.move_ptp,
                            PTPMode.MOVL_XYZ,
                            cur.x_mm,
                            cur.y_mm,
                            target_safe_z,
                            cur.r_deg,
                            wait=True,
                            check_alarms=True,
                        )

            for wp in waypoints:
                motion = str(wp["motion"])
                name = str(wp.get("name", motion))
                x_mm = float(wp["x_mm"])
                y_mm = float(wp["y_mm"])
                z_mm = float(wp["z_mm"])
                r_deg = float(wp.get("r_deg", 0.0))

                if on_feedback:
                    await on_feedback(f"[Dobot Magician] {name}: {wp.get('command', motion)}")

                if name == "LIFT_TO_SAFE_Z" and motion == "MoveL":
                    # 현재 실측 XY에서 수직으로만 고도 상승 (측면 드래그 충돌 방지)
                    cur = await asyncio.to_thread(self.driver.get_pose, as_tip=True)
                    safe_z = max(cur.z_mm, z_mm)
                    await asyncio.to_thread(
                        self.driver.move_ptp,
                        PTPMode.MOVL_XYZ,
                        cur.x_mm,
                        cur.y_mm,
                        safe_z,
                        cur.r_deg,
                        wait=True,
                        check_alarms=True,
                    )
                elif motion == "MoveC":
                    with calibration_manager._lock:
                        policy = calibration_manager.movec_fallback_policy
                    fallback_logs: list[str] = []
                    await asyncio.to_thread(
                        self.driver.move_c,
                        x_mm,
                        y_mm,
                        z_mm,
                        r_deg,
                        wait=True,
                        fallback_policy=policy,
                        on_fallback=fallback_logs.append,
                    )
                    if on_feedback:
                        for msg in fallback_logs:
                            await on_feedback(f"[Dobot Magician] {msg}")
                elif motion == "MoveJ":
                    await asyncio.to_thread(
                        self.driver.move_ptp,
                        PTPMode.MOVJ_XYZ,
                        x_mm,
                        y_mm,
                        z_mm,
                        r_deg,
                        wait=True,
                        check_alarms=True,
                    )
                elif motion == "MoveL" and name in {"APPROACH_PICK", "APPROACH_PLACE"}:
                    cur = await asyncio.to_thread(self.driver.get_pose, as_tip=True)
                    with calibration_manager._lock:
                        policy = calibration_manager.movec_fallback_policy
                    fallback_logs: list[str] = []
                    await asyncio.to_thread(
                        self.driver.move_l_safe,
                        x_mm,
                        y_mm,
                        z_mm,
                        r_deg,
                        start_pose=cur,
                        wait=True,
                        fallback_policy=policy,
                        on_fallback=fallback_logs.append,
                    )
                    if on_feedback:
                        for msg in fallback_logs:
                            await on_feedback(f"[Dobot Magician] {msg}")
                elif motion == "MoveL":
                    await asyncio.to_thread(
                        self.driver.move_ptp,
                        PTPMode.MOVL_XYZ,
                        x_mm,
                        y_mm,
                        z_mm,
                        r_deg,
                        wait=True,
                        check_alarms=True,
                    )
                elif motion == "IO_WAIT":
                    suction = bool(wp.get("suction", False))
                    await asyncio.to_thread(self._apply_tool_sync, suction)

            final_pose = await self.get_current_pose()
            return StepActionResult(
                success=True,
                stage="DOBOT_PICK_PLACE",
                message=f"[Dobot Magician] MoveL {len(waypoints)}단계 실행 완료",
                details={"executed_steps": len(waypoints), "final_pose": final_pose},
            )
        except InterruptedError as exc:
            return StepActionResult(
                success=False,
                stage="DOBOT_PICK_PLACE",
                message=str(exc),
            )
        except Exception as exc:
            return StepActionResult(
                success=False,
                stage="DOBOT_PICK_PLACE",
                message=f"[Dobot Magician] 실행 오류: {exc}",
            )

    async def pick_and_place(
        self,
        job_id: str,
        pick_pose: Pose3D,
        place_pose: Pose3D,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        """
        표준 Dobot 베이스 좌표(`pick_pose`, `place_pose`, 단위 m)를 받아
        9단계 `MoveL -> MoveL -> MoveL` 안전 시퀀스로 파지 및 고정 컨베이어 적재를 수행합니다.
        """
        pick_mm = pose_m_to_dobot_mm(pick_pose)
        place_mm = pose_m_to_dobot_mm(place_pose)
        with calibration_manager._lock:
            approach_mm = calibration_manager.approach_height_mm
            z_max_mm = round(calibration_manager.workspace_limits_m["z"][1] * 1000.0, 2)

        cur = await asyncio.to_thread(self.driver.get_pose, as_tip=True)
        offset_mm = self.driver.effective_radial_offset_mm
        pick_above_z = round(min(pick_mm["z_mm"] + approach_mm, z_max_mm), 2)
        place_above_z = round(min(place_mm["z_mm"] + approach_mm, z_max_mm), 2)
        raw_pick_safe_z = round(min(max(cur.z_mm, pick_above_z), z_max_mm), 2)
        raw_place_safe_z = round(min(max(pick_above_z, place_above_z), z_max_mm), 2)
        min_pick_clear_z = min(pick_mm["z_mm"] + 55.0, pick_above_z)
        pick_safe_z, _ = compute_reachable_safe_z_mm(
            pick_mm["x_mm"], pick_mm["y_mm"], raw_pick_safe_z, min_z_mm=min_pick_clear_z, radial_offset_mm=offset_mm
        )
        pick_safe_z, _ = compute_reachable_safe_z_mm(
            cur.x_mm, cur.y_mm, pick_safe_z, min_z_mm=min_pick_clear_z, radial_offset_mm=offset_mm
        )
        min_place_clear_z = min(max(pick_mm["z_mm"], place_mm["z_mm"]) + 55.0, raw_place_safe_z)
        place_safe_z, _ = compute_reachable_safe_z_mm(
            place_mm["x_mm"], place_mm["y_mm"], raw_place_safe_z, min_z_mm=min_place_clear_z, radial_offset_mm=offset_mm
        )
        place_safe_z, _ = compute_reachable_safe_z_mm(
            pick_mm["x_mm"], pick_mm["y_mm"], place_safe_z, min_z_mm=min_place_clear_z, radial_offset_mm=offset_mm
        )

        waypoints = [
            {
                "name": "LIFT_TO_SAFE_Z",
                "motion": "MoveL",
                "x_mm": round(cur.x_mm, 2),
                "y_mm": round(cur.y_mm, 2),
                "z_mm": pick_safe_z,
                "r_deg": round(cur.r_deg, 2),
                "command": f"MoveL({cur.x_mm:.2f}, {cur.y_mm:.2f}, {pick_safe_z:.2f}, {cur.r_deg:.2f})",
            },
            {
                "name": "APPROACH_PICK",
                "motion": "MoveL",
                "x_mm": pick_mm["x_mm"],
                "y_mm": pick_mm["y_mm"],
                "z_mm": pick_safe_z,
                "r_deg": pick_mm["r_deg"],
                "command": f"MoveL({pick_mm['x_mm']}, {pick_mm['y_mm']}, {pick_safe_z}, {pick_mm['r_deg']})",
            },
            {
                "name": "DESCEND_PICK",
                "motion": "MoveL",
                "x_mm": pick_mm["x_mm"],
                "y_mm": pick_mm["y_mm"],
                "z_mm": pick_mm["z_mm"],
                "r_deg": pick_mm["r_deg"],
                "command": f"MoveL({pick_mm['x_mm']}, {pick_mm['y_mm']}, {pick_mm['z_mm']}, {pick_mm['r_deg']})",
            },
            {
                "name": "GRASP_ON",
                "motion": "IO_WAIT",
                "x_mm": pick_mm["x_mm"],
                "y_mm": pick_mm["y_mm"],
                "z_mm": pick_mm["z_mm"],
                "r_deg": pick_mm["r_deg"],
                "suction": True,
                "command": "Suction(ON) + Wait(400ms)",
            },
            {
                "name": "RETRACT_PICK",
                "motion": "MoveL",
                "x_mm": pick_mm["x_mm"],
                "y_mm": pick_mm["y_mm"],
                "z_mm": place_safe_z,
                "r_deg": pick_mm["r_deg"],
                "command": f"MoveL({pick_mm['x_mm']}, {pick_mm['y_mm']}, {place_safe_z}, {pick_mm['r_deg']})",
            },
            {
                "name": "APPROACH_PLACE",
                "motion": "MoveL",
                "x_mm": place_mm["x_mm"],
                "y_mm": place_mm["y_mm"],
                "z_mm": place_safe_z,
                "r_deg": place_mm["r_deg"],
                "command": f"MoveL({place_mm['x_mm']}, {place_mm['y_mm']}, {place_safe_z}, {place_mm['r_deg']})",
            },
            {
                "name": "DESCEND_PLACE",
                "motion": "MoveL",
                "x_mm": place_mm["x_mm"],
                "y_mm": place_mm["y_mm"],
                "z_mm": place_mm["z_mm"],
                "r_deg": place_mm["r_deg"],
                "command": f"MoveL({place_mm['x_mm']}, {place_mm['y_mm']}, {place_mm['z_mm']}, {place_mm['r_deg']})",
            },
            {
                "name": "RELEASE_OFF",
                "motion": "IO_WAIT",
                "x_mm": place_mm["x_mm"],
                "y_mm": place_mm["y_mm"],
                "z_mm": place_mm["z_mm"],
                "r_deg": place_mm["r_deg"],
                "suction": False,
                "command": "Suction(OFF) + Wait(300ms)",
            },
            {
                "name": "RETRACT_PLACE",
                "motion": "MoveL",
                "x_mm": place_mm["x_mm"],
                "y_mm": place_mm["y_mm"],
                "z_mm": place_safe_z,
                "r_deg": place_mm["r_deg"],
                "command": f"MoveL({place_mm['x_mm']}, {place_mm['y_mm']}, {place_safe_z}, {place_mm['r_deg']})",
            },
        ]
        res = await self.execute_waypoints(waypoints, on_feedback=on_feedback)
        res.details["job_id"] = job_id
        res.details["pick_mm"] = pick_mm
        res.details["place_mm"] = place_mm
        return res

    async def emergency_stop(self) -> None:
        await asyncio.to_thread(self.driver.emergency_stop)

    def close(self) -> None:
        self.driver.close()
