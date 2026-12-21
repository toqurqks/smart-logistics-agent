"""
Dobot Magician USB Serial 어댑터 (`DOBOT_MODE=magician`).

중앙 관제 서버(`FactoryCoordinator`)와 웹 대시보드에서
실제 Dobot Magician을 `MoveJ` / `MoveL` 및 흡착컵으로 직접 제어합니다.
"""

from __future__ import annotations

import asyncio
from typing import Any

from adapters.base import DobotAdapter, FeedbackCallback
from adapters.dobot_magician_driver import DobotMagicianDriver, PTPMode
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

    def _apply_tool_sync(self, active: bool) -> None:
        if self.tool_type == "gripper":
            self.driver.set_gripper(enable=True, grip=active, queued=True, wait_ms=350, wait=True)
            if not active:
                self.driver.set_gripper(enable=False, grip=False, queued=True, wait_ms=100, wait=True)
        else:
            if active:
                self.driver.set_suction_cup(enable=True, suck=True, queued=True, wait_ms=400, wait=True)
            else:
                self.driver.set_suction_cup(enable=False, suck=False, queued=True, wait_ms=300, wait=True)

    async def set_suction(self, active: bool) -> dict[str, Any]:
        await asyncio.to_thread(self._apply_tool_sync, active)
        return {"ok": True, "tool": self.tool_type, "active": active}

    async def home(self) -> dict[str, Any]:
        await asyncio.to_thread(self.driver.home, wait=True, timeout_sec=35.0)
        pose = await self.get_current_pose()
        return {"ok": True, "message": "Dobot Magician 홈(원점 복귀) 완료", "pose": pose}

    async def execute_waypoints(
        self,
        waypoints: list[dict[str, Any]],
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        """생성된 `MoveJ` / `MoveL` / `IO_WAIT` 웨이포인트 시퀀스를 순차 실행합니다."""
        try:
            # 모션 시작 전 알람 상태(빨간 LED) 자동 해제
            await asyncio.to_thread(self.driver.clear_alarms)

            # 안전 가드: 첫 수평 이동(MoveJ) 전 현재 Z가 목표 접근 높이보다 낮으면
            # 바구니/장애물 충돌을 막기 위해 제자리에서 먼저 수직 상승(MoveL)
            first_move = next((w for w in waypoints if w.get("motion") in {"MoveJ", "MoveL"}), None)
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

                if motion == "MoveJ":
                    await asyncio.to_thread(
                        self.driver.move_ptp,
                        PTPMode.MOVJ_XYZ,
                        x_mm,
                        y_mm,
                        z_mm,
                        r_deg,
                        wait=True,
                    )
                elif motion == "MoveL":
                    await asyncio.to_thread(
                        self.driver.move_ptp,
                        PTPMode.MOVL_XYZ,
                        x_mm,
                        y_mm,
                        z_mm,
                        r_deg,
                        wait=True,
                    )
                elif motion == "IO_WAIT":
                    suction = bool(wp.get("suction", False))
                    await asyncio.to_thread(self._apply_tool_sync, suction)

            final_pose = await self.get_current_pose()
            return StepActionResult(
                success=True,
                stage="DOBOT_PICK_PLACE",
                message=f"[Dobot Magician] MoveJ/MoveL {len(waypoints)}단계 실행 완료",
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
        8단계 `MoveJ` / `MoveL` 안전 시퀀스로 파지 및 컨베이어 적재를 수행합니다.
        """
        pick_mm = pose_m_to_dobot_mm(pick_pose)
        place_mm = pose_m_to_dobot_mm(place_pose)
        with calibration_manager._lock:
            approach_mm = calibration_manager.approach_height_mm
            z_max_mm = round(calibration_manager.workspace_limits_m["z"][1] * 1000.0, 2)

        pick_above_z = round(min(pick_mm["z_mm"] + approach_mm, z_max_mm), 2)
        place_above_z = round(min(place_mm["z_mm"] + approach_mm, z_max_mm), 2)

        waypoints = [
            {
                "name": "APPROACH_PICK",
                "motion": "MoveJ",
                "x_mm": pick_mm["x_mm"],
                "y_mm": pick_mm["y_mm"],
                "z_mm": pick_above_z,
                "r_deg": pick_mm["r_deg"],
                "command": f"MoveJ({pick_mm['x_mm']}, {pick_mm['y_mm']}, {pick_above_z}, {pick_mm['r_deg']})",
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
                "z_mm": pick_above_z,
                "r_deg": pick_mm["r_deg"],
                "command": f"MoveL({pick_mm['x_mm']}, {pick_mm['y_mm']}, {pick_above_z}, {pick_mm['r_deg']})",
            },
            {
                "name": "APPROACH_PLACE",
                "motion": "MoveJ",
                "x_mm": place_mm["x_mm"],
                "y_mm": place_mm["y_mm"],
                "z_mm": place_above_z,
                "r_deg": place_mm["r_deg"],
                "command": f"MoveJ({place_mm['x_mm']}, {place_mm['y_mm']}, {place_above_z}, {place_mm['r_deg']})",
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
                "z_mm": place_above_z,
                "r_deg": place_mm["r_deg"],
                "command": f"MoveL({place_mm['x_mm']}, {place_mm['y_mm']}, {place_above_z}, {place_mm['r_deg']})",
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
