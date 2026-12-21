"""Dobot Magician USB Serial 프로토콜 및 제어 API 자동 검증 테스트."""

from __future__ import annotations

import asyncio
from pathlib import Path
import struct
from typing import Any
from unittest.mock import MagicMock

import pytest
from fastapi.testclient import TestClient

from adapters.dobot_magician_driver import (
    CTRL_READ,
    CTRL_WRITE_QUEUED,
    DOBOT_SUCTION_CUP_OFFSET_MM,
    DobotMagicianDriver,
    MSG_GET_POSE,
    MSG_GET_QUEUED_CMD_CURRENT_INDEX,
    MSG_SET_END_EFFECTOR_SUCTION,
    MSG_SET_PTP_CMD,
    MSG_SET_WAIT_CMD,
    PTPMode,
    build_packet,
    compute_checksum,
    flange_to_tip_xy,
    parse_packet_bytes,
    tip_to_flange_xy,
)
from adapters.ros2_adapters import ROS2DobotAdapter, ROS2RailAdapter
from config import ServerConfig
from core.calibration import calibration_manager
from main import create_app
from models.schemas import Pose3D, StepActionResult


@pytest.fixture(autouse=True)
def _isolate_calibration_state():
    calibration_manager.reset_to_default(persist=False)
    yield
    if calibration_manager.storage_path.exists():
        calibration_manager.load_from_file(calibration_manager.storage_path)
    else:
        calibration_manager.reset_to_default(persist=False)


def test_dobot_protocol_packet_roundtrip_and_checksum() -> None:
    # GetPose (ID=10, ctrl=0x00, no params) -> checksum = (256 - 10) = 246 = 0xF6
    pkt = build_packet(MSG_GET_POSE, CTRL_READ)
    assert pkt == bytes([0xAA, 0xAA, 0x02, 10, 0x00, 246])
    mid, ctrl, params = parse_packet_bytes(pkt)
    assert mid == MSG_GET_POSE
    assert ctrl == CTRL_READ
    assert params == b""

    # SetPTPCmd (ID=84, ctrl=0x03, MOVL_XYZ=2, x=220, y=-50, z=30, r=0)
    ptp_params = struct.pack("<Bffff", int(PTPMode.MOVL_XYZ), 220.0, -50.0, 30.0, 0.0)
    ptp_pkt = build_packet(MSG_SET_PTP_CMD, CTRL_WRITE_QUEUED, ptp_params)
    mid2, ctrl2, params2 = parse_packet_bytes(ptp_pkt)
    assert mid2 == MSG_SET_PTP_CMD
    assert ctrl2 == CTRL_WRITE_QUEUED
    mode, x, y, z, r = struct.unpack("<Bffff", params2)
    assert mode == int(PTPMode.MOVL_XYZ)
    assert (x, y, z, r) == (220.0, -50.0, 30.0, 0.0)

    # 체크섬 변조 시 ValueError 발생 확인
    corrupted = ptp_pkt[:-1] + bytes([(ptp_pkt[-1] + 1) % 256])
    with pytest.raises(ValueError):
        parse_packet_bytes(corrupted)
    assert compute_checksum(bytes([10, 0])) == 246

    # 흡착컵 끝단(59.7mm) <-> 손목 플랜지 왕복 변환 정확도 검증
    tx, ty = flange_to_tip_xy(-30.24, 158.53, DOBOT_SUCTION_CUP_OFFSET_MM)
    fx, fy = tip_to_flange_xy(tx, ty, DOBOT_SUCTION_CUP_OFFSET_MM)
    assert abs(fx - (-30.24)) < 1e-6
    assert abs(fy - 158.53) < 1e-6


def test_dobot_pose_suction_home_and_execute_pick_safety() -> None:
    app = create_app(ServerConfig(default_adapter_mode="mock", enable_turtlebot_step=False))
    try:
        calibration_manager.reset_to_default(persist=False)
        with TestClient(app) as client:
            # 1. Pose / Suction / Home 조회
            pose_res = client.get("/api/v1/dobot/pose")
            assert pose_res.status_code == 200
            assert pose_res.json()["connected"] is True

            suc_res = client.post("/api/v1/dobot/suction", json={"active": True})
            assert suc_res.status_code == 200
            assert suc_res.json()["active"] is True

            home_res = client.post("/api/v1/dobot/home")
            assert home_res.status_code == 200
            assert home_res.json()["ok"] is True

            # 2. 캘리브레이션 미완료 상태에서 execute-pick은 안전상 400 차단
            blocked = client.post(
                "/api/v1/dobot/execute-pick",
                json={"target_color": "RED", "execution_mode": "hover_only", "use_stable_detection": False},
            )
            assert blocked.status_code == 400

            # 3. 캘리브레이션 완료 후 hover_only 실행 성공 (2단계: MoveJ + MoveL)
            sample_points = [
                {"label": "center", "cam_x_m": 0.000, "cam_y_m": 0.000, "cam_z_m": 0.450, "dobot_x_mm": 220.0, "dobot_y_mm": 0.0, "dobot_z_mm": 30.0},
                {"label": "top_left", "cam_x_m": 0.060, "cam_y_m": -0.050, "cam_z_m": 0.450, "dobot_x_mm": 270.0, "dobot_y_mm": -60.0, "dobot_z_mm": 30.0},
                {"label": "top_right", "cam_x_m": -0.060, "cam_y_m": -0.050, "cam_z_m": 0.450, "dobot_x_mm": 270.0, "dobot_y_mm": 60.0, "dobot_z_mm": 30.0},
                {"label": "elevated", "cam_x_m": 0.010, "cam_y_m": -0.020, "cam_z_m": 0.410, "dobot_x_mm": 240.0, "dobot_y_mm": -10.0, "dobot_z_mm": 70.0},
            ]
            assert client.post("/api/v1/calibration/solve", json={"points": sample_points, "persist": False}).status_code == 200

            exec_res = client.post(
                "/api/v1/dobot/execute-pick",
                json={
                    "target_color": "RED",
                    "execution_mode": "hover_only",
                    "hover_test_offset_mm": 30.0,
                    "use_stable_detection": False,
                },
            )
            assert exec_res.status_code == 200
            body = exec_res.json()
            assert body["success"] is True
            assert body["executed_steps"] == 2  # MoveJ approach + MoveL descend only
    finally:
        calibration_manager.reset_to_default(persist=False)


def test_dobot_driver_copy_stays_in_sync_with_ros2_package() -> None:
    repo_root = Path(__file__).resolve().parent.parent.parent
    orch_driver = repo_root / "logistics_orchestrator" / "adapters" / "dobot_magician_driver.py"
    ros2_driver = repo_root / "logistics_dobot" / "logistics_dobot" / "dobot_driver.py"
    assert ros2_driver.exists()
    assert orch_driver.read_text(encoding="utf-8") == ros2_driver.read_text(encoding="utf-8")


def test_dobot_driver_suction_recovers_after_emergency_stop() -> None:
    class _FakeSerial:
        def __init__(self) -> None:
            self.is_open = True
            self._rx = bytearray()
            self._idx = 10

        def reset_input_buffer(self) -> None:
            self._rx.clear()

        def reset_output_buffer(self) -> None:
            pass

        def flush(self) -> None:
            pass

        def write(self, data: bytes) -> int:
            mid, ctrl, _ = parse_packet_bytes(data)
            if mid in {MSG_SET_END_EFFECTOR_SUCTION, MSG_SET_WAIT_CMD} and (ctrl & 0x02):
                self._idx += 1
                self._rx.extend(build_packet(mid, ctrl, struct.pack("<Q", self._idx)))
            elif mid == MSG_GET_QUEUED_CMD_CURRENT_INDEX:
                self._rx.extend(build_packet(mid, ctrl, struct.pack("<Q", self._idx)))
            else:
                self._rx.extend(build_packet(mid, ctrl, b""))
            return len(data)

        def read(self, n: int = 1) -> bytes:
            out = bytes(self._rx[:n])
            del self._rx[:n]
            return out

    driver = DobotMagicianDriver(port="/dev/ttyACM0")
    driver._ser = _FakeSerial()
    driver.port = "/dev/ttyACM0"

    driver.emergency_stop()
    assert driver._cancel_event.is_set()

    # 비상 정지 직후에도 수동 흡착 제어가 InterruptedError 없이 정상 동작해야 함
    idx = driver.set_suction_cup(enable=False, suck=False, queued=True, wait_ms=100, wait=True)
    assert idx is not None
    assert not driver._cancel_event.is_set()


def test_ros2_dobot_execute_waypoints_preserves_hover_and_pick_modes() -> None:
    adapter = ROS2DobotAdapter.__new__(ROS2DobotAdapter)
    adapter.cfg = ServerConfig()
    captured: list[tuple[str, Pose3D, Pose3D]] = []

    async def _fake_pick_and_place(
        job_id: str,
        pick_pose: Pose3D,
        place_pose: Pose3D,
        on_feedback: Any = None,
    ) -> StepActionResult:
        captured.append((job_id, pick_pose, place_pose))
        return StepActionResult(success=True, stage="DOBOT_PICK_PLACE", message="ok")

    adapter.pick_and_place = _fake_pick_and_place  # type: ignore[method-assign]

    hover_wps = [
        {"name": "APPROACH_PICK", "motion": "MoveJ", "x_mm": -50.0, "y_mm": 240.0, "z_mm": 145.0, "r_deg": 0.0},
        {"name": "DESCEND_PICK", "motion": "MoveL", "x_mm": -50.0, "y_mm": 240.0, "z_mm": 60.0, "r_deg": 0.0},
    ]
    pick_only_wps = hover_wps + [
        {"name": "GRASP_ON", "motion": "IO_WAIT", "x_mm": -50.0, "y_mm": 240.0, "z_mm": 60.0, "suction": True},
        {"name": "RETRACT_PICK", "motion": "MoveL", "x_mm": -50.0, "y_mm": 240.0, "z_mm": 145.0, "r_deg": 0.0},
    ]

    asyncio.run(adapter.execute_waypoints(hover_wps))
    asyncio.run(adapter.execute_waypoints(pick_only_wps))

    assert captured[0][0].startswith("hover_only:")
    # hover_only / pick_only에서는 미실측 rail_drop_pose_m 대신 pick_pose를 전달
    assert captured[0][2].x == captured[0][1].x
    assert captured[0][2].y == captured[0][1].y
    assert captured[1][0].startswith("pick_only:")
    assert captured[1][2].x == captured[1][1].x


def test_ros2_action_cancels_goal_on_asyncio_cancellation() -> None:
    async def _run() -> None:
        goal_handle = MagicMock()
        goal_handle.accepted = True
        goal_handle.get_result_async.return_value = "result_future"

        class _FakeBridge:
            node = MagicMock()

            async def await_ros_future(self, fut: Any) -> Any:
                if fut == "send_future":
                    return goal_handle
                await asyncio.sleep(10.0)

        adapter = ROS2RailAdapter.__new__(ROS2RailAdapter)
        adapter.bridge = _FakeBridge()  # type: ignore[assignment]
        adapter.cfg = ServerConfig()
        adapter.action_name = "/rail/transfer"
        adapter._active_goal_handle = None
        adapter.action_client = MagicMock()
        adapter.action_client.wait_for_server.return_value = True
        adapter.action_client.send_goal_async.return_value = "send_future"

        import adapters.ros2_adapters as mod

        orig_rail = mod.RailTransfer
        try:
            class _FakeGoal:
                job_id = ""
                target_zone = ""
                distance_m = 0.0

            class _FakeRailAction:
                Goal = _FakeGoal

            mod.RailTransfer = _FakeRailAction  # type: ignore[assignment]
            task = asyncio.create_task(adapter.transfer(job_id="job_cancel_test"))
            await asyncio.sleep(0.05)
            task.cancel()
            with pytest.raises(asyncio.CancelledError):
                await task
        finally:
            mod.RailTransfer = orig_rail

        goal_handle.cancel_goal_async.assert_called_once()
        assert adapter._active_goal_handle is None

    asyncio.run(_run())


def test_direct_dobot_api_blocked_while_workflow_running() -> None:
    app = create_app(ServerConfig(default_adapter_mode="mock", enable_turtlebot_step=False))
    with TestClient(app) as client:
        client.patch(
            "/api/v1/mock/config",
            json={
                "step_delay_sec": 1.0,
                "fail_stage": None,
                "override_camera_x": 0.05,
                "override_camera_y": -0.03,
                "override_camera_z": 0.45,
            },
        )
        assert client.post("/api/v1/workflow/manual-trigger", json={"target_color": "RED", "quantity": 1}).status_code == 200
        blocked_home = client.post("/api/v1/dobot/home")
        blocked_suction = client.post("/api/v1/dobot/suction", json={"active": True})
        assert blocked_home.status_code == 409
        assert blocked_suction.status_code == 409
        assert client.post("/api/v1/workflow/abort").status_code == 200
