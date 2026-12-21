"""Dobot Magician USB Serial 프로토콜 및 제어 API 자동 검증 테스트."""

from __future__ import annotations

import struct

import pytest
from fastapi.testclient import TestClient

from adapters.dobot_magician_driver import (
    CTRL_READ,
    CTRL_WRITE_QUEUED,
    DOBOT_SUCTION_CUP_OFFSET_MM,
    MSG_GET_POSE,
    MSG_SET_PTP_CMD,
    PTPMode,
    build_packet,
    compute_checksum,
    flange_to_tip_xy,
    parse_packet_bytes,
    tip_to_flange_xy,
)
from config import ServerConfig
from core.calibration import calibration_manager
from main import create_app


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
