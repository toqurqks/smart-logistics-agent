"""Dobot Magician USB Serial 프로토콜 및 제어 API 자동 검증 테스트."""

from __future__ import annotations

import math
import struct

import pytest
from fastapi.testclient import TestClient

from adapters.dobot_magician_driver import (
    CTRL_READ,
    CTRL_WRITE,
    CTRL_WRITE_QUEUED,
    DOBOT_SUCTION_CUP_OFFSET_MM,
    MSG_CLEAR_ALL_ALARMS,
    MSG_GET_POSE,
    MSG_SET_ARC_CMD,
    MSG_SET_ARC_PARAMS,
    MSG_SET_END_EFFECTOR_SUCTION,
    MSG_SET_PTP_CMD,
    MSG_SET_QUEUED_CMD_CLEAR,
    MSG_SET_QUEUED_CMD_FORCE_STOP_EXEC,
    MSG_SET_QUEUED_CMD_START_EXEC,
    MSG_SET_WAIT_CMD,
    DobotAlarmError,
    DobotMagicianDriver,
    DobotPose,
    PTPMode,
    build_packet,
    compute_arc_cir_point,
    compute_checksum,
    compute_reachable_safe_z_mm,
    flange_to_tip_xy,
    min_segment_distance_to_origin,
    parse_alarm_codes,
    parse_packet_bytes,
    should_use_movej_for_horizontal_transit,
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

    # SetARCParams (ID=100, ctrl=0x01, 4 floats)
    arc_params = struct.pack("<4f", 90.0, 90.0, 90.0, 90.0)
    arc_p_pkt = build_packet(MSG_SET_ARC_PARAMS, CTRL_WRITE, arc_params)
    mid_ap, ctrl_ap, params_ap = parse_packet_bytes(arc_p_pkt)
    assert mid_ap == MSG_SET_ARC_PARAMS
    assert ctrl_ap == CTRL_WRITE
    assert struct.unpack("<4f", params_ap) == (90.0, 90.0, 90.0, 90.0)

    # SetARCCmd (ID=101, ctrl=0x03, cirPoint + toPoint = 8 floats / 32 bytes)
    arc_cmd = struct.pack("<8f", 180.0, 180.0, 140.0, 0.0, 250.0, 0.0, 140.0, 0.0)
    arc_c_pkt = build_packet(MSG_SET_ARC_CMD, CTRL_WRITE_QUEUED, arc_cmd)
    mid_ac, ctrl_ac, params_ac = parse_packet_bytes(arc_c_pkt)
    assert mid_ac == MSG_SET_ARC_CMD
    assert ctrl_ac == CTRL_WRITE_QUEUED
    assert len(params_ac) == 32
    assert struct.unpack("<8f", params_ac) == (180.0, 180.0, 140.0, 0.0, 250.0, 0.0, 140.0, 0.0)

    # 흡착컵 끝단(59.7mm) <-> 손목 플랜지 왕복 변환 정확도 검증
    tx, ty = flange_to_tip_xy(-30.24, 158.53, DOBOT_SUCTION_CUP_OFFSET_MM)
    fx, fy = tip_to_flange_xy(tx, ty, DOBOT_SUCTION_CUP_OFFSET_MM)
    assert abs(fx - (-30.24)) < 1e-6
    assert abs(fy - 158.53) < 1e-6


def test_compute_arc_cir_point_geometry() -> None:
    # 1. 실제 픽 -> 컨베이어 원호 (-70, 255) -> (250, 0), z=140
    cir = compute_arc_cir_point(-70.0, 255.0, 250.0, 0.0, 140.0)
    assert cir is not None
    cx, cy, cz, _ = cir
    assert cz == 140.0
    radius = math.hypot(cx, cy)
    assert 230.0 <= radius <= 280.0
    vx, vy = 250.0 - (-70.0), 0.0 - 255.0
    chord = math.hypot(vx, vy)
    sagitta = abs((cx - (-70.0)) * vy - (cy - 255.0) * vx) / chord
    assert sagitta > 20.0

    # 2. 거의 직선(반경 방향) 이동 (200, 0) -> (250, 0): 공선 회피 보정량 >= 3mm
    cir_rad = compute_arc_cir_point(200.0, 0.0, 250.0, 0.0, 140.0)
    assert cir_rad is not None
    rx, ry, rz, _ = cir_rad
    assert rz == 140.0
    sagitta_rad = abs(ry)
    assert sagitta_rad >= 3.0

    # 3. 초근거리 이동 (200, 0) -> (202, 1): None 반환 (MoveL 폴백)
    assert compute_arc_cir_point(200.0, 0.0, 202.0, 1.0, 140.0) is None


def test_parse_alarm_codes() -> None:
    assert parse_alarm_codes(bytes(16)) == []
    raw = bytearray(16)
    raw[0] = 0b00000010  # bit 1 -> 0x01
    raw[2] = 0b00001000  # byte 2 bit 3 -> 19 (0x13)
    assert parse_alarm_codes(bytes(raw)) == [0x01, 0x13]


def test_movec_fallback_policies() -> None:
    def _make_driver(policy: str, start_z: float):
        drv = DobotMagicianDriver(movec_fallback_policy=policy)
        events: list[tuple] = []

        def _fake_send(msg_id, ctrl=CTRL_READ, params=b""):
            events.append(("cmd", msg_id, ctrl))
            return msg_id, ctrl, b""

        def _fake_get_pose(*, as_tip=True):
            return DobotPose(-70.0, 255.0, start_z, 0.0, 0.0, 0.0, 0.0, 0.0)

        def _fake_move_ptp(mode, x_mm, y_mm, z_mm, r_deg=0.0, **kwargs):
            events.append(("ptp", mode, x_mm, y_mm, z_mm, r_deg))
            return 42

        drv._send_and_recv_locked = _fake_send  # type: ignore[method-assign]
        drv.get_pose = _fake_get_pose  # type: ignore[method-assign]
        drv.move_ptp = _fake_move_ptp  # type: ignore[method-assign]
        return drv, events

    # 1. policy="movej" + DobotAlarmError + 현재 Z(120) < 안전 Z(140): 복구(흡착 미해제) -> MoveL(140) -> MoveJ(250, 0, 140)
    drv1, ev1 = _make_driver("movej", start_z=120.0)
    logs1: list[str] = []

    def _raise_alarm(*args, **kwargs):
        raise DobotAlarmError("limit alarm", alarm_codes=[0x21])

    drv1.move_arc = _raise_alarm  # type: ignore[method-assign]
    idx1 = drv1.move_c(250.0, 0.0, 140.0, 0.0, on_fallback=logs1.append)
    assert idx1 == 42
    assert len(logs1) == 1 and "MoveJ" in logs1[0]
    assert [e[1] for e in ev1 if e[0] == "cmd"] == [
        MSG_SET_QUEUED_CMD_FORCE_STOP_EXEC,
        MSG_SET_QUEUED_CMD_CLEAR,
        MSG_CLEAR_ALL_ALARMS,
        MSG_SET_QUEUED_CMD_START_EXEC,
    ]
    ptp_calls1 = [e for e in ev1 if e[0] == "ptp"]
    assert ptp_calls1 == [
        ("ptp", PTPMode.MOVL_XYZ, -70.0, 255.0, 140.0, 0.0),
        ("ptp", PTPMode.MOVJ_XYZ, 250.0, 0.0, 140.0, 0.0),
    ]

    # 2. policy="movej" + TimeoutError + 현재 Z(140): 복구 -> 바로 MoveJ
    drv2, ev2 = _make_driver("movej", start_z=140.0)
    drv2.move_arc = lambda *a, **k: (_ for _ in ()).throw(TimeoutError("arc timeout"))  # type: ignore[method-assign]
    assert drv2.move_c(250.0, 0.0, 140.0, 0.0) == 42
    assert [e for e in ev2 if e[0] == "ptp"] == [
        ("ptp", PTPMode.MOVJ_XYZ, 250.0, 0.0, 140.0, 0.0),
    ]

    # 3. policy="stop" + DobotAlarmError: 큐 정지/알람 해제만 하고 MoveJ 미호출 + RuntimeError
    drv3, ev3 = _make_driver("stop", start_z=140.0)
    drv3.move_arc = _raise_alarm  # type: ignore[method-assign]
    with pytest.raises(RuntimeError, match="정책=stop"):
        drv3.move_c(250.0, 0.0, 140.0, 0.0)
    assert [e[1] for e in ev3 if e[0] == "cmd"] == [
        MSG_SET_QUEUED_CMD_FORCE_STOP_EXEC,
        MSG_SET_QUEUED_CMD_CLEAR,
        MSG_CLEAR_ALL_ALARMS,
    ]
    assert [e for e in ev3 if e[0] == "ptp"] == []

    # 4. 비상정지(InterruptedError): 폴백 없이 즉시 전파
    drv4, ev4 = _make_driver("movej", start_z=140.0)
    drv4.move_arc = lambda *a, **k: (_ for _ in ()).throw(InterruptedError("estop"))  # type: ignore[method-assign]
    with pytest.raises(InterruptedError):
        drv4.move_c(250.0, 0.0, 140.0, 0.0)
    assert ev4 == []


def test_movel_safe_fallback_policies() -> None:
    def _make_driver(policy: str, start_z: float):
        drv = DobotMagicianDriver(movec_fallback_policy=policy)
        events: list[tuple] = []
        waited_indices: list[int] = []

        def _fake_send(msg_id, ctrl=CTRL_READ, params=b""):
            events.append(("cmd", msg_id, ctrl))
            if msg_id == MSG_SET_PTP_CMD:
                return msg_id, ctrl, struct.pack("<Q", 10)
            if msg_id == MSG_SET_WAIT_CMD:
                return msg_id, ctrl, struct.pack("<Q", 11)
            return msg_id, ctrl, b""

        def _fake_wait(target_index, timeout_sec=30.0, *, check_alarms=False):
            waited_indices.append(target_index)
            raise DobotAlarmError("MoveL limit alarm", alarm_codes=[0x21])

        def _fake_get_pose(*, as_tip=True):
            return DobotPose(250.0, 0.0, start_z, 0.0, 0.0, 0.0, 0.0, 0.0)

        def _fake_move_ptp(mode, x_mm, y_mm, z_mm, r_deg=0.0, **kwargs):
            events.append(("ptp", mode, x_mm, y_mm, z_mm, r_deg))
            return 42

        drv._initialized = True
        drv._send_and_recv_locked = _fake_send  # type: ignore[method-assign]
        drv.wait_for_cmd = _fake_wait  # type: ignore[method-assign]
        drv.get_pose = _fake_get_pose  # type: ignore[method-assign]
        drv.move_ptp = _fake_move_ptp  # type: ignore[method-assign]
        return drv, events, waited_indices

    # 1. policy="movej": WAIT 센티넬(11)로 완료 대기 -> 알람 해제(흡착 미해제) -> MoveL 안전고도 복원 -> MoveJ 전환
    drv1, ev1, waited1 = _make_driver("movej", start_z=120.0)
    logs1: list[str] = []
    assert drv1.move_l_safe(-3.0, 232.5, 142.6, 0.0, on_fallback=logs1.append) == 42
    assert waited1 == [11]
    assert [e[1] for e in ev1 if e[0] == "cmd"][:2] == [MSG_SET_PTP_CMD, MSG_SET_WAIT_CMD]
    assert len(logs1) == 1 and "MoveJ" in logs1[0]
    assert [e for e in ev1 if e[0] == "ptp"] == [
        ("ptp", PTPMode.MOVL_XYZ, 250.0, 0.0, 142.6, 0.0),
        ("ptp", PTPMode.MOVJ_XYZ, -3.0, 232.5, 142.6, 0.0),
    ]

    # 2. policy="stop": 즉시 정지 및 RuntimeError
    drv2, ev2, waited2 = _make_driver("stop", start_z=142.6)
    with pytest.raises(RuntimeError, match="MoveL 실패"):
        drv2.move_l_safe(-3.0, 232.5, 142.6, 0.0)
    assert waited2 == [11]
    assert [e for e in ev2 if e[0] == "ptp"] == []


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

            # 3. 캘리브레이션 완료 후 hover_only 실행 성공 (3단계: MoveL 상승 + MoveC 원호 + MoveL 하강)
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
            assert body["executed_steps"] == 3  # MoveL lift + MoveC arc + MoveL descend

            # 4. pick_and_place 전체 실행 (9단계: MoveL -> MoveC -> MoveL -> IO -> MoveL -> MoveC -> MoveL -> IO -> MoveL)
            full_res = client.post(
                "/api/v1/dobot/execute-pick",
                json={
                    "target_color": "RED",
                    "execution_mode": "pick_and_place",
                    "hover_test_offset_mm": 30.0,
                    "use_stable_detection": False,
                },
            )
            assert full_res.status_code == 200
            full_body = full_res.json()
            assert full_body["success"] is True
            assert full_body["executed_steps"] == 9
    finally:
        calibration_manager.reset_to_default(persist=False)


def test_singularity_avoidance_and_reachable_z_helpers() -> None:
    # 1. 유한 선분 -> 원점 최단 거리
    assert abs(min_segment_distance_to_origin(250.0, 0.0, -3.0, 232.5) - 169.6) < 0.5
    assert abs(min_segment_distance_to_origin(200.0, 0.0, 252.0, -51.0) - 200.0) < 0.5

    # 2. 큰 방위각/내부 데드존 관통 -> MoveJ 전환
    use_j_wide, reason_wide = should_use_movej_for_horizontal_transit(250.0, 0.0, -3.0, 232.5)
    assert use_j_wide is True
    assert "반경" in reason_wide or "방위각" in reason_wide

    # 3. 같은 사분면 근거리 및 단순 외측 직선 이동 -> MoveL 유지
    use_j_same, _ = should_use_movej_for_horizontal_transit(-50.0, 260.0, -80.0, 290.0)
    assert use_j_same is False
    use_j_outward, _ = should_use_movej_for_horizontal_transit(200.0, 0.0, 252.0, -51.0)
    assert use_j_outward is False

    # 4. 상부 구형 가동 범위 한계 보호 (r_tip=342mm -> Z 제한, 일반 반경은 유지)
    z_norm, capped_norm = compute_reachable_safe_z_mm(250.0, 0.0, 142.0, min_z_mm=112.0)
    assert capped_norm is False
    assert z_norm == 142.0

    z_far, capped_far = compute_reachable_safe_z_mm(-120.75, 320.48, 142.0, min_z_mm=112.0)
    assert capped_far is True
    assert 112.0 <= z_far < 142.0

    # 실측 0x11/0x12 알람 재현 좌표 (-19.3, 305.5, 142.0): J2/J3 관절 한계 이내로 자동 제한
    z_outer, capped_outer = compute_reachable_safe_z_mm(-19.3, 305.5, 142.0, min_z_mm=97.0)
    assert capped_outer is True
    assert 97.0 <= z_outer <= 110.0

    # 홈 위치 (209.7, 0.0, 142.0)는 한계 이내로 유지, 컨베이어 (275.47, -23.6, 142.0)는 안전 고도로 제한
    z_home, capped_home = compute_reachable_safe_z_mm(209.7, 0.0, 142.0, min_z_mm=97.0)
    assert capped_home is False
    assert z_home == 142.0

    z_conv, capped_conv = compute_reachable_safe_z_mm(275.47, -23.6, 142.0, min_z_mm=97.0)
    assert capped_conv is True
    assert 97.0 <= z_conv <= 135.0


def test_suction_immediate_write_and_readback() -> None:
    drv = DobotMagicianDriver()
    sent: list[tuple[int, int, bytes]] = []

    def _fake_send(msg_id: int, ctrl: int = CTRL_READ, params: bytes = b""):
        sent.append((msg_id, ctrl, params))
        if msg_id == MSG_SET_END_EFFECTOR_SUCTION and ctrl == CTRL_READ:
            return msg_id, ctrl, struct.pack("<BB", 1, 1)
        return msg_id, ctrl, b""

    drv._send_and_recv_locked = _fake_send  # type: ignore[method-assign]
    idx = drv.set_suction_cup(enable=True, suck=True, queued=False, wait_ms=0, wait=False)
    assert idx is None
    assert sent[0] == (MSG_SET_END_EFFECTOR_SUCTION, CTRL_WRITE, struct.pack("<BB", 1, 1))

    assert drv.get_suction_cup_state() == (True, True)
    assert sent[1] == (MSG_SET_END_EFFECTOR_SUCTION, CTRL_READ, b"")


def test_plan_waypoints_uses_movej_for_wide_angle_transit() -> None:
    from core.calibration import plan_dobot_pick_place_waypoints
    from models.schemas import Pose3D

    calibration_manager.reset_to_default(persist=False)
    sample_points = [
        {"label": "p1", "cam_x_m": 0.1259, "cam_y_m": -0.0735, "cam_z_m": 0.598, "dobot_x_mm": -120.75, "dobot_y_mm": 320.48, "dobot_z_mm": 59.37},
        {"label": "p3", "cam_x_m": 0.1124, "cam_y_m": -0.0498, "cam_z_m": 0.574, "dobot_x_mm": -85.43, "dobot_y_mm": 308.78, "dobot_z_mm": 60.39},
        {"label": "p4", "cam_x_m": 0.1142, "cam_y_m": 0.0029, "cam_z_m": 0.518, "dobot_x_mm": -8.7, "dobot_y_mm": 317.54, "dobot_z_mm": 58.7},
        {"label": "p5", "cam_x_m": 0.0824, "cam_y_m": -0.0278, "cam_z_m": 0.551, "dobot_x_mm": -53.43, "dobot_y_mm": 279.17, "dobot_z_mm": 60.5},
    ]
    calibration_manager.solve_and_apply(sample_points, persist=False)
    calibration_manager.update_tuning(
        approach_height_mm=85.0,
        hover_test_offset_mm=0.0,
        conveyor_place_pose_mm=[250.0, 0.0, 50.0],
        use_fixed_pick_z=True,
        fixed_pick_z_mm=57.0,
        workspace_limits_mm={"x": [-180.0, 320.0], "y": [-250.0, 350.0], "z": [-50.0, 175.0]},
        persist=False,
    )

    plan = plan_dobot_pick_place_waypoints(
        Pose3D(x=0.0824, y=-0.0278, z=0.551, frame_id="camera_color_optical_frame"),
        current_pose_mm={"x_mm": 250.0, "y_mm": 0.0, "z_mm": 139.0, "r_deg": 0.0},
        include_place_sequence=True,
    )
    motions = [w["motion"] for w in plan["waypoints"]]
    # 수직 이동은 MoveL 유지, 넓은 방위각 수평 횡단(APPROACH_PICK/PLACE)은 MoveJ로 전환
    assert motions == [
        "MoveL", "MoveJ", "MoveL", "IO_WAIT", "MoveL",
        "MoveJ", "MoveL", "IO_WAIT", "MoveL",
    ]


def test_move_l_safe_proactively_switches_to_movej_when_start_pose_given() -> None:
    drv = DobotMagicianDriver()
    ptp_calls: list[tuple] = []
    fb_logs: list[str] = []

    def _fake_move_ptp(mode, x_mm, y_mm, z_mm, r_deg=0.0, **kwargs):
        ptp_calls.append((mode, x_mm, y_mm, z_mm, r_deg, kwargs.get("check_alarms")))
        return 77

    drv.move_ptp = _fake_move_ptp  # type: ignore[method-assign]
    sp = DobotPose(250.0, 0.0, 142.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    idx = drv.move_l_safe(-3.0, 232.5, 142.0, 0.0, start_pose=sp, on_fallback=fb_logs.append)
    assert idx == 77
    assert ptp_calls == [(PTPMode.MOVJ_XYZ, -3.0, 232.5, 142.0, 0.0, True)]
    assert len(fb_logs) == 1 and "MoveJ" in fb_logs[0]


def test_camera_to_dobot_ray_plane_immune_to_depth_error() -> None:
    import json
    from core.calibration import camera_to_dobot
    from models.schemas import Pose3D

    calib_path = calibration_manager.storage_path
    if calib_path.exists():
        calibration_manager.load_from_file(calib_path)
    else:
        data = json.loads(
            json.dumps(
                {
                    "is_calibrated": True,
                    "matrix_4x4": [
                        [-0.078278, 0.679249, -0.729722, 0.375214],
                        [0.991944, -0.020063, -0.125082, 0.267125],
                        [-0.099602, -0.733634, -0.672206, 0.419753],
                        [0.0, 0.0, 0.0, 1.0],
                    ],
                    "fine_offset_mm": [0.0, 0.0, 0.0],
                    "use_fixed_pick_z": True,
                    "fixed_pick_z_mm": 57.0,
                }
            )
        )
        calibration_manager.matrix_4x4 = __import__("numpy").asarray(data["matrix_4x4"], dtype=float)
        calibration_manager.is_calibrated = True
    calibration_manager.update_tuning(use_fixed_pick_z=True, fixed_pick_z_mm=57.0, persist=False)

    # 경사진 카메라(P4_BLUE 기준)에서 동일 광선 위 +30mm Depth 오차가 생겨도 Ray-Plane XY는 불변(< 0.05mm)
    base_cam = Pose3D(x=0.1142, y=0.0029, z=0.5180, frame_id="camera_color_optical_frame")
    scale = (0.5180 + 0.030) / 0.5180
    noisy_cam = Pose3D(
        x=base_cam.x * scale,
        y=base_cam.y * scale,
        z=base_cam.z * scale,
        frame_id="camera_color_optical_frame",
    )

    p_true = camera_to_dobot(base_cam, enforce_workspace_limits=False, use_ray_plane=True)
    p_noisy_ray = camera_to_dobot(noisy_cam, enforce_workspace_limits=False, use_ray_plane=True)
    p_noisy_3d = camera_to_dobot(noisy_cam, enforce_workspace_limits=False, use_ray_plane=False)

    ray_err_mm = math.hypot(p_noisy_ray.x - p_true.x, p_noisy_ray.y - p_true.y) * 1000.0
    old_3d_err_mm = math.hypot(p_noisy_3d.x - p_true.x, p_noisy_3d.y - p_true.y) * 1000.0
    assert ray_err_mm < 0.05
    assert old_3d_err_mm > 15.0


def test_suction_immediate_succeeds_without_ack_and_matches_magician_ros2_bytes() -> None:
    assert build_packet(MSG_SET_END_EFFECTOR_SUCTION, CTRL_WRITE, struct.pack("<BB", 1, 1)).hex() == "aaaa043e010101bf"
    assert build_packet(MSG_SET_END_EFFECTOR_SUCTION, CTRL_WRITE, struct.pack("<BB", 0, 0)).hex() == "aaaa043e010000c1"

    drv = DobotMagicianDriver()
    calls: list[tuple[int, int, bytes]] = []

    def _timeout_send(msg_id: int, ctrl: int = CTRL_READ, params: bytes = b""):
        calls.append((msg_id, ctrl, params))
        raise TimeoutError("no ACK firmware")

    drv._send_and_recv_locked = _timeout_send  # type: ignore[method-assign]
    drv.clear_alarms()
    assert drv.set_suction_cup(True, True, queued=False, wait_ms=0, wait=False) is None
    assert drv.set_suction_cup(False, False, queued=False, wait_ms=0, wait=False) is None
    assert calls[0] == (MSG_CLEAR_ALL_ALARMS, CTRL_WRITE, b"")
    assert calls[1] == (MSG_SET_END_EFFECTOR_SUCTION, CTRL_WRITE, struct.pack("<BB", 1, 1))
    assert calls[2] == (MSG_SET_END_EFFECTOR_SUCTION, CTRL_WRITE, struct.pack("<BB", 0, 0))


def test_ros2_execute_waypoints_mode_inference_and_job_id():
    import asyncio
    from adapters.base import StepActionResult
    from adapters.ros2_adapters import ROS2DobotAdapter, infer_dobot_execution_mode

    hover_wps = [
        {"name": "LIFT_TO_SAFE_Z", "motion": "MoveL", "x_mm": 250.0, "y_mm": 0.0, "z_mm": 142.0, "r_deg": 0.0},
        {"name": "APPROACH_PICK", "motion": "MoveJ", "x_mm": 73.4, "y_mm": 250.4, "z_mm": 142.0, "r_deg": 0.0},
        {"name": "DESCEND_PICK", "motion": "MoveL", "x_mm": 73.4, "y_mm": 250.4, "z_mm": 57.0, "r_deg": 0.0},
    ]
    pick_wps = hover_wps + [
        {"name": "GRASP_ON", "motion": "IO_WAIT", "x_mm": 73.4, "y_mm": 250.4, "z_mm": 57.0, "r_deg": 0.0},
        {"name": "RETRACT_PICK", "motion": "MoveL", "x_mm": 73.4, "y_mm": 250.4, "z_mm": 142.0, "r_deg": 0.0},
    ]
    full_wps = pick_wps + [
        {"name": "APPROACH_PLACE", "motion": "MoveJ", "x_mm": 275.47, "y_mm": -23.6, "z_mm": 142.0, "r_deg": 0.0},
        {"name": "DESCEND_PLACE", "motion": "MoveL", "x_mm": 275.47, "y_mm": -23.6, "z_mm": 21.34, "r_deg": 0.0},
        {"name": "RELEASE_OFF", "motion": "IO_WAIT", "x_mm": 275.47, "y_mm": -23.6, "z_mm": 21.34, "r_deg": 0.0},
        {"name": "RETRACT_PLACE", "motion": "MoveL", "x_mm": 275.47, "y_mm": -23.6, "z_mm": 142.0, "r_deg": 0.0},
    ]

    assert infer_dobot_execution_mode(hover_wps) == "hover_only"
    assert infer_dobot_execution_mode(pick_wps) == "pick_only"
    assert infer_dobot_execution_mode(full_wps) == "pick_and_place"

    captured: list[dict[str, object]] = []
    adapter = ROS2DobotAdapter.__new__(ROS2DobotAdapter)

    async def _fake_pick_and_place(job_id, pick_pose, place_pose, on_feedback=None):
        captured.append({"job_id": job_id, "pick": pick_pose, "place": place_pose})
        return StepActionResult(success=True, stage="DOBOT_PICK_PLACE", message="ok")

    adapter.pick_and_place = _fake_pick_and_place  # type: ignore[method-assign]

    asyncio.run(adapter.execute_waypoints(hover_wps))
    asyncio.run(adapter.execute_waypoints(pick_wps))
    asyncio.run(adapter.execute_waypoints(full_wps))

    assert captured[0]["job_id"] == "mode:hover_only:web_direct_pick"
    assert captured[0]["place"] == captured[0]["pick"]
    assert captured[1]["job_id"] == "mode:pick_only:web_direct_pick"
    assert captured[1]["place"] == captured[1]["pick"]
    assert captured[2]["job_id"] == "web_direct_pick"
    assert abs(captured[2]["place"].x - 0.2755) < 0.0005  # type: ignore[union-attr]
    assert abs(captured[2]["place"].y - (-0.0236)) < 0.0005  # type: ignore[union-attr]
    assert abs(captured[2]["place"].z - 0.0213) < 0.0005  # type: ignore[union-attr]


def test_dobot_action_server_execution_modes(monkeypatch):
    import importlib
    import sys
    import threading
    import types
    from pathlib import Path

    dobot_pkg_root = Path(__file__).resolve().parents[2] / "logistics_dobot"
    if str(dobot_pkg_root) not in sys.path:
        sys.path.insert(0, str(dobot_pkg_root))

    # rclpy / logistics_interfaces 미설치 환경에서도 순수 분기 로직 검증 가능하도록 스텁 주입
    class _FakeResult:
        success = False
        message = ""

    class _FakeFeedback:
        phase = ""
        progress = 0.0

    class _FakeAction:
        Result = _FakeResult
        Feedback = _FakeFeedback

    for mod_name, attrs in (
        ("rclpy", {}),
        ("rclpy.action", {"ActionServer": object, "CancelResponse": object, "GoalResponse": object}),
        ("rclpy.callback_groups", {"ReentrantCallbackGroup": object}),
        ("rclpy.executors", {"MultiThreadedExecutor": object}),
        ("rclpy.node", {"Node": object}),
        ("geometry_msgs", {}),
        ("geometry_msgs.msg", {"PoseStamped": object}),
        ("std_srvs", {}),
        ("std_srvs.srv", {"SetBool": object, "Trigger": object}),
        ("logistics_interfaces", {}),
        ("logistics_interfaces.action", {"DobotPickPlace": _FakeAction}),
    ):
        if mod_name not in sys.modules:
            stub = types.ModuleType(mod_name)
            for k, v in attrs.items():
                setattr(stub, k, v)
            monkeypatch.setitem(sys.modules, mod_name, stub)

    das = importlib.import_module("logistics_dobot.dobot_action_server")

    assert das.parse_execution_mode("mode:hover_only:web_direct_pick") == "hover_only"
    assert das.parse_execution_mode("mode:pick_only:web_direct_pick") == "pick_only"
    assert das.parse_execution_mode("web_direct_pick") == "pick_and_place"
    assert das.parse_execution_mode("job_001") == "pick_and_place"

    def _run_mode(job_id: str):
        srv = das.LogisticsDobotActionServer.__new__(das.LogisticsDobotActionServer)
        srv.mock_mode = True
        srv.driver = None
        srv.tool_type = "suction"
        srv.approach_height_mm = 85.0
        srv.z_max_mm = 175.0
        srv.movec_fallback_policy = "movej"
        srv._lock = threading.Lock()
        srv._cancel_requested = threading.Event()
        srv._mock_pose = das.DobotPose(250.0, 0.0, 142.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        srv.get_parameter = lambda _name: types.SimpleNamespace(value=59.7)
        srv.get_logger = lambda: types.SimpleNamespace(
            info=lambda *_a, **_k: None,
            warn=lambda *_a, **_k: None,
            error=lambda *_a, **_k: None,
            debug=lambda *_a, **_k: None,
        )

        moves: list[tuple[str, float, float, float]] = []
        tools: list[bool] = []
        phases: list[str] = []

        def _spy_move(_mode, x, y, z, r):
            moves.append(("MOVE", round(x, 2), round(y, 2), round(z, 2)))
            srv._mock_pose = das.DobotPose(x, y, z, r, 0.0, 0.0, 0.0, 0.0)

        def _spy_move_l_safe(x, y, z, r, start_pose=None, on_fallback=None):
            moves.append(("SAFE_TRANSIT", round(x, 2), round(y, 2), round(z, 2)))
            srv._mock_pose = das.DobotPose(x, y, z, r, 0.0, 0.0, 0.0, 0.0)

        def _spy_tool(active: bool):
            tools.append(active)
            return f"enable={active}, suck={active}"

        srv._move = _spy_move
        srv._move_l_safe = _spy_move_l_safe
        srv._set_tool = _spy_tool

        def _pose_msg(xm, ym, zm):
            return types.SimpleNamespace(
                pose=types.SimpleNamespace(
                    position=types.SimpleNamespace(x=xm, y=ym, z=zm),
                    orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                )
            )

        req = types.SimpleNamespace(
            job_id=job_id,
            pick_pose=_pose_msg(0.0734, 0.2504, 0.057),
            place_pose=_pose_msg(0.2755, -0.0236, 0.0213),
        )
        state = {"succeeded": False}
        gh = types.SimpleNamespace(
            request=req,
            publish_feedback=lambda fb: phases.append(fb.phase),
            succeed=lambda: state.__setitem__("succeeded", True),
            canceled=lambda: None,
            abort=lambda: None,
        )
        res = srv._execute_pick_place(gh)
        return state["succeeded"], res, moves, tools, phases

    ok, res, moves, tools, phases = _run_mode("mode:hover_only:web_direct_pick")
    assert ok and res.success
    assert len(moves) == 3
    assert tools == []
    assert moves[-1] == ("MOVE", 73.4, 250.4, 57.0)
    assert phases[-1] == "HOVER_ARRIVED"

    ok, res, moves, tools, phases = _run_mode("mode:pick_only:web_direct_pick")
    assert ok and res.success
    assert len(moves) == 4
    assert tools == [True]
    assert moves[-1] == ("MOVE", 73.4, 250.4, 142.0)
    assert phases[-1] == "PICK_HOLDING"

    ok, res, moves, tools, phases = _run_mode("web_direct_pick")
    assert ok and res.success
    assert len(moves) == 7
    assert tools == [True, False]
    assert moves[5] == ("MOVE", 275.5, -23.6, 21.3)
    assert moves[6] == ("MOVE", 275.5, -23.6, 135.0)
    assert phases[-1] == "RETRACT_PLACE"
