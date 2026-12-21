"""
중앙 관제 서버 핵심 기능 자동 검증 테스트.

검증 항목:
1. 웹 수동 버튼(Fallback)으로 6단계 전체 공정 완료 (TurtleBot ON)
2. TurtleBot 설정 OFF 시 SO-ARM 완료 후 즉시 COMPLETED 전환
3. Whisper+LLM JSON 입력(`/api/v1/workflow/llm-trigger`) 파싱 및 완료
4. 카메라 -> Dobot 좌표 변환 결과 포함 확인
5. 단계 강제 실패 시 ERROR 전환 및 중복 요청 409 차단 + Reset 복구
6. 실행 중 비상 정지(ABORT) 및 LLM 중단 명령 처리
"""

from __future__ import annotations

import time

import pytest
from fastapi.testclient import TestClient

from config import ServerConfig
from core.calibration import calibration_manager
from main import create_app


@pytest.fixture(autouse=True)
def _isolate_calibration_state():
    """실제 현장에서 저장된 calibration_data.json을 훼손하지 않고 단위 테스트를 격리합니다."""
    calibration_manager.reset_to_default(persist=False)
    yield
    if calibration_manager.storage_path.exists():
        calibration_manager.load_from_file(calibration_manager.storage_path)
    else:
        calibration_manager.reset_to_default(persist=False)


def _wait_until_terminal(client: TestClient, timeout_sec: float = 5.0) -> dict:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        status = client.get("/api/v1/status").json()
        if status["state"] in {"COMPLETED", "ERROR", "ABORTED"}:
            return status
        time.sleep(0.05)
    raise AssertionError("워크플로우가 제한 시간 내에 종료되지 않았습니다.")


def test_full_manual_workflow_with_turtlebot_on() -> None:
    app = create_app(ServerConfig(default_adapter_mode="mock", enable_turtlebot_step=True))
    with TestClient(app) as client:
        client.patch(
            "/api/v1/mock/config",
            json={
                "step_delay_sec": 0.05,
                "fail_stage": None,
                "override_camera_x": 0.05,
                "override_camera_y": -0.03,
                "override_camera_z": 0.45,
            },
        )
        res = client.post("/api/v1/workflow/manual-trigger", json={"target_color": "RED", "quantity": 1})
        assert res.status_code == 200

        final = _wait_until_terminal(client)
        assert final["state"] == "COMPLETED"
        assert final["camera_pose"]["frame_id"] == "camera_color_optical_frame"
        assert final["dobot_pose"]["frame_id"] == "dobot_base_frame"
        assert final["dobot_pose_mm"] is not None

        logs = client.get("/api/v1/logs").json()
        stages = {entry["stage"] for entry in logs}
        assert {"DETECTING", "DOBOT_PICK_PLACE", "RAIL_TRANSFER", "SOARM_SORT", "TURTLEBOT_DELIVERY", "COMPLETED"} <= stages


def test_turtlebot_toggle_off_skips_delivery() -> None:
    app = create_app(ServerConfig(default_adapter_mode="mock", enable_turtlebot_step=False))
    with TestClient(app) as client:
        client.patch(
            "/api/v1/mock/config",
            json={
                "step_delay_sec": 0.05,
                "fail_stage": None,
                "override_camera_x": 0.02,
                "override_camera_y": 0.01,
                "override_camera_z": 0.44,
            },
        )
        res = client.post(
            "/api/v1/workflow/llm-trigger",
            json={
                "action": "start_workflow",
                "target_color": "파란 블록",
                "quantity": 1,
                "raw_text": "파란 블록 분류해줘",
            },
        )
        assert res.status_code == 200

        final = _wait_until_terminal(client)
        assert final["state"] == "COMPLETED"
        assert final["active_source"] == "llm"
        assert final["target_color"] == "BLUE"

        logs = client.get("/api/v1/logs").json()
        stages = {entry["stage"] for entry in logs}
        assert "SOARM_SORT" in stages
        assert "TURTLEBOT_DELIVERY" not in stages


def test_failure_blocks_new_jobs_until_reset() -> None:
    app = create_app(ServerConfig(default_adapter_mode="mock", enable_turtlebot_step=True))
    with TestClient(app) as client:
        client.patch(
            "/api/v1/mock/config",
            json={
                "step_delay_sec": 0.05,
                "fail_stage": "RAIL_TRANSFER",
                "override_camera_x": 0.05,
                "override_camera_y": -0.03,
                "override_camera_z": 0.45,
            },
        )
        res = client.post("/api/v1/workflow/manual-trigger", json={"target_color": "RED", "quantity": 1})
        assert res.status_code == 200

        final = _wait_until_terminal(client)
        assert final["state"] == "ERROR"
        assert "컨베이어" in (final["last_error"] or "")

        # ERROR 상태에서는 Reset 전까지 새 작업 차단(409)
        blocked = client.post("/api/v1/workflow/manual-trigger", json={"target_color": "BLUE", "quantity": 1})
        assert blocked.status_code == 409

        # Reset 후 IDLE 복귀
        reset_res = client.post("/api/v1/workflow/reset")
        assert reset_res.status_code == 200
        assert reset_res.json()["state"] == "IDLE"


def test_llm_abort_and_dashboard_html() -> None:
    app = create_app(ServerConfig(default_adapter_mode="mock", enable_turtlebot_step=True))
    with TestClient(app) as client:
        # 내장 웹 페이지 및 정적 CSS/JS 정상 응답 확인
        page = client.get("/")
        assert page.status_code == 200
        assert "agentic logistics" in page.text
        assert client.get("/static/styles.css").status_code == 200
        assert client.get("/static/app.js").status_code == 200

        # LLM 중단 명령 테스트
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
        client.post("/api/v1/workflow/manual-trigger", json={"target_color": "RED", "quantity": 1})
        time.sleep(0.1)
        abort_res = client.post(
            "/api/v1/workflow/llm-trigger",
            json={"action": "abort", "raw_text": "멈춰"},
        )
        assert abort_res.status_code == 200
        assert abort_res.json()["state"] == "ABORTED"


def test_websocket_snapshot_and_live_stream() -> None:
    app = create_app(ServerConfig(default_adapter_mode="mock", enable_turtlebot_step=False))
    with TestClient(app) as client:
        client.patch(
            "/api/v1/mock/config",
            json={
                "step_delay_sec": 0.05,
                "fail_stage": None,
                "override_camera_x": 0.05,
                "override_camera_y": -0.03,
                "override_camera_z": 0.45,
            },
        )
        with client.websocket_connect("/ws/status") as ws:
            snapshot = ws.receive_json()
            assert snapshot["type"] == "snapshot"
            assert snapshot["status"]["state"] == "IDLE"

            res = client.post("/api/v1/workflow/manual-trigger", json={"target_color": "RED", "quantity": 1})
            assert res.status_code == 200

            seen_states = set()
            for _ in range(40):
                msg = ws.receive_json()
                state = msg["status"]["state"]
                seen_states.add(state)
                if state == "COMPLETED" and msg["type"] == "history_update":
                    break

            assert {"DETECTING", "DOBOT_PICK_PLACE", "RAIL_TRANSFER", "SOARM_SORT", "COMPLETED"} <= seen_states


def test_vision_detections_snapshot_and_config_endpoints() -> None:
    app = create_app(ServerConfig(default_adapter_mode="mock", enable_turtlebot_step=False))
    with TestClient(app) as client:
        # 1. 탐지된 물체 목록 조회 (ALL -> RED, BLUE 2개)
        det_res = client.get("/api/v1/vision/detections", params={"target_color": "ALL", "refresh": True})
        assert det_res.status_code == 200
        body = det_res.json()
        assert body["adapter_mode"] == "mock"
        assert body["count"] == 2
        colors = {obj["color_label"] for obj in body["objects"]}
        assert colors == {"RED", "BLUE"}
        assert body["objects"][0]["camera_pose"]["frame_id"] == "camera_color_optical_frame"
        assert body["objects"][0]["dobot_pose_mm"] is not None

        # 2. RED 필터 조회
        red_res = client.get("/api/v1/vision/detections", params={"target_color": "RED"})
        assert red_res.status_code == 200
        assert red_res.json()["count"] == 1
        assert red_res.json()["objects"][0]["color_label"] == "RED"

        # 3. 스냅샷 JPEG 반환 확인
        snap_res = client.get("/api/v1/vision/snapshot.jpg", params={"target_color": "ALL"})
        assert snap_res.status_code == 200
        assert snap_res.headers["content-type"].startswith("image/jpeg")
        assert snap_res.content[:2] == b"\xff\xd8"

        # 4. 비전 설정 변경 (모드 + ROI)
        cfg_res = client.patch(
            "/api/v1/vision/config",
            json={"detector_mode": "hsv", "roi_xyxy": [300, 20, 610, 310], "show_depth": True},
        )
        assert cfg_res.status_code == 200
        cfg_body = cfg_res.json()
        assert cfg_body["detector_mode"] == "hsv"
        assert cfg_body["roi_xyxy"] == [300, 20, 610, 310]
        assert cfg_body["show_depth"] is True

        # 5. ROI 해제
        clear_res = client.patch("/api/v1/vision/config", json={"roi_xyxy": []})
        assert clear_res.status_code == 200
        assert clear_res.json()["roi_xyxy"] is None


def test_calibration_solve_tuning_and_dobot_movej_movel_plan() -> None:
    from core.calibration import calibration_manager

    app = create_app(ServerConfig(default_adapter_mode="mock", enable_turtlebot_step=False))
    try:
        calibration_manager.reset_to_default(persist=False)
        with TestClient(app) as client:
            # 1. 6개 기준점으로 Hand-Eye 캘리브레이션 계산 및 적용
            sample_points = [
                {"label": "center", "cam_x_m": 0.000, "cam_y_m": 0.000, "cam_z_m": 0.450, "dobot_x_mm": 220.0, "dobot_y_mm": 0.0, "dobot_z_mm": 30.0},
                {"label": "top_left", "cam_x_m": 0.060, "cam_y_m": -0.050, "cam_z_m": 0.450, "dobot_x_mm": 270.0, "dobot_y_mm": -60.0, "dobot_z_mm": 30.0},
                {"label": "top_right", "cam_x_m": -0.060, "cam_y_m": -0.050, "cam_z_m": 0.450, "dobot_x_mm": 270.0, "dobot_y_mm": 60.0, "dobot_z_mm": 30.0},
                {"label": "bottom_left", "cam_x_m": 0.060, "cam_y_m": 0.050, "cam_z_m": 0.450, "dobot_x_mm": 170.0, "dobot_y_mm": -60.0, "dobot_z_mm": 30.0},
                {"label": "bottom_right", "cam_x_m": -0.060, "cam_y_m": 0.050, "cam_z_m": 0.450, "dobot_x_mm": 170.0, "dobot_y_mm": 60.0, "dobot_z_mm": 30.0},
                {"label": "elevated", "cam_x_m": 0.010, "cam_y_m": -0.020, "cam_z_m": 0.410, "dobot_x_mm": 240.0, "dobot_y_mm": -10.0, "dobot_z_mm": 70.0},
            ]
            solve_res = client.post(
                "/api/v1/calibration/solve",
                json={"points": sample_points, "persist": False},
            )
            assert solve_res.status_code == 200
            solved = solve_res.json()
            assert solved["is_calibrated"] is True
            assert solved["rmse_mm"] < 0.05
            assert abs(solved["det_rotation"] - 1.0) < 1e-4

            # 2. 허공 안전 테스트 (+30mm) + 미세 보정 (+2, -1, 0 mm) 적용
            tune_res = client.patch(
                "/api/v1/calibration/tuning",
                json={
                    "fine_offset_mm": [2.0, -1.0, 0.0],
                    "approach_height_mm": 55.0,
                    "hover_test_offset_mm": 30.0,
                    "persist": False,
                },
            )
            assert tune_res.status_code == 200
            assert tune_res.json()["hover_test_offset_mm"] == 30.0

            # 3. 지시된 블록(RED) MoveJ / MoveL 픽킹 경로 생성 검증
            # Mock 기본 카메라 좌표: (0.05, -0.03, 0.45) -> 변환 (250, -50, 30) + fine(2,-1,0) + hover(0,0,30) = (252, -51, 60)mm
            plan_res = client.post(
                "/api/v1/dobot/plan-pick",
                json={"target_color": "RED", "include_place_sequence": True, "use_stable_detection": False},
            )
            assert plan_res.status_code == 200
            plan = plan_res.json()
            assert plan["detected"] is True
            assert plan["is_calibrated"] is True
            assert plan["in_workspace"] is True
            assert plan["safe_to_execute"] is True

            mm = plan["dobot_pick_pose_mm"]
            assert abs(mm["x_mm"] - 252.0) < 0.5
            assert abs(mm["y_mm"] - (-51.0)) < 0.5
            assert abs(mm["z_mm"] - 60.0) < 0.5

            wps = plan["waypoints"]
            assert len(wps) == 8
            assert [w["motion"] for w in wps] == [
                "MoveJ", "MoveL", "IO_WAIT", "MoveL",
                "MoveJ", "MoveL", "IO_WAIT", "MoveL",
            ]
            # 접근 상공은 파지 위치보다 +55mm 높아야 함 (60 + 55 = 115mm)
            assert abs(wps[0]["z_mm"] - 115.0) < 0.5
            assert abs(wps[1]["z_mm"] - 60.0) < 0.5
            assert wps[2]["suction"] is True
            assert wps[6]["suction"] is False

            # 4. Depth <= 0 비정상 카메라 좌표 차단 확인 (422)
            bad_res = client.post(
                "/api/v1/dobot/plan-pick",
                json={
                    "target_color": "RED",
                    "camera_pose": {
                        "x": 0.0,
                        "y": 0.0,
                        "z": 0.0,
                        "frame_id": "camera_color_optical_frame",
                    },
                },
            )
            assert bad_res.status_code == 422
    finally:
        calibration_manager.reset_to_default(persist=False)



