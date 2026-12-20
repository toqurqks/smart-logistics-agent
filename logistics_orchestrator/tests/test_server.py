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

from fastapi.testclient import TestClient

from config import ServerConfig
from main import create_app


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
        # 내장 웹 페이지 정상 응답 확인
        page = client.get("/")
        assert page.status_code == 200
        assert "agentic logistics" in page.text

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

