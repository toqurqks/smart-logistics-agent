"""조원 `factory_voice` LLM 음성 명령 모듈 <-> `logistics_orchestrator` 통합 테스트."""

from __future__ import annotations

import time
from uuid import uuid4

from fastapi.testclient import TestClient

from config import ServerConfig
from main import create_app


def _make_voice_test_app():
    return create_app(
        ServerConfig(
            default_adapter_mode="mock",
            enable_turtlebot_step=False,
            voice_llm_mode="mock",
        )
    )


def _wait_for_state(client: TestClient, expected: str, timeout_sec: float = 3.0) -> str:
    deadline = time.monotonic() + timeout_sec
    last = ""
    while time.monotonic() < deadline:
        last = client.get("/api/v1/status").json()["state"]
        if last == expected:
            return last
        time.sleep(0.03)
    return last


def test_voice_status_and_config_endpoints() -> None:
    app = _make_voice_test_app()
    with TestClient(app) as client:
        st = client.get("/api/v1/voice/status")
        assert st.status_code == 200
        body = st.json()
        assert body["llm_mode"] == "mock"
        assert body["active_parser"] == "mock"

        upd = client.patch("/api/v1/voice/config", json={"llm_mode": "auto", "model": "qwen3.5:9b"})
        assert upd.status_code == 200
        assert upd.json()["llm_mode"] == "auto"
        assert upd.json()["configured_model"] == "qwen3.5:9b"

        bad = client.patch("/api/v1/voice/config", json={"llm_mode": "invalid"})
        assert bad.status_code == 422


def test_voice_command_accept_normalize_clarify_reject_duplicate_and_abort() -> None:
    app = _make_voice_test_app()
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

        # 1. 정상 명령: 빨간 블록 하나 분류해 줘 -> ACCEPTED + RED + 1 -> COMPLETED
        uid1 = str(uuid4())
        r1 = client.post("/api/v1/voice/command", json={"text": "빨간 블록 하나 분류해 줘", "request_id": uid1})
        assert r1.status_code == 200
        b1 = r1.json()
        assert b1["accepted"] is True
        assert b1["status"] == "ACCEPTED"
        assert b1["color"] == "RED"
        assert b1["quantity"] == 1
        assert _wait_for_state(client, "COMPLETED") == "COMPLETED"

        # 2. 동일 request_id 중복 호출 -> DUPLICATE 차단
        dup = client.post("/api/v1/voice/command", json={"text": "빨간 블록 하나 분류해 줘", "request_id": uid1})
        assert dup.status_code == 200
        assert dup.json()["accepted"] is False
        assert dup.json()["status"] == "DUPLICATE"

        client.post("/api/v1/workflow/reset")

        # 3. ASR 발음 오인식 보정: '바람 블록 하나 옮겨줘' -> '파랑 블록 하나 분류해 줘' (BLUE)
        r2 = client.post("/api/v1/voice/command", json={"text": "바람 블록 하나 옮겨줘"})
        assert r2.status_code == 200
        b2 = r2.json()
        assert b2["accepted"] is True
        assert b2["status"] == "ACCEPTED"
        assert b2["normalized_text"] == "파랑 블록 하나 분류해 줘"
        assert b2["color"] == "BLUE"
        assert _wait_for_state(client, "COMPLETED") == "COMPLETED"

        client.post("/api/v1/workflow/reset")

        # 4. 수량 누락: '파랑 블록 분류해 줘' -> CLARIFY (IDLE 유지)
        r3 = client.post("/api/v1/voice/command", json={"text": "파랑 블록 분류해 줘"})
        assert r3.status_code == 200
        assert r3.json()["accepted"] is False
        assert r3.json()["status"] == "CLARIFY"
        assert client.get("/api/v1/status").json()["state"] == "IDLE"

        # 5. 부정문: '빨간 블록 하나 분류하지 마' -> REJECTED (IDLE 유지)
        r4 = client.post("/api/v1/voice/command", json={"text": "빨간 블록 하나 분류하지 마"})
        assert r4.status_code == 200
        assert r4.json()["accepted"] is False
        assert r4.json()["status"] == "REJECTED"
        assert client.get("/api/v1/status").json()["state"] == "IDLE"

        # 6. 중단 명령: 진행 중 '멈춰' -> ABORTED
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
        time.sleep(0.08)
        r5 = client.post("/api/v1/voice/command", json={"text": "멈춰"})
        assert r5.status_code == 200
        assert r5.json()["accepted"] is True
        assert r5.json()["status"] == "ABORTED"
        assert client.get("/api/v1/status").json()["state"] == "ABORTED"
