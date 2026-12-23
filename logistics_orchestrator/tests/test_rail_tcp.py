"""Raspberry Pi 5 컨베이어 벨트 TCP JSON-line 어댑터(`RAIL_MODE=tcp`) 통합 테스트."""

from __future__ import annotations

import json
import socketserver
import threading
import time

from fastapi.testclient import TestClient

from config import ServerConfig
from main import create_app


class _FakeConveyorServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True

    def __init__(self, server_address):
        super().__init__(server_address, _FakeConveyorHandler)
        self.running = False
        self.angle = 135
        self.commands: list[dict] = []
        self.state_lock = threading.Lock()


class _FakeConveyorHandler(socketserver.StreamRequestHandler):
    def handle(self) -> None:
        line = self.rfile.readline(1024).decode("utf-8").strip()
        if not line:
            return
        req = json.loads(line)
        cmd = req.get("cmd")
        srv: _FakeConveyorServer = self.server  # type: ignore[assignment]
        with srv.state_lock:
            srv.commands.append(req)
            if cmd in ("START_CW", "START_CCW"):
                srv.running = True
                res = {"ok": True, "running": True, "direction": "CW" if cmd == "START_CW" else "CCW"}
            elif cmd == "STOP":
                srv.running = False
                res = {"ok": True, "running": False}
            elif cmd == "SERVO":
                srv.angle = max(90, min(180, int(req.get("angle", 135))))
                res = {"ok": True, "angle": srv.angle}
            elif cmd == "STATUS":
                res = {"ok": True, "running": srv.running, "angle": srv.angle}
            else:
                res = {"ok": False, "error": "unknown cmd"}
        self.wfile.write((json.dumps(res) + "\n").encode("utf-8"))


def test_tcp_rail_endpoints_and_full_voice_workflow() -> None:
    srv = _FakeConveyorServer(("127.0.0.1", 0))
    port = srv.server_address[1]
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    try:
        cfg = ServerConfig(
            default_adapter_mode="mock",
            rail_mode="tcp",
            rail_tcp_host="127.0.0.1",
            rail_tcp_port=port,
            rail_transfer_duration_sec=0.25,
            enable_turtlebot_step=False,
            voice_llm_mode="mock",
        )
        app = create_app(cfg)
        with TestClient(app) as client:
            # 1. 상태 조회
            st = client.get("/api/v1/rail/status")
            assert st.status_code == 200
            assert st.json()["connected"] is True
            assert st.json()["mode"] == "tcp"
            assert st.json()["running"] is False

            # 2. 연속 시작 / 정지 / 서보 이동
            assert client.post("/api/v1/rail/start").json()["running"] is True
            assert srv.running is True
            assert client.post("/api/v1/rail/stop").json()["running"] is False
            assert srv.running is False
            assert client.post("/api/v1/rail/servo", json={"angle": 160}).json()["angle"] == 160
            assert srv.angle == 160

            # 3. 정량 이송 테스트 (START_CW 후 자동 STOP 확인)
            srv.commands.clear()
            tr = client.post("/api/v1/rail/transfer", json={"duration_sec": 0.2})
            assert tr.status_code == 200
            assert tr.json()["success"] is True
            assert tr.json()["details"]["arrived_at_end"] is True
            assert srv.running is False
            cmds = [c["cmd"] for c in srv.commands]
            assert "START_CCW" in cmds and cmds[-1] == "STOP"

            # 4. 전체 공정(음성 명령 -> Mock Vision/Dobot -> 실제 TCP Rail -> Mock SO-ARM -> COMPLETED)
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
            srv.commands.clear()
            vr = client.post("/api/v1/voice/command", json={"text": "빨간 블록 하나 분류해 줘"})
            assert vr.status_code == 200 and vr.json()["accepted"] is True

            deadline = time.monotonic() + 4.0
            final_state = ""
            while time.monotonic() < deadline:
                final_state = client.get("/api/v1/status").json()["state"]
                if final_state == "COMPLETED":
                    break
                time.sleep(0.03)
            assert final_state == "COMPLETED"
            assert srv.running is False
            assert any(c["cmd"] == "START_CCW" for c in srv.commands)
    finally:
        srv.shutdown()
        srv.server_close()
