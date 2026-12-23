"""
Raspberry Pi 5 컨베이어 벨트 TCP 직접 제어 어댑터 (`RAIL_MODE=tcp`).

라즈베리파이(`rp5@192.168.110.137`)의 `/home/rp5/conveyor_server.py` (TCP :5005,
줄바꿈 구분 JSON 프로토콜: `START_CW`, `STOP`, `SERVO`, `STATUS`)와 직접 통신합니다.
"""

from __future__ import annotations

import asyncio
import json
import socket
import threading
import time
from typing import Any

from adapters.base import FeedbackCallback, RailAdapter
from config import ServerConfig
from models.schemas import StepActionResult


class TcpRailAdapter(RailAdapter):
    """Raspberry Pi 5 `/home/rp5/conveyor_server.py` TCP JSON-line 어댑터."""

    mode = "tcp"

    def __init__(self, cfg: ServerConfig) -> None:
        self.cfg = cfg
        self.host: str = cfg.rail_tcp_host
        self.port: int = int(cfg.rail_tcp_port)
        self.transfer_duration_sec: float = float(cfg.rail_transfer_duration_sec)
        self.direction: str = "CW" if cfg.rail_direction.strip().upper() == "CW" else "CCW"
        self._cancel_event = threading.Event()

    def _start_cmd_name(self, direction: str | None = None) -> str:
        eff = (direction or self.direction).strip().upper()
        return "START_CW" if eff == "CW" else "START_CCW"

    def _send_cmd_sync(self, payload: dict[str, Any], timeout_sec: float = 2.0) -> dict[str, Any]:
        raw = (json.dumps(payload) + "\n").encode("utf-8")
        with socket.create_connection((self.host, self.port), timeout=timeout_sec) as sock:
            sock.settimeout(timeout_sec)
            sock.sendall(raw)
            with sock.makefile("rb") as stream:
                line = stream.readline(1024)
        if not line:
            raise RuntimeError(f"컨베이어 서버({self.host}:{self.port})가 빈 응답을 반환했습니다.")
        reply = json.loads(line.decode("utf-8").strip())
        if not isinstance(reply, dict) or reply.get("ok") is not True:
            raise RuntimeError(f"컨베이어 명령 실패 ({payload.get('cmd')}): {reply}")
        return reply

    def _stop_with_retry_sync(self) -> dict[str, Any]:
        """`conveyor_run.py`와 동일하게 정지 확인을 최대 3회 재시도합니다."""
        last_err: Exception | None = None
        for _ in range(3):
            try:
                reply = self._send_cmd_sync({"cmd": "STOP"}, timeout_sec=1.5)
                if reply.get("running") is False:
                    return reply
                return reply
            except Exception as exc:
                last_err = exc
                time.sleep(0.15)
        raise RuntimeError(
            f"컨베이어 STOP 응답 확인 실패 ({self.host}:{self.port}): {last_err}"
        )

    async def is_ready(self) -> bool:
        try:
            await asyncio.to_thread(self._send_cmd_sync, {"cmd": "STATUS"}, 1.5)
            return True
        except Exception:
            return False

    async def get_status(self) -> dict[str, Any]:
        try:
            reply = await asyncio.to_thread(self._send_cmd_sync, {"cmd": "STATUS"}, 1.5)
            return {
                "connected": True,
                "mode": self.mode,
                "host": self.host,
                "port": self.port,
                "running": bool(reply.get("running", False)),
                "direction": str(reply.get("direction", self.direction)),
                "angle": int(reply.get("angle", 135)),
                "transfer_sec": self.transfer_duration_sec,
                "message": "컨베이어 TCP 서버 연결됨",
            }
        except Exception as exc:
            return {
                "connected": False,
                "mode": self.mode,
                "host": self.host,
                "port": self.port,
                "running": False,
                "direction": self.direction,
                "angle": 135,
                "transfer_sec": self.transfer_duration_sec,
                "message": f"컨베이어 서버 미연결 ({self.host}:{self.port}): {exc}",
            }

    async def start(self, direction: str | None = None) -> dict[str, Any]:
        self._cancel_event.clear()
        cmd = self._start_cmd_name(direction)
        eff_dir = "CW" if cmd == "START_CW" else "CCW"
        reply = await asyncio.to_thread(self._send_cmd_sync, {"cmd": cmd}, 2.0)
        return {
            "ok": True,
            "mode": self.mode,
            "running": bool(reply.get("running", True)),
            "direction": eff_dir,
            "message": f"컨베이어 연속 가동 시작 ({eff_dir})",
        }

    async def stop(self) -> dict[str, Any]:
        self._cancel_event.set()
        reply = await asyncio.to_thread(self._stop_with_retry_sync)
        return {
            "ok": True,
            "mode": self.mode,
            "running": bool(reply.get("running", False)),
            "message": "컨베이어 정지 확인 완료",
        }

    async def set_servo(self, angle: int) -> dict[str, Any]:
        clamped = max(90, min(180, int(angle)))
        reply = await asyncio.to_thread(self._send_cmd_sync, {"cmd": "SERVO", "angle": clamped}, 3.0)
        return {
            "ok": True,
            "mode": self.mode,
            "angle": int(reply.get("angle", clamped)),
            "message": f"컨베이어 서보 각도 {int(reply.get('angle', clamped))}° 이동 완료",
        }

    async def transfer(
        self,
        job_id: str,
        target_zone: str = "SOARM_SORT_ZONE",
        on_feedback: FeedbackCallback | None = None,
        duration_sec: float | None = None,
        direction: str | None = None,
    ) -> StepActionResult:
        dur = max(0.1, float(duration_sec if duration_sec is not None else self.transfer_duration_sec))
        cmd = self._start_cmd_name(direction)
        eff_dir = "CW" if cmd == "START_CW" else "CCW"
        self._cancel_event.clear()
        if on_feedback:
            await on_feedback(f"[TCP Rail] 컨베이어 가동 시작 ({self.host}:{self.port}, {eff_dir}, {dur:.1f}초 이송)")

        started = False
        try:
            await asyncio.to_thread(self._send_cmd_sync, {"cmd": cmd}, 2.0)
            started = True

            deadline = time.monotonic() + dur
            reported_half = False
            while time.monotonic() < deadline:
                if self._cancel_event.is_set():
                    return StepActionResult(
                        success=False,
                        stage="RAIL_TRANSFER",
                        message="[TCP Rail] 정지/비상정지 요청으로 이송이 중단되었습니다.",
                        details={"job_id": job_id, "target_zone": target_zone, "arrived_at_end": False},
                    )
                if not reported_half and (deadline - time.monotonic()) <= dur * 0.5:
                    reported_half = True
                    if on_feedback:
                        await on_feedback(f"[TCP Rail] {target_zone} 방향 이송 중... (50%)")
                await asyncio.sleep(min(0.15, max(0.02, deadline - time.monotonic())))

            return StepActionResult(
                success=True,
                stage="RAIL_TRANSFER",
                message=f"[TCP Rail] 정량 이송 완료 ({dur:.1f}초 구동 후 자동 정지, {target_zone})",
                details={
                    "job_id": job_id,
                    "target_zone": target_zone,
                    "arrived_at_end": True,
                    "duration_sec": dur,
                },
            )
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            return StepActionResult(
                success=False,
                stage="RAIL_TRANSFER",
                message=f"[TCP Rail] 컨베이어 통신/구동 오류: {exc}",
                details={"job_id": job_id, "target_zone": target_zone, "arrived_at_end": False},
            )
        finally:
            if started:
                try:
                    await asyncio.to_thread(self._stop_with_retry_sync)
                except Exception:
                    pass

    async def emergency_stop(self) -> None:
        self._cancel_event.set()
        try:
            await asyncio.to_thread(self._stop_with_retry_sync)
        except Exception:
            pass
