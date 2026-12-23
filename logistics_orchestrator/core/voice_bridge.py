"""
조원 제작 `factory_voice` / `factory_interfaces` LLM 음성 명령 모듈 연동 브릿지.

두 가지 경로를 모두 지원합니다:
1. **웹 서버 직접 처리 (`/api/v1/voice/*`)**:
   - `factory_voice.intent`의 한국어 ASR 보정(`normalize_spoken`), 의도 검증(`validate`),
     재질문 생성(`clarification`), Ollama Qwen 파서(`ollama_parser`) 및 규칙 기반 모의 파서(`mock`) 재사용
   - `llm_mode="auto"`일 때 로컬 Ollama에 Qwen 모델이 설치되어 있으면 자동 사용,
     없으면 규칙 기반 한국어 파서로 즉시 동작 (현재 PC의 `llama3.2:3b`는 Qwen 전용 스키마 검증과 불일치하므로 자동 스킵)
   - 오디오 업로드는 `faster-whisper`가 설치된 경우 자동 전사, 미설치 시 브라우저 Web Speech API 폴백 안내
2. **ROS 2 `SubmitSortJob` 서비스 브릿지**:
   - ROS 2 모드 기동 시 `/mock/factory/submit_sort_job` 및 `/factory/submit_sort_job` 서비스를
     `ROS2BridgeManager` 노드에 등록하여 조원의 `voice_stt` + `voice_trigger` + `voice_monitor`가
     별도 코드 수정 없이 본 오케스트레이터를 직접 호출할 수 있게 연결
"""

from __future__ import annotations

import asyncio
import importlib.util
import io
import json
import re
import sys
import threading
from collections import deque
from collections.abc import Callable
from http.client import HTTPConnection
from pathlib import Path
from time import monotonic
from typing import Any
from uuid import uuid4

from models.schemas import TargetColor, TriggerSource, WorkflowRequest, utc_now_iso

# 워크스페이스 내 `factory_voice` 패키지 경로 자동 등록 (colcon 미소싱 환경에서도 import 가능)
_FACTORY_VOICE_ROOT = Path(__file__).resolve().parents[2] / "factory_voice"
if _FACTORY_VOICE_ROOT.exists() and str(_FACTORY_VOICE_ROOT) not in sys.path:
    sys.path.insert(0, str(_FACTORY_VOICE_ROOT))

from factory_voice.intent import (  # noqa: E402
    DEFAULT_MODEL,
    clarification,
    local_intent,
    mock as mock_llm_parser,
    normalize_spoken,
    ollama_parser,
    validate,
)

_QWEN_TAG_RE = re.compile(r"^qwen(?:2\.5|3|3\.5):[0-9]+(?:\.[0-9]+)?b$")
_ABORT_RE = re.compile(r"(?:멈춰|멈춰줘|정지|비상정지|중단|작업중지|스톱|stop|abort)[.!]*", re.IGNORECASE)
_LIFT_VERB_RE = re.compile(r"(?:들어(?:\s*올려)?|집어(?:올려)?|들기|올려)\s*(?:줘요?|주세요|주라)?[.!]*$")
_VALID_LLM_MODES = ("auto", "mock", "ollama")


class VoiceCommandService:
    """`factory_voice` 의도 파싱 + STT + ROS 2 `SubmitSortJob` 연동 서비스."""

    def __init__(
        self,
        *,
        llm_mode: str = "auto",
        model: str = DEFAULT_MODEL,
        max_history: int = 30,
    ) -> None:
        mode = llm_mode.strip().lower()
        if mode not in _VALID_LLM_MODES:
            raise ValueError(f"지원하지 않는 voice llm_mode입니다: {llm_mode} (허용: {_VALID_LLM_MODES})")
        self.llm_mode: str = mode
        self.model: str = model.strip() or DEFAULT_MODEL
        self._seen_ids: set[str] = set()
        self._history: deque[dict[str, Any]] = deque(maxlen=max_history)
        self._lock = threading.Lock()
        self._whisper_model: Any = None
        self._ros2_attached: bool = False
        self._ros2_services: list[str] = []
        self._ros2_receipt_pub: Any = None
        self._ros2_calls: dict[str, int] = {}

    def check_ollama(self) -> tuple[bool, list[str]]:
        """로컬 Ollama(`127.0.0.1:11434`) 연결 여부와 설치된 모델 목록을 빠르게 조회합니다."""
        conn: HTTPConnection | None = None
        try:
            conn = HTTPConnection("127.0.0.1", 11434, timeout=0.8)
            conn.request("GET", "/api/tags")
            resp = conn.getresponse()
            if resp.status != 200:
                return False, []
            data = json.load(resp)
            models = [
                str(item.get("name", ""))
                for item in data.get("models", [])
                if isinstance(item, dict) and item.get("name")
            ]
            return True, models
        except Exception:
            return False, []
        finally:
            if conn is not None:
                try:
                    conn.close()
                except Exception:
                    pass

    def is_whisper_available(self) -> bool:
        return importlib.util.find_spec("faster_whisper") is not None

    def _resolve_parser(self) -> tuple[str, str | None, Callable[[str], str]]:
        if self.llm_mode == "mock":
            return "mock", None, mock_llm_parser
        if self.llm_mode == "ollama":
            return "ollama", self.model, ollama_parser(self.model)

        # auto 모드: Ollama에 Qwen 호환 태그가 있으면 사용, 없으면 규칙 기반 파서 폴백
        reachable, installed = self.check_ollama()
        if reachable:
            if self.model in installed and _QWEN_TAG_RE.fullmatch(self.model):
                return "ollama", self.model, ollama_parser(self.model)
            for tag in installed:
                if _QWEN_TAG_RE.fullmatch(tag):
                    return "ollama", tag, ollama_parser(tag)
        return "mock", None, mock_llm_parser

    def get_status(self) -> dict[str, Any]:
        reachable, installed = self.check_ollama()
        active_mode, active_model, _ = self._resolve_parser()
        with self._lock:
            recent = list(self._history)
        return {
            "llm_mode": self.llm_mode,
            "configured_model": self.model,
            "active_parser": active_mode,
            "active_model": active_model,
            "ollama_reachable": reachable,
            "ollama_models": installed,
            "whisper_available": self.is_whisper_available(),
            "ros2_service_attached": self._ros2_attached,
            "ros2_services": list(self._ros2_services),
            "history": recent,
        }

    def update_config(self, *, llm_mode: str | None = None, model: str | None = None) -> dict[str, Any]:
        if llm_mode is not None:
            mode = llm_mode.strip().lower()
            if mode not in _VALID_LLM_MODES:
                raise ValueError(f"llm_mode는 {_VALID_LLM_MODES} 중 하나여야 합니다.")
            self.llm_mode = mode
        if model is not None:
            tag = model.strip()
            if not tag:
                raise ValueError("model 이름은 비어 있을 수 없습니다.")
            self.model = tag
        return self.get_status()

    def parse_text(self, raw_text: str) -> dict[str, Any]:
        """`factory_voice.intent` 규칙으로 한국어 음성/텍스트 명령을 파싱 및 검증합니다."""
        text = raw_text.strip()
        if not text:
            return {
                "status": "IGNORED",
                "intent": None,
                "color": None,
                "quantity": None,
                "normalized_text": "",
                "parser_mode": "none",
                "model": None,
                "reason": "빈 입력입니다. 명령어를 말씀하거나 입력해 주세요.",
            }

        compact = "".join(text.split())
        if _ABORT_RE.fullmatch(compact):
            return {
                "status": "ABORT",
                "intent": "abort",
                "color": None,
                "quantity": None,
                "normalized_text": text,
                "parser_mode": "rule",
                "model": None,
                "reason": "비상 정지 명령으로 인식했습니다.",
            }

        # factory_voice/web_server.py 와 동일하게 끝 동사('들어올려/집어올려')를 분류 지시로 정규화
        translated = _LIFT_VERB_RE.sub("분류해 줘", text)
        corrected = normalize_spoken(translated)

        if local_intent(corrected)[0] == "clarify":
            return {
                "status": "CLARIFY",
                "intent": "clarify",
                "color": None,
                "quantity": None,
                "normalized_text": corrected,
                "parser_mode": "rule",
                "model": None,
                "reason": clarification(corrected),
            }

        parser_mode, used_model, parser_fn = self._resolve_parser()
        try:
            raw_json = parser_fn(corrected)
            intent, color, qty = validate(corrected, raw_json)
        except Exception as exc:
            return {
                "status": "ERROR",
                "intent": None,
                "color": None,
                "quantity": None,
                "normalized_text": corrected,
                "parser_mode": parser_mode,
                "model": used_model,
                "reason": f"의도 파싱 오류 ({type(exc).__name__}): {exc}",
            }

        if intent == "clarify":
            return {
                "status": "CLARIFY",
                "intent": intent,
                "color": None,
                "quantity": None,
                "normalized_text": corrected,
                "parser_mode": parser_mode,
                "model": used_model,
                "reason": clarification(corrected),
            }
        if intent == "reject":
            return {
                "status": "REJECTED",
                "intent": intent,
                "color": None,
                "quantity": None,
                "normalized_text": corrected,
                "parser_mode": parser_mode,
                "model": used_model,
                "reason": "빨강 또는 파랑 블록 한 개의 분류 지시만 지원합니다.",
            }
        return {
            "status": "ACCEPTED",
            "intent": intent,
            "color": color,
            "quantity": qty,
            "normalized_text": corrected,
            "parser_mode": parser_mode,
            "model": used_model,
            "reason": f"{'빨강' if color == 'RED' else '파랑'} 블록 {qty}개 분류 접수",
        }

    def transcribe_audio_bytes(self, data: bytes) -> str:
        """업로드된 오디오 바이트를 `faster-whisper`로 한국어 텍스트로 전사합니다 (ROS 2 미소싱 환경에서도 동작)."""
        if not self.is_whisper_available():
            raise RuntimeError(
                "서버에 `faster-whisper`가 설치되어 있지 않습니다. "
                "브라우저 음성 인식(Web Speech API) 또는 텍스트 입력을 사용하거나 "
                "`pip install -r factory_voice/requirements.txt`를 설치하세요."
            )
        from faster_whisper import WhisperModel
        from faster_whisper.audio import decode_audio

        if self._whisper_model is None:
            self._whisper_model = WhisperModel("small", device="cpu", compute_type="int8")

        samples = decode_audio(io.BytesIO(data), sampling_rate=16000)
        if not 3200 <= len(samples) <= 16000 * 12 or float(abs(samples).max()) < 0.005:
            return ""
        # factory_voice.audio.recognize() 와 동일한 한국어 도메인 hotwords 적용 (ROS2/rclpy 비의존)
        segments, _ = self._whisper_model.transcribe(
            samples,
            language="ko",
            condition_on_previous_text=False,
            hotwords="빨강, 파랑, 빨간색, 파란색, 블록, 분류, 옮겨 줘, 분류하지 마, 취소",
            temperature=0.0,
        )
        return "".join(s.text for s in segments).strip()

    def _record_history(self, entry: dict[str, Any]) -> None:
        with self._lock:
            self._history.appendleft(entry)

    async def execute_command(
        self,
        coordinator: Any,
        *,
        text: str,
        request_id: str | None = None,
        dry_run: bool = False,
    ) -> dict[str, Any]:
        """음성/텍스트 명령을 파싱하고 검증 후 `FactoryCoordinator`에 전달합니다."""
        from core.state_machine import WorkflowConflictError

        start = monotonic()
        uid = (request_id or str(uuid4())).strip().lower()

        with self._lock:
            if uid in self._seen_ids:
                res = {
                    "request_id": uid,
                    "accepted": False,
                    "status": "DUPLICATE",
                    "text": text,
                    "normalized_text": text,
                    "color": None,
                    "quantity": None,
                    "parser_mode": "none",
                    "model": None,
                    "reason": "이미 처리한 요청 ID입니다.",
                    "elapsed_ms": round((monotonic() - start) * 1000),
                    "timestamp": utc_now_iso(),
                }
                self._history.appendleft(res)
                return res
            self._seen_ids.add(uid)

        parsed = await asyncio.to_thread(self.parse_text, text)
        status = parsed["status"]
        accepted = False
        reason = parsed["reason"]

        if status == "ABORT":
            if not dry_run:
                await coordinator.abort(reason=f"음성 중단 명령 수신 ({text})")
            accepted = True
            status = "ABORTED"
            reason = "비상 정지 요청을 실행했습니다."
            await coordinator._emit_log("WARN", "VOICE", f"음성 중단 명령: '{text}'")
        elif status == "ACCEPTED":
            if not dry_run:
                wf_req = WorkflowRequest(
                    job_id=uid,
                    target_color=TargetColor(parsed["color"]),
                    quantity=int(parsed["quantity"]),
                    source=TriggerSource.LLM,
                    raw_text=text,
                    metadata={
                        "normalized_text": parsed["normalized_text"],
                        "parser_mode": parsed["parser_mode"],
                        "model": parsed["model"],
                    },
                )
                try:
                    await coordinator.start_workflow(wf_req)
                    accepted = True
                    await coordinator._emit_log(
                        "SUCCESS",
                        "VOICE",
                        (
                            f"음성 명령 접수 [{parsed['parser_mode']}] "
                            f"'{text}' -> {parsed['color']} {parsed['quantity']}개"
                        ),
                    )
                except WorkflowConflictError as exc:
                    accepted = False
                    status = "BUSY"
                    reason = str(exc)
                    await coordinator._emit_log("WARN", "VOICE", f"음성 명령 보류(BUSY): {reason}")
            else:
                accepted = True
        else:
            lvl = "WARN" if status in {"CLARIFY", "REJECTED"} else "INFO"
            await coordinator._emit_log(lvl, "VOICE", f"음성 명령 {status}: '{text}' — {reason}")

        result = {
            "request_id": uid,
            "accepted": accepted,
            "status": status,
            "text": text,
            "normalized_text": parsed["normalized_text"],
            "color": parsed["color"],
            "quantity": parsed["quantity"],
            "parser_mode": parsed["parser_mode"],
            "model": parsed["model"],
            "reason": reason,
            "elapsed_ms": round((monotonic() - start) * 1000),
            "timestamp": utc_now_iso(),
        }
        self._record_history(result)
        return result

    def attach_ros2_service(
        self,
        bridge: Any,
        coordinator: Any,
        loop: asyncio.AbstractEventLoop,
        *,
        service_name: str = "/mock/factory/submit_sort_job",
    ) -> bool:
        """
        조원의 `factory_voice` ROS 2 노드(`voice_trigger`)가 호출하는
        `factory_interfaces/srv/SubmitSortJob` 서비스를 `ROS2BridgeManager`에 등록합니다.
        """
        from core.state_machine import WorkflowConflictError

        try:
            from factory_interfaces.srv import SubmitSortJob
            from std_msgs.msg import String
        except ImportError:
            return False

        self._ros2_receipt_pub = bridge.node.create_publisher(String, "/mock/factory/receipts", 20)
        targets = [service_name]
        if "/factory/submit_sort_job" not in targets:
            targets.append("/factory/submit_sort_job")

        def _handle_submit(req: Any, res: Any) -> Any:
            req_id = str(req.request_id).strip()
            color = str(req.color).strip().upper()
            qty = int(req.quantity)

            with self._lock:
                calls = self._ros2_calls.get(req_id, 0) + 1
                self._ros2_calls[req_id] = calls

            receipt_payload = {
                "request_id": req_id,
                "color": color,
                "quantity": qty,
                "calls": calls,
            }
            if self._ros2_receipt_pub is not None:
                self._ros2_receipt_pub.publish(
                    String(data=json.dumps(receipt_payload, ensure_ascii=False))
                )

            if calls > 1:
                res.accepted = False
                res.message = "중복 ID 거절"
                return res
            if color not in {"RED", "BLUE"} or not (1 <= qty <= 10):
                res.accepted = False
                res.message = f"유효하지 않은 요청 인자 (color={color}, quantity={qty})"
                return res

            wf_req = WorkflowRequest(
                job_id=req_id or str(uuid4()),
                target_color=TargetColor(color),
                quantity=qty,
                source=TriggerSource.LLM,
                raw_text=f"[ROS2 factory_voice] {color} x{qty}",
                metadata={"ros2_service": True, "request_id": req_id},
            )
            try:
                fut = asyncio.run_coroutine_threadsafe(coordinator.start_workflow(wf_req), loop)
                fut.result(timeout=4.0)
                res.accepted = True
                res.message = f"오케스트레이터 접수 완료 ({color} {qty}개)"
                status_label = "ACCEPTED"
            except WorkflowConflictError as exc:
                res.accepted = False
                res.message = f"BUSY: {exc}"
                status_label = "BUSY"
            except Exception as exc:
                res.accepted = False
                res.message = f"접수 오류: {exc}"
                status_label = "ERROR"

            self._record_history(
                {
                    "request_id": req_id,
                    "accepted": bool(res.accepted),
                    "status": status_label,
                    "text": wf_req.raw_text,
                    "normalized_text": f"{color} {qty}개",
                    "color": color,
                    "quantity": qty,
                    "parser_mode": "ros2_service",
                    "model": None,
                    "reason": res.message,
                    "elapsed_ms": 0,
                    "timestamp": utc_now_iso(),
                }
            )
            return res

        for srv_path in targets:
            bridge.node.create_service(
                SubmitSortJob,
                srv_path,
                _handle_submit,
                callback_group=bridge.callback_group,
            )
            self._ros2_services.append(srv_path)

        self._ros2_attached = True
        return True
