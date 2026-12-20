"""
중앙 관제 서버 REST API & WebSocket 라우터.

포함된 엔드포인트:
- [외부 Whisper+LLM JSON 입력]  POST /api/v1/workflow/llm-trigger   ([TODO: TEAM_INTEGRATION])
- [웹 UI 수동 버튼 입력]        POST /api/v1/workflow/manual-trigger
- [비상 정지 / 초기화]          POST /api/v1/workflow/abort, /reset
- [상태 / 로그 / 이력 조회]     GET  /api/v1/status, /logs, /history
- [설정 토글 (TurtleBot ON/OFF)] PATCH /api/v1/config
- [Mock 시뮬레이션 설정]        GET/PATCH /api/v1/mock/config
- [실시간 스트림]               WS   /ws/status
"""

from __future__ import annotations

from fastapi import APIRouter, HTTPException, Request, WebSocket, WebSocketDisconnect

from core.state_machine import FactoryCoordinator, WorkflowConflictError
from models.schemas import (
    ConfigUpdateRequest,
    CoordinatorStatus,
    LLMWorkflowPayload,
    ManualTriggerRequest,
    MockSimulationConfig,
    TargetColor,
    TriggerSource,
    WorkflowRequest,
    generate_job_id,
)

router = APIRouter()


# =============================================================================
# [TODO: TEAM_INTEGRATION] Whisper + LLM 파싱 JSON -> 내부 요청 변환 함수
# =============================================================================
# 손영훈님(음성·LLM 담당)이 넘겨주는 JSON 필드나 색상 문자열 규칙이 확정되면
# 이 함수와 `models/schemas.py`의 `LLMWorkflowPayload`만 맞춰 수정하면 됩니다.
COLOR_SYNONYM_MAP: dict[str, TargetColor] = {
    "RED": TargetColor.RED,
    "R": TargetColor.RED,
    "빨강": TargetColor.RED,
    "빨간": TargetColor.RED,
    "빨간색": TargetColor.RED,
    "빨간블록": TargetColor.RED,
    "상품A": TargetColor.RED,
    "A": TargetColor.RED,
    "BLUE": TargetColor.BLUE,
    "B": TargetColor.BLUE,
    "파랑": TargetColor.BLUE,
    "파란": TargetColor.BLUE,
    "파란색": TargetColor.BLUE,
    "파란블록": TargetColor.BLUE,
    "상품B": TargetColor.BLUE,
    "ALL": TargetColor.ALL,
    "전체": TargetColor.ALL,
    "모두": TargetColor.ALL,
}


def parse_llm_payload(payload: LLMWorkflowPayload) -> WorkflowRequest:
    """
    [TODO: TEAM_INTEGRATION] LLM Tool Calling JSON을 서버 내부 `WorkflowRequest`로 정규화합니다.
    """
    normalized_key = payload.target_color.strip().replace(" ", "").upper()
    color = COLOR_SYNONYM_MAP.get(normalized_key)
    if color is None:
        raise HTTPException(
            status_code=422,
            detail=(
                f"지원하지 않는 target_color 값입니다: '{payload.target_color}'. "
                "허용 예: RED, BLUE, ALL, 빨강, 파랑, 상품A, 상품B"
            ),
        )

    return WorkflowRequest(
        job_id=payload.job_id or generate_job_id(),
        target_color=color,
        quantity=payload.quantity,
        source=TriggerSource.LLM,
        raw_text=payload.raw_text,
        metadata={"action": payload.action, **payload.metadata},
    )


def _get_coordinator(request: Request) -> FactoryCoordinator:
    return request.app.state.coordinator


# =============================================================================
# 1. 외부 Whisper + LLM JSON 수신 엔드포인트 ([TODO: TEAM_INTEGRATION])
# =============================================================================
@router.post(
    "/api/v1/workflow/llm-trigger",
    response_model=CoordinatorStatus,
    summary="[LLM 연동] Whisper+LLM 파싱 JSON으로 공정 시작/중단",
)
async def trigger_from_llm(payload: LLMWorkflowPayload, request: Request) -> CoordinatorStatus:
    """
    [TODO: TEAM_INTEGRATION]
    Whisper STT + LLM Tool 실행부가 파싱한 JSON을 POST로 전달받는 진입점입니다.
    - `action == "abort"` 또는 `"stop"`이면 즉시 비상 정지를 실행합니다.
    - 그 외(`start_workflow` 등)는 `parse_llm_payload()`로 변환 후 공정을 시작합니다.
    """
    coordinator = _get_coordinator(request)
    action_lower = payload.action.strip().lower()

    if action_lower in {"abort", "stop", "emergency_stop"}:
        return await coordinator.abort(reason=f"LLM 중단 명령 수신 ({payload.raw_text or payload.action})")

    if action_lower not in {"start_workflow", "run_workflow", "start"}:
        raise HTTPException(
            status_code=400,
            detail=f"지원하지 않는 LLM action입니다: '{payload.action}' (허용: start_workflow, abort)",
        )

    workflow_req = parse_llm_payload(payload)
    try:
        return await coordinator.start_workflow(workflow_req)
    except WorkflowConflictError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


# =============================================================================
# 2. 웹 UI 수동 버튼 실행 엔드포인트 (음성 입력 실패 Fallback)
# =============================================================================
@router.post(
    "/api/v1/workflow/manual-trigger",
    response_model=CoordinatorStatus,
    summary="[웹 Fallback] 버튼 클릭으로 공정 수동 시작",
)
async def trigger_manual(body: ManualTriggerRequest, request: Request) -> CoordinatorStatus:
    coordinator = _get_coordinator(request)
    workflow_req = WorkflowRequest(
        job_id=generate_job_id(),
        target_color=body.target_color,
        quantity=body.quantity,
        source=TriggerSource.WEB_UI,
        raw_text=body.note or f"웹 수동 버튼 ({body.target_color.value})",
    )
    try:
        return await coordinator.start_workflow(workflow_req)
    except WorkflowConflictError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.post(
    "/api/v1/workflow/abort",
    response_model=CoordinatorStatus,
    summary="비상 정지 (진행 중 작업 즉시 취소 및 장비 정지)",
)
async def abort_workflow(request: Request) -> CoordinatorStatus:
    return await _get_coordinator(request).abort(reason="웹 대시보드 비상 정지 버튼 클릭")


@router.post(
    "/api/v1/workflow/reset",
    response_model=CoordinatorStatus,
    summary="상태 초기화 (ERROR/ABORTED/COMPLETED -> IDLE)",
)
async def reset_workflow(request: Request) -> CoordinatorStatus:
    try:
        return await _get_coordinator(request).reset()
    except WorkflowConflictError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


# =============================================================================
# 3. 상태, 로그, 이력, 설정 조회 및 변경
# =============================================================================
@router.get("/api/v1/status", response_model=CoordinatorStatus, summary="현재 공정 상태 조회")
async def get_status(request: Request) -> CoordinatorStatus:
    return _get_coordinator(request).get_status()


@router.get("/api/v1/logs", summary="실시간 로그 목록 조회")
async def get_logs(request: Request, limit: int = 80) -> list[dict]:
    return [item.model_dump() for item in _get_coordinator(request).get_logs(limit=limit)]


@router.get("/api/v1/history", summary="최근 작업 이력 조회")
async def get_history(request: Request, limit: int = 20) -> list[dict]:
    return [item.model_dump() for item in _get_coordinator(request).get_history(limit=limit)]


@router.patch("/api/v1/config", response_model=CoordinatorStatus, summary="공정 설정 변경 (TurtleBot ON/OFF)")
async def update_config(body: ConfigUpdateRequest, request: Request) -> CoordinatorStatus:
    coordinator = _get_coordinator(request)
    if body.enable_turtlebot_step is not None:
        await coordinator.set_turtlebot_enabled(body.enable_turtlebot_step)
    return coordinator.get_status()


# =============================================================================
# 4. Mock 시뮬레이션 제어 API (실제 기기 없을 때 테스트용)
# =============================================================================
@router.get("/api/v1/mock/config", response_model=MockSimulationConfig, summary="Mock 시뮬레이션 설정 조회")
async def get_mock_config(request: Request) -> MockSimulationConfig:
    return request.app.state.mock_runtime.config


@router.patch("/api/v1/mock/config", response_model=MockSimulationConfig, summary="Mock 시뮬레이션 설정 변경")
async def update_mock_config(body: MockSimulationConfig, request: Request) -> MockSimulationConfig:
    request.app.state.mock_runtime.config = body
    coordinator = _get_coordinator(request)
    await coordinator._emit_log(
        "INFO",
        "MOCK",
        (
            f"Mock 설정 갱신 — 지연: {body.step_delay_sec}s, "
            f"카메라 좌표: ({body.override_camera_x}, {body.override_camera_y}, {body.override_camera_z})m, "
            f"강제 실패 단계: {body.fail_stage or '없음'}"
        ),
    )
    return body


# =============================================================================
# 5. 실시간 WebSocket 스트림
# =============================================================================
@router.websocket("/ws/status")
async def websocket_status(websocket: WebSocket) -> None:
    ws_manager = websocket.app.state.ws_manager
    coordinator: FactoryCoordinator = websocket.app.state.coordinator

    await ws_manager.connect(websocket)
    try:
        # 접속 즉시 현재 상태, 로그, 이력 스냅샷 전송
        await websocket.send_json(
            {
                "type": "snapshot",
                "status": coordinator.get_status().model_dump(),
                "logs": [item.model_dump() for item in coordinator.get_logs()],
                "history": [rec.model_dump() for rec in coordinator.get_history()],
            }
        )
        while True:
            # 클라이언트 keep-alive / ping 메시지 수신 대기
            await websocket.receive_text()
    except WebSocketDisconnect:
        ws_manager.disconnect(websocket)
    except Exception:
        ws_manager.disconnect(websocket)
