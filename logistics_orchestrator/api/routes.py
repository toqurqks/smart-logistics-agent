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

import asyncio

from fastapi import APIRouter, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import Response, StreamingResponse

from core.calibration import (
    WorkspaceRangeError,
    calibration_manager,
    plan_dobot_pick_place_waypoints,
)
from core.state_machine import FactoryCoordinator, WorkflowConflictError
from models.schemas import (
    CalibrationSolveRequest,
    CalibrationStatusResponse,
    CalibrationTuningUpdate,
    ConfigUpdateRequest,
    CoordinatorStatus,
    DobotExecutePickRequest,
    DobotExecutePickResponse,
    DobotPickPlanRequest,
    DobotPickPlanResponse,
    DobotPoseResponse,
    DobotSuctionRequest,
    DobotWaypoint,
    LLMWorkflowPayload,
    ManualTriggerRequest,
    MockSimulationConfig,
    Pose3D,
    RailServoRequest,
    RailStatusResponse,
    RailTransferRequest,
    StepActionResult,
    TargetColor,
    TriggerSource,
    TwinConfigUpdate,
    TwinDemoRequest,
    TwinStatusResponse,
    TurtleBotCheckRequest,
    TurtleBotNavigateRequest,
    TurtleBotStatusResponse,
    VisionInspectionResponse,
    VisionRuntimeConfig,
    VisionRuntimeConfigUpdate,
    VoiceCommandRequest,
    VoiceCommandResponse,
    VoiceConfigUpdate,
    VoiceStatusResponse,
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
# 4-B. 실시간 비전 탐지 물체 조회 / 카메라 스냅샷 & MJPEG 스트림
# =============================================================================
@router.get(
    "/api/v1/vision/detections",
    response_model=VisionInspectionResponse,
    summary="현재 카메라 시야 내 탐지된 물체 목록 및 3D 좌표 조회",
)
async def get_vision_detections(
    request: Request,
    target_color: TargetColor = Query(TargetColor.ALL, description="필터할 색상 (ALL, RED, BLUE)"),
    refresh: bool = Query(True, description="True이면 최신 프레임을 캡처해 즉시 탐지"),
) -> VisionInspectionResponse:
    vision = request.app.state.adapters.vision
    return await vision.inspect_scene(target_color=target_color, refresh=refresh)


@router.get(
    "/api/v1/vision/snapshot.jpg",
    summary="탐지 바운딩 박스/3D 좌표가 표시된 최신 카메라 스냅샷(JPEG)",
)
async def get_vision_snapshot(
    request: Request,
    target_color: TargetColor = Query(TargetColor.ALL),
    refresh: bool = Query(True),
    show_depth: bool | None = Query(None),
) -> Response:
    vision = request.app.state.adapters.vision
    jpeg = await vision.get_snapshot_jpeg(
        target_color=target_color,
        refresh=refresh,
        show_depth=show_depth,
    )
    if jpeg is None:
        raise HTTPException(status_code=503, detail="카메라 스냅샷을 생성할 수 없습니다.")
    return Response(
        content=jpeg,
        media_type="image/jpeg",
        headers={"Cache-Control": "no-store, no-cache, must-revalidate"},
    )


@router.get(
    "/api/v1/vision/stream",
    summary="탐지 오버레이 실시간 MJPEG 비디오 스트림",
)
async def stream_vision_mjpeg(
    request: Request,
    target_color: TargetColor = Query(TargetColor.ALL),
    show_depth: bool | None = Query(None),
    fps: float = Query(6.0, ge=1.0, le=20.0),
) -> StreamingResponse:
    vision = request.app.state.adapters.vision
    interval = 1.0 / fps

    async def _frame_generator():
        while True:
            if await request.is_disconnected():
                break
            jpeg = await vision.get_snapshot_jpeg(
                target_color=target_color,
                refresh=True,
                show_depth=show_depth,
            )
            if jpeg is not None:
                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                    + jpeg
                    + b"\r\n"
                )
            await asyncio.sleep(interval)

    return StreamingResponse(
        _frame_generator(),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-store"},
    )


@router.get(
    "/api/v1/vision/config",
    response_model=VisionRuntimeConfig,
    summary="비전 검출 설정 조회 (검출 모드, ROI, Depth 표시)",
)
async def get_vision_config(request: Request) -> VisionRuntimeConfig:
    return request.app.state.adapters.vision.get_vision_config()


@router.patch(
    "/api/v1/vision/config",
    response_model=VisionRuntimeConfig,
    summary="비전 검출 설정 실시간 변경 (검출 모드, ROI, Depth 표시)",
)
async def update_vision_config(
    body: VisionRuntimeConfigUpdate,
    request: Request,
) -> VisionRuntimeConfig:
    vision = request.app.state.adapters.vision
    try:
        updated = vision.update_vision_config(body)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    coordinator = _get_coordinator(request)
    await coordinator._emit_log(
        "INFO",
        "VISION",
        f"비전 설정 변경 — 모드: {updated.detector_mode}, ROI: {updated.roi_xyxy or '전체'}, Depth표시: {updated.show_depth}",
    )
    return updated


# =============================================================================
# 4-C. Hand-Eye 캘리브레이션 & Dobot MoveL 픽킹 좌표 계획 API
# =============================================================================
@router.get(
    "/api/v1/calibration",
    response_model=CalibrationStatusResponse,
    summary="현재 Hand-Eye 4x4 변환 행렬, 미세 오프셋 및 안전 영역 조회",
)
async def get_calibration_status() -> CalibrationStatusResponse:
    return CalibrationStatusResponse(**calibration_manager.get_status_dict())


@router.post(
    "/api/v1/calibration/solve",
    response_model=CalibrationStatusResponse,
    summary="기준점(카메라 m <-> Dobot mm)으로 4x4 변환 행렬 계산 및 즉시 적용",
)
async def solve_calibration(body: CalibrationSolveRequest, request: Request) -> CalibrationStatusResponse:
    try:
        status = calibration_manager.solve_and_apply(
            [p.model_dump() for p in body.points],
            persist=body.persist,
        )
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc

    coordinator = _get_coordinator(request)
    await coordinator._emit_log(
        "SUCCESS",
        "CALIBRATION",
        (
            f"Hand-Eye 캘리브레이션 완료 ({len(body.points)}점) — "
            f"RMSE: {status['rmse_mm']}mm, 최대 오차: {status['max_error_mm']}mm, "
            f"det(R): {status['det_rotation']}"
        ),
    )
    return CalibrationStatusResponse(**status)


@router.patch(
    "/api/v1/calibration/tuning",
    response_model=CalibrationStatusResponse,
    summary="미세 오프셋(dx,dy,dz mm), 접근 높이, 허공 테스트 오프셋, 작업 영역 실시간 튜닝",
)
async def update_calibration_tuning(
    body: CalibrationTuningUpdate,
    request: Request,
) -> CalibrationStatusResponse:
    try:
        status = calibration_manager.update_tuning(
            fine_offset_mm=body.fine_offset_mm,
            approach_height_mm=body.approach_height_mm,
            hover_test_offset_mm=body.hover_test_offset_mm,
            conveyor_place_pose_mm=body.conveyor_place_pose_mm,
            movec_fallback_policy=body.movec_fallback_policy,
            use_fixed_pick_z=body.use_fixed_pick_z,
            fixed_pick_z_mm=body.fixed_pick_z_mm,
            workspace_limits_mm=body.workspace_limits_mm,
            persist=body.persist,
        )
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc

    coordinator = _get_coordinator(request)
    await coordinator._emit_log(
        "INFO",
        "CALIBRATION",
        (
            f"Dobot 좌표 보정 갱신 — FINE_OFFSET: {status['fine_offset_mm']}mm, "
            f"접근높이: +{status['approach_height_mm']}mm, "
            f"허공테스트: +{status['hover_test_offset_mm']}mm, "
            f"컨베이어: {status['conveyor_place_pose_mm']}mm, "
            f"MoveC폴백: {status['movec_fallback_policy']}, "
            f"고정Z: {'ON (' + str(status['fixed_pick_z_mm']) + 'mm)' if status['use_fixed_pick_z'] else 'OFF'}"
        ),
    )
    return CalibrationStatusResponse(**status)


@router.post(
    "/api/v1/calibration/reset",
    response_model=CalibrationStatusResponse,
    summary="캘리브레이션 행렬/보정값을 초기 기본값으로 리셋",
)
async def reset_calibration(request: Request) -> CalibrationStatusResponse:
    status = calibration_manager.reset_to_default(persist=True)
    coordinator = _get_coordinator(request)
    await coordinator._emit_log("WARN", "CALIBRATION", "캘리브레이션 행렬을 초기 더미 기본값으로 초기화했습니다.")
    return CalibrationStatusResponse(**status)


@router.post(
    "/api/v1/dobot/plan-pick",
    response_model=DobotPickPlanResponse,
    summary="지시된 블록 탐지 -> 카메라-Dobot 3D 좌표 변환 -> MoveL 픽킹 경로 생성",
)
async def plan_dobot_pick(body: DobotPickPlanRequest, request: Request) -> DobotPickPlanResponse:
    coordinator = _get_coordinator(request)
    vision = request.app.state.adapters.vision

    cam_pose = body.camera_pose
    color_label = body.target_color.value
    detect_msg = "직접 입력된 카메라 좌표 사용"

    if cam_pose is None:
        if body.use_stable_detection:
            det_res = await vision.detect_object(body.target_color)
            if not det_res.detected or det_res.pose is None:
                return DobotPickPlanResponse(
                    detected=False,
                    color_label="UNKNOWN",
                    is_calibrated=calibration_manager.is_calibrated,
                    in_workspace=False,
                    safe_to_execute=False,
                    warnings=[det_res.message or f"목표 물체({body.target_color.value})를 찾지 못했습니다."],
                    waypoints=[],
                    message=det_res.message or "목표 물체 미감지",
                )
            cam_pose = det_res.pose
            color_label = det_res.color_label
            detect_msg = det_res.message
        else:
            scene = await vision.inspect_scene(target_color=body.target_color, refresh=True)
            if not scene.objects:
                return DobotPickPlanResponse(
                    detected=False,
                    color_label="UNKNOWN",
                    is_calibrated=calibration_manager.is_calibrated,
                    in_workspace=False,
                    safe_to_execute=False,
                    warnings=[scene.message or f"목표 물체({body.target_color.value})를 찾지 못했습니다."],
                    waypoints=[],
                    message=scene.message or "목표 물체 미감지",
                )
            cam_pose = scene.objects[0].camera_pose
            color_label = scene.objects[0].color_label
            detect_msg = scene.message

    if body.target_color != TargetColor.ALL and (color_label or "").upper() != body.target_color.value:
        mismatch_msg = (
            f"요청 색상({body.target_color.value})과 감지 결과({color_label})가 불일치해 이동을 차단했습니다."
        )
        return DobotPickPlanResponse(
            detected=False,
            color_label=color_label or "UNKNOWN",
            is_calibrated=calibration_manager.is_calibrated,
            in_workspace=False,
            safe_to_execute=False,
            warnings=[mismatch_msg],
            waypoints=[],
            message=mismatch_msg,
        )

    place_pose = calibration_manager.get_conveyor_place_pose_m()
    current_pose_mm = None
    try:
        cur = await request.app.state.adapters.dobot.get_current_pose()
        if cur.get("connected"):
            current_pose_mm = cur
    except Exception:
        current_pose_mm = None
    try:
        plan = plan_dobot_pick_place_waypoints(
            cam_pose,
            place_pose_m=place_pose,
            current_pose_mm=current_pose_mm,
            approach_height_mm=body.approach_height_mm,
            hover_test_offset_mm=body.hover_test_offset_mm,
            include_place_sequence=body.include_place_sequence,
        )
    except WorkspaceRangeError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc

    mm = plan["dobot_pick_pose_mm"]
    twin = getattr(request.app.state, "robodk_twin", None)
    if twin is not None and hasattr(twin, "update_live_block_pose"):
        try:
            twin.update_live_block_pose(color_label, mm["x_mm"], mm["y_mm"], mm["z_mm"])
        except Exception:
            pass
    await coordinator._emit_log(
        "INFO",
        "DOBOT_PLAN",
        (
            f"[{color_label}] MoveL 픽킹 경로 계산 완료 — "
            f"카메라({cam_pose.x:+.4f}, {cam_pose.y:+.4f}, {cam_pose.z:.4f})m -> "
            f"Dobot({mm['x_mm']}, {mm['y_mm']}, {mm['z_mm']})mm "
            f"[안전영역: {'OK' if plan['in_workspace'] else '초과'}]"
        ),
    )

    return DobotPickPlanResponse(
        detected=True,
        color_label=color_label,
        is_calibrated=plan["is_calibrated"],
        in_workspace=plan["in_workspace"],
        safe_to_execute=plan["safe_to_execute"],
        camera_pose=plan["camera_pose"],
        dobot_pick_pose_m=plan["dobot_pick_pose_m"],
        dobot_pick_pose_mm=plan["dobot_pick_pose_mm"],
        approach_height_mm=plan["approach_height_mm"],
        hover_test_offset_mm=plan["hover_test_offset_mm"],
        warnings=plan["warnings"],
        waypoints=[DobotWaypoint(**w) for w in plan["waypoints"]],
        message=detect_msg,
    )


@router.get(
    "/api/v1/dobot/pose",
    response_model=DobotPoseResponse,
    summary="Dobot Magician 현재 실시간 좌표(GetPose: X, Y, Z, R mm/deg) 읽기",
)
async def get_dobot_pose(request: Request) -> DobotPoseResponse:
    dobot = request.app.state.adapters.dobot
    try:
        data = await dobot.get_current_pose()
        return DobotPoseResponse(**data, message="Dobot 현재 좌표 조회 성공")
    except Exception as exc:
        return DobotPoseResponse(
            connected=False,
            mode=dobot.mode,
            message=f"Dobot 좌표 조회 실패: {exc}",
        )


@router.post(
    "/api/v1/dobot/home",
    summary="Dobot Magician 홈(원점 복귀) 실행",
)
async def home_dobot(request: Request) -> dict:
    coordinator = _get_coordinator(request)
    dobot = request.app.state.adapters.dobot
    try:
        await coordinator._emit_log("INFO", "DOBOT", "Dobot Magician 홈(원점 복귀) 실행 중...")
        twin = getattr(request.app.state, "robodk_twin", None)
        res = await coordinator._run_with_twin(
            dobot.home(),
            twin.run_dobot_home() if twin is not None else None,
        )
        await coordinator._emit_log("SUCCESS", "DOBOT", "Dobot Magician 홈 복귀 완료")
        return res
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"Dobot 홈 복귀 실패: {exc}") from exc


@router.post(
    "/api/v1/dobot/suction",
    summary="Dobot Magician 흡착컵/그리퍼 수동 ON/OFF",
)
async def control_dobot_suction(body: DobotSuctionRequest, request: Request) -> dict:
    coordinator = _get_coordinator(request)
    dobot = request.app.state.adapters.dobot
    try:
        res = await dobot.set_suction(body.active)
        twin = getattr(request.app.state, "robodk_twin", None)
        if twin is not None and hasattr(twin, "set_live_suction"):
            try:
                twin.set_live_suction(bool(body.active))
            except Exception:
                pass
        await coordinator._emit_log(
            "INFO",
            "DOBOT",
            res.get("message") or f"Dobot 엔드이펙터 수동 제어: {'ON' if body.active else 'OFF'}",
        )
        return res
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"Dobot 흡착 제어 실패: {exc}") from exc


@router.post(
    "/api/v1/dobot/execute-pick",
    response_model=DobotExecutePickResponse,
    summary="지시된 블록 탐지 -> 좌표 변환 -> Dobot Magician 실제 MoveL 이동 실행",
)
async def execute_dobot_pick(body: DobotExecutePickRequest, request: Request) -> DobotExecutePickResponse:
    mode = body.execution_mode.strip().lower()
    if mode not in {"hover_only", "pick_only", "pick_and_place"}:
        raise HTTPException(
            status_code=422,
            detail="execution_mode는 hover_only, pick_only, pick_and_place 중 하나여야 합니다.",
        )

    plan_req = DobotPickPlanRequest(
        target_color=body.target_color,
        hover_test_offset_mm=body.hover_test_offset_mm,
        include_place_sequence=(mode == "pick_and_place"),
        use_stable_detection=body.use_stable_detection,
    )
    plan_res = await plan_dobot_pick(plan_req, request)

    if not plan_res.detected:
        return DobotExecutePickResponse(
            success=False,
            execution_mode=mode,
            plan=plan_res,
            executed_steps=0,
            message=plan_res.message,
        )

    if not plan_res.in_workspace:
        raise HTTPException(
            status_code=400,
            detail="변환된 Dobot 좌표가 안전 작업 영역을 벗어나 실행을 차단했습니다: " + "; ".join(plan_res.warnings),
        )
    if not plan_res.is_calibrated and not body.allow_uncalibrated:
        raise HTTPException(
            status_code=400,
            detail=(
                "아직 Hand-Eye 캘리브레이션이 완료되지 않아 안전상 실기기 이동을 차단했습니다. "
                "먼저 4~6점 캘리브레이션을 완료하세요."
            ),
        )

    all_wps = [w.model_dump() for w in plan_res.waypoints]
    if mode == "hover_only":
        # 위치 검증용: LIFT_TO_SAFE_Z(MoveL) -> APPROACH_PICK(MoveL) -> DESCEND_PICK(MoveL)만 수행 (흡착 OFF)
        exec_wps = [w for w in all_wps if w["name"] in {"LIFT_TO_SAFE_Z", "APPROACH_PICK", "DESCEND_PICK"}]
    elif mode == "pick_only":
        exec_wps = [
            w
            for w in all_wps
            if w["name"] in {"LIFT_TO_SAFE_Z", "APPROACH_PICK", "DESCEND_PICK", "GRASP_ON", "RETRACT_PICK"}
        ]
    else:
        exec_wps = all_wps

    coordinator = _get_coordinator(request)
    dobot = request.app.state.adapters.dobot
    await coordinator._emit_log(
        "INFO",
        "DOBOT",
        f"[{plan_res.color_label}] Dobot MoveL 이동 시작 (모드: {mode}, {len(exec_wps)}단계)...",
    )
    twin = getattr(request.app.state, "robodk_twin", None)

    async def _on_dobot_fb(msg: str) -> None:
        if twin is not None and hasattr(twin, "set_live_suction"):
            if "GRASPING" in msg:
                twin.set_live_suction(True, target_color=plan_res.color_label)
            elif "RELEASING" in msg:
                twin.set_live_suction(False, target_color=plan_res.color_label)
        await coordinator._emit_log("INFO", "DOBOT", msg)

    step_res = await coordinator._run_with_twin(
        dobot.execute_waypoints(
            exec_wps,
            on_feedback=_on_dobot_fb,
        ),
        (
            twin.run_dobot_pick_place(plan_res.color_label, include_place=(mode == "pick_and_place"))
            if twin is not None and mode != "hover_only"
            else None
        ),
    )
    level = "SUCCESS" if step_res.success else "ERROR"
    await coordinator._emit_log(level, "DOBOT", step_res.message)

    return DobotExecutePickResponse(
        success=step_res.success,
        execution_mode=mode,
        plan=plan_res,
        executed_steps=len(exec_wps) if step_res.success else 0,
        message=step_res.message,
    )


# =============================================================================
# 4-D. `factory_voice` 음성 / LLM 명령 연동 API
# =============================================================================
@router.get(
    "/api/v1/voice/status",
    response_model=VoiceStatusResponse,
    summary="음성/LLM 엔진 상태 (Ollama, Qwen, Whisper, ROS 2 서비스) 조회",
)
async def get_voice_status(request: Request) -> VoiceStatusResponse:
    return VoiceStatusResponse(**request.app.state.voice_service.get_status())


@router.patch(
    "/api/v1/voice/config",
    response_model=VoiceStatusResponse,
    summary="음성/LLM 엔진 모드(auto/mock/ollama) 및 모델 태그 변경",
)
async def update_voice_config(body: VoiceConfigUpdate, request: Request) -> VoiceStatusResponse:
    voice_service = request.app.state.voice_service
    try:
        st = voice_service.update_config(llm_mode=body.llm_mode, model=body.model)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    return VoiceStatusResponse(**st)


@router.post(
    "/api/v1/voice/command",
    response_model=VoiceCommandResponse,
    summary="한국어 음성 전사문/텍스트 명령 파싱(`factory_voice`) 및 공정 실행",
)
async def submit_voice_command(body: VoiceCommandRequest, request: Request) -> VoiceCommandResponse:
    coordinator = _get_coordinator(request)
    voice_service = request.app.state.voice_service
    res = await voice_service.execute_command(
        coordinator,
        text=body.text,
        request_id=body.request_id,
        dry_run=body.dry_run,
    )
    return VoiceCommandResponse(**res)


@router.post(
    "/api/v1/voice/audio",
    response_model=VoiceCommandResponse,
    summary="오디오 파일 업로드 -> faster-whisper STT -> `factory_voice` 의도 검증 및 공정 실행",
)
async def submit_voice_audio(request: Request) -> VoiceCommandResponse:
    from uuid import uuid4

    data = await request.body()
    if not data or len(data) > 2_000_000:
        raise HTTPException(status_code=400, detail="유효하지 않은 오디오 크기입니다 (최대 2MB).")

    voice_service = request.app.state.voice_service
    coordinator = _get_coordinator(request)
    if not voice_service.is_whisper_available():
        return VoiceCommandResponse(
            request_id=str(uuid4()),
            accepted=False,
            status="UNAVAILABLE",
            text="",
            reason=(
                "서버에 faster-whisper가 설치되어 있지 않습니다. "
                "브라우저 음성 인식(마이크 버튼) 또는 텍스트 입력을 사용하세요."
            ),
        )

    try:
        text = await asyncio.to_thread(voice_service.transcribe_audio_bytes, data)
    except Exception as exc:
        return VoiceCommandResponse(
            request_id=str(uuid4()),
            accepted=False,
            status="ERROR",
            text="",
            reason=f"음성 전사 오류: {exc}",
        )

    res = await voice_service.execute_command(coordinator, text=text)
    return VoiceCommandResponse(**res)


# =============================================================================
# 4-E. 컨베이어 벨트 (Raspberry Pi 5 TCP :5005) 단독 제어 API
# =============================================================================
@router.get(
    "/api/v1/rail/status",
    response_model=RailStatusResponse,
    summary="컨베이어 벨트 연결·운전·서보 상태 조회",
)
async def get_rail_status(request: Request) -> RailStatusResponse:
    rail = request.app.state.adapters.rail
    data = await rail.get_status()
    return RailStatusResponse(**data)


@router.post(
    "/api/v1/rail/start",
    summary="컨베이어 벨트 연속 정방향(CW) 가동 시작",
)
async def start_rail(request: Request) -> dict:
    coordinator = _get_coordinator(request)
    rail = request.app.state.adapters.rail
    try:
        res = await rail.start()
        await coordinator._emit_log("INFO", "RAIL", res.get("message", "컨베이어 연속 가동 시작"))
        return res
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"컨베이어 시작 실패: {exc}") from exc


@router.post(
    "/api/v1/rail/stop",
    summary="컨베이어 벨트 즉시 정지",
)
async def stop_rail(request: Request) -> dict:
    coordinator = _get_coordinator(request)
    rail = request.app.state.adapters.rail
    try:
        res = await rail.stop()
        await coordinator._emit_log("WARN", "RAIL", res.get("message", "컨베이어 정지 완료"))
        return res
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"컨베이어 정지 실패: {exc}") from exc


@router.post(
    "/api/v1/rail/transfer",
    response_model=StepActionResult,
    summary="컨베이어 벨트 정량 시간 이송 테스트 (완료 후 자동 정지)",
)
async def transfer_rail(body: RailTransferRequest, request: Request) -> StepActionResult:
    coordinator = _get_coordinator(request)
    rail = request.app.state.adapters.rail
    twin = getattr(request.app.state, "robodk_twin", None)
    try:
        res = await coordinator._run_with_twin(
            rail.transfer(
                job_id="manual_rail_test",
                target_zone=body.target_zone,
                on_feedback=lambda m: coordinator._emit_log("INFO", "RAIL", m),
                duration_sec=body.duration_sec,
                direction=body.direction,
            ),
            twin.run_rail_transfer(move_waffle_to_dock=False) if twin is not None else None,
        )
    except TypeError:
        res = await coordinator._run_with_twin(
            rail.transfer(
                job_id="manual_rail_test",
                target_zone=body.target_zone,
                on_feedback=lambda m: coordinator._emit_log("INFO", "RAIL", m),
            ),
            twin.run_rail_transfer(move_waffle_to_dock=False) if twin is not None else None,
        )
    level = "SUCCESS" if res.success else "ERROR"
    await coordinator._emit_log(level, "RAIL", res.message)
    return res


@router.post(
    "/api/v1/rail/servo",
    summary="컨베이어 서보 각도 이동 (90~180°)",
)
async def move_rail_servo(body: RailServoRequest, request: Request) -> dict:
    coordinator = _get_coordinator(request)
    rail = request.app.state.adapters.rail
    try:
        res = await rail.set_servo(body.angle)
        await coordinator._emit_log("INFO", "RAIL", res.get("message", f"서보 {body.angle}° 이동"))
        return res
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"컨베이어 서보 이동 실패: {exc}") from exc


# =============================================================================
# 4-F. RoboDK 디지털 트윈 (`BlockFactory.rdk`) 제어 API
# =============================================================================
@router.get(
    "/api/v1/twin/status",
    response_model=TwinStatusResponse,
    summary="RoboDK 디지털 트윈 연결·스테이션·단계 상태 조회",
)
async def get_twin_status(request: Request) -> TwinStatusResponse:
    twin = request.app.state.robodk_twin
    return TwinStatusResponse(**(await twin.get_status()))


@router.post(
    "/api/v1/twin/connect",
    response_model=TwinStatusResponse,
    summary="RoboDK API 연결 확인 및 BlockFactory 스테이션 바인딩",
)
async def connect_twin(request: Request) -> TwinStatusResponse:
    twin = request.app.state.robodk_twin
    st = await twin.connect()
    coordinator = _get_coordinator(request)
    if st["connected"]:
        await coordinator._emit_log(
            "SUCCESS",
            "TWIN",
            f"RoboDK 디지털 트윈 연결됨 ({st['host']}:{st['port']} · {st['station_name']})",
        )
    else:
        await coordinator._emit_log(
            "WARN",
            "TWIN",
            st.get("last_error") or "RoboDK 디지털 트윈 미연결",
        )
    return TwinStatusResponse(**st)


@router.patch(
    "/api/v1/twin/config",
    response_model=TwinStatusResponse,
    summary="RoboDK 디지털 트윈 연동 ON/OFF, 동기화 모드(`scripted`/`ros_mirror`) 및 포트/속도 설정 변경",
)
async def update_twin_config(body: TwinConfigUpdate, request: Request) -> TwinStatusResponse:
    twin = request.app.state.robodk_twin
    try:
        st = twin.update_config(
            enabled=body.enabled,
            sync_mode=body.sync_mode,
            host=body.host,
            port=body.port,
            tick_sec=body.tick_sec,
        )
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    coordinator = _get_coordinator(request)
    await coordinator._emit_log(
        "INFO",
        "TWIN",
        (
            f"RoboDK 트윈 설정 변경 — 연동: {'ON' if st['enabled'] else 'OFF'}, "
            f"모드: {st.get('sync_mode', 'scripted')}, 포트: {st['port'] or 'auto'}"
        ),
    )
    return TwinStatusResponse(**st)


@router.post(
    "/api/v1/twin/reset",
    response_model=TwinStatusResponse,
    summary="BlockFactory 씬 초기화 (Waffle 출발지, RED/BLUE 블록 바구니 원위치)",
)
async def reset_twin_scene(request: Request) -> TwinStatusResponse:
    twin = request.app.state.robodk_twin
    st = await twin.reset_scene()
    coordinator = _get_coordinator(request)
    if st["connected"]:
        await coordinator._emit_log("INFO", "TWIN", "RoboDK BlockFactory 씬 초기화 완료")
    return TwinStatusResponse(**st)


@router.post(
    "/api/v1/twin/demo",
    summary="RoboDK BlockFactory 전체 이송 시연 (RED 또는 BLUE)",
)
async def run_twin_demo(body: TwinDemoRequest, request: Request) -> dict:
    twin = request.app.state.robodk_twin
    coordinator = _get_coordinator(request)
    color = body.target_color.value
    await coordinator._emit_log("INFO", "TWIN", f"RoboDK BlockFactory {color} 전체 시연 시작...")
    res = await twin.run_full_demo(color)
    await coordinator._emit_log("SUCCESS" if res["ok"] else "WARN", "TWIN", res["message"])
    return res


# =============================================================================
# 4-G. TurtleBot3 SLAM/Nav2 (`TurtleBot36 · soarm_map`) 제어 API
# =============================================================================
@router.get(
    "/api/v1/turtlebot/status",
    response_model=TurtleBotStatusResponse,
    summary="TurtleBot3 SLAM/Nav2 연결·dry_run·A/B 좌표 상태 조회",
)
async def get_turtlebot_status(request: Request) -> TurtleBotStatusResponse:
    tb = request.app.state.adapters.turtlebot
    data = await tb.get_status()
    return TurtleBotStatusResponse(**data)


@router.post(
    "/api/v1/turtlebot/check",
    summary="TurtleBot3 무이동 사전 점검 (`outbound` | `return` | `align_a`)",
)
async def check_turtlebot_route(body: TurtleBotCheckRequest, request: Request) -> dict:
    coordinator = _get_coordinator(request)
    tb = request.app.state.adapters.turtlebot
    route_key = body.route.strip().lower()
    if route_key not in {"outbound", "return", "align_a"}:
        raise HTTPException(status_code=422, detail="route는 outbound, return, align_a 중 하나여야 합니다.")
    res = await tb.check_route(route_key)
    await coordinator._emit_log(
        "INFO" if res.get("ok") else "WARN",
        "TURTLEBOT",
        res.get("message") or f"TurtleBot3 {route_key} 무이동 점검 완료",
    )
    return res


@router.post(
    "/api/v1/turtlebot/navigate",
    response_model=StepActionResult,
    summary="TurtleBot3 경로 실행/점검 (`execute=False` 기본 무이동 안전 점검)",
)
async def navigate_turtlebot(body: TurtleBotNavigateRequest, request: Request) -> StepActionResult:
    coordinator = _get_coordinator(request)
    tb = request.app.state.adapters.turtlebot
    route_key = body.route.strip().lower()
    if route_key not in {"outbound", "return"}:
        raise HTTPException(status_code=422, detail="route는 outbound 또는 return이어야 합니다.")

    twin = getattr(request.app.state, "robodk_twin", None)
    twin_coro = None
    if body.execute and twin is not None:
        if route_key == "return":
            twin_coro = twin.run_turtlebot_return()
        else:
            twin_coro = twin.run_rail_transfer(move_waffle_to_dock=True)

    res = await coordinator._run_with_twin(
        tb.run_route(
            route_key,
            execute=body.execute,
            phase=body.phase,
            on_feedback=lambda m: coordinator._emit_log("INFO", "TURTLEBOT", m),
        ),
        twin_coro,
    )
    await coordinator._emit_log("SUCCESS" if res.success else "WARN", "TURTLEBOT", res.message)
    return res


@router.post(
    "/api/v1/turtlebot/stop",
    summary="TurtleBot3 주행/점검 즉시 취소 및 정지",
)
async def stop_turtlebot(request: Request) -> dict:
    coordinator = _get_coordinator(request)
    tb = request.app.state.adapters.turtlebot
    await tb.emergency_stop()
    await coordinator._emit_log("WARN", "TURTLEBOT", "TurtleBot3 주행/점검 즉시 취소 및 정지 요청 전송")
    return {"ok": True, "message": "TurtleBot3 정지 요청 완료"}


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
