"""
서버 전반에서 사용하는 요청/응답/상태/좌표 Pydantic 스키마 정의.

PDF 9~10페이지의 인터페이스 정의와 공통 좌표 계약(m, rad, frame_id)을 반영합니다.
"""

from __future__ import annotations

from datetime import datetime, timezone
from enum import Enum
from typing import Any
from uuid import uuid4

from pydantic import BaseModel, Field


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def generate_job_id() -> str:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return f"job_{stamp}_{uuid4().hex[:6]}"


class WorkflowState(str, Enum):
    """PDF 6페이지 ROS 2 Action 기반 순차 제어 상태 머신."""

    IDLE = "IDLE"
    DETECTING = "DETECTING"
    DOBOT_PICK_PLACE = "DOBOT_PICK_PLACE"
    RAIL_TRANSFER = "RAIL_TRANSFER"
    TURTLEBOT_OUTBOUND = "TURTLEBOT_OUTBOUND"
    SOARM_SORT = "SOARM_SORT"
    TURTLEBOT_DELIVERY = "TURTLEBOT_DELIVERY"
    COMPLETED = "COMPLETED"
    ERROR = "ERROR"
    ABORTED = "ABORTED"


class TargetColor(str, Enum):
    """시연 대상 색상 블록 (PDF 3페이지)."""

    RED = "RED"    # 빨간 블록 = 상품 A
    BLUE = "BLUE"  # 파란 블록 = 상품 B
    ALL = "ALL"    # 색상 무관 / 감지된 물체 처리


class TriggerSource(str, Enum):
    LLM = "llm"        # Whisper STT + LLM Tool Calling JSON 입력
    WEB_UI = "web_ui"  # 음성 실패 시 웹 대시보드 수동 버튼 클릭


class Pose3D(BaseModel):
    """공통 3D 좌표 계약: 위치는 meter(m), 회전은 radian(rad), 좌표계(frame_id) 명시."""

    x: float = Field(..., description="X 좌표 (m)")
    y: float = Field(..., description="Y 좌표 (m)")
    z: float = Field(..., description="Z 좌표 (m)")
    roll: float = Field(0.0, description="Roll 각도 (rad)")
    pitch: float = Field(0.0, description="Pitch 각도 (rad)")
    yaw: float = Field(0.0, description="Yaw 각도 (rad)")
    frame_id: str = Field(..., description="좌표계 이름 (예: camera_color_optical_frame, dobot_base_frame)")


# =============================================================================
# 1. 입력 요청 스키마 (Whisper+LLM JSON / 웹 수동 버튼)
# =============================================================================

class LLMWorkflowPayload(BaseModel):
    """
    [TODO: TEAM_INTEGRATION] Whisper + LLM Tool 실행부에서 전송하는 JSON 계약.

    현재는 PDF 9페이지 `start_workflow` 설계안을 기준으로 임시 정의한 스키마입니다.
    손영훈님(음성·LLM 담당)과 실제 JSON 키 이름/값이 확정되면 이 모델과
    `api/routes.py`의 `parse_llm_payload()` 함수만 수정하면 됩니다.
    """

    action: str = Field("start_workflow", description="LLM Tool 호출 이름 (예: start_workflow, abort)")
    job_id: str | None = Field(None, description="작업 고유 ID (미전달 시 서버 자동 생성)")
    target_color: str = Field(
        "ALL",
        description="목표 상품/색상 (예: RED, BLUE, ALL, 빨강, 파랑, 상품A, 상품B 등 허용)",
    )
    quantity: int = Field(1, ge=1, le=10, description="처리 수량 (기본 1사이클)")
    raw_text: str | None = Field(None, description="Whisper가 인식한 원문 한국어 텍스트(로그용)")
    metadata: dict[str, Any] = Field(default_factory=dict, description="LLM 추가 메타데이터(선택)")


class ManualTriggerRequest(BaseModel):
    """웹 대시보드 수동 버튼 클릭(음성 입력 Fallback) 요청 스키마."""

    target_color: TargetColor = Field(TargetColor.RED, description="선택한 색상 블록")
    quantity: int = Field(1, ge=1, le=10, description="반복 사이클 수")
    note: str | None = Field(None, description="수동 실행 메모(선택)")


class WorkflowRequest(BaseModel):
    """내부 상태 머신이 사용하는 통합 작업 요청 모델."""

    job_id: str = Field(default_factory=generate_job_id)
    target_color: TargetColor = TargetColor.ALL
    quantity: int = 1
    source: TriggerSource = TriggerSource.WEB_UI
    raw_text: str | None = None
    metadata: dict[str, Any] = Field(default_factory=dict)


# =============================================================================
# 2. 장비 단계별 응답(Result) 스키마
# =============================================================================

class VisionDetectResult(BaseModel):
    detected: bool
    color_label: str = "UNKNOWN"
    pose: Pose3D | None = None
    confidence: float = 1.0
    timestamp: str = Field(default_factory=utc_now_iso)
    message: str = ""


class StepActionResult(BaseModel):
    success: bool
    stage: str
    message: str = ""
    details: dict[str, Any] = Field(default_factory=dict)
    timestamp: str = Field(default_factory=utc_now_iso)


# =============================================================================
# 3. 실시간 상태, 로그, 설정, Mock 시뮬레이션 제어 스키마
# =============================================================================

class LogEntry(BaseModel):
    timestamp: str = Field(default_factory=utc_now_iso)
    level: str = "INFO"  # INFO, WARN, ERROR, SUCCESS
    stage: str = "SYSTEM"
    message: str


class JobRecord(BaseModel):
    job_id: str
    source: TriggerSource
    target_color: TargetColor
    raw_text: str | None = None
    final_state: WorkflowState
    camera_pose: Pose3D | None = None
    dobot_pose: Pose3D | None = None
    started_at: str
    finished_at: str | None = None
    duration_sec: float | None = None
    error_message: str | None = None


class CoordinatorStatus(BaseModel):
    state: WorkflowState
    active_job_id: str | None = None
    active_source: TriggerSource | None = None
    target_color: TargetColor | None = None
    current_step_message: str = "대기 중"
    camera_pose: Pose3D | None = None
    dobot_pose: Pose3D | None = None
    dobot_pose_mm: dict[str, float] | None = None
    enable_turtlebot_step: bool = True
    adapter_modes: dict[str, str] = Field(default_factory=dict)
    last_error: str | None = None
    updated_at: str = Field(default_factory=utc_now_iso)


class ConfigUpdateRequest(BaseModel):
    enable_turtlebot_step: bool | None = None


class MockSimulationConfig(BaseModel):
    """기기 없이 테스트할 때 웹 UI에서 Mock 동작을 제어하기 위한 설정."""

    step_delay_sec: float = Field(1.0, ge=0.05, le=10.0, description="각 단계 시뮬레이션 소요 시간(초)")
    fail_stage: str | None = Field(
        None,
        description="강제 실패시킬 단계 (None, DETECTING, DOBOT_PICK_PLACE, RAIL_TRANSFER, TURTLEBOT_OUTBOUND, SOARM_SORT, TURTLEBOT_DELIVERY)",
    )
    override_camera_x: float = Field(0.05, description="Mock Depth 카메라 X 좌표 (m)")
    override_camera_y: float = Field(-0.03, description="Mock Depth 카메라 Y 좌표 (m)")
    override_camera_z: float = Field(0.45, description="Mock Depth 카메라 Z(깊이) 좌표 (m)")


# =============================================================================
# 4. 웹 대시보드 실시간 탐지 물체 조회 / 카메라 설정 스키마
# =============================================================================

class DetectedObjectInfo(BaseModel):
    """웹 대시보드에서 개별 탐지 물체를 표시하기 위한 구조화 정보."""

    class_name: str
    color_label: str = "UNKNOWN"
    confidence: float = 0.0
    bbox_xyxy: list[int] = Field(default_factory=list)
    center_px: list[int] = Field(default_factory=list)
    camera_pose: Pose3D
    dobot_pose: Pose3D | None = None
    dobot_pose_mm: dict[str, float] | None = None
    in_workspace: bool = True
    workspace_warning: str | None = None
    source: str = "mock"
    valid_depth_pixels: int = 0


class VisionInspectionResponse(BaseModel):
    """현재 카메라 시야 내 탐지된 물체 목록 응답."""

    adapter_mode: str
    target_color: str = "ALL"
    detector_mode: str = "hybrid"
    roi_xyxy: list[int] | None = None
    count: int = 0
    objects: list[DetectedObjectInfo] = Field(default_factory=list)
    captured_at: str = Field(default_factory=utc_now_iso)
    message: str = ""


class VisionRuntimeConfig(BaseModel):
    """웹 UI에서 실시간 변경 가능한 비전 탐지 설정."""

    adapter_mode: str = "mock"
    detector_mode: str = "hybrid"
    roi_xyxy: list[int] | None = None
    show_depth: bool = False


class VisionRuntimeConfigUpdate(BaseModel):
    detector_mode: str | None = Field(None, description="hybrid, hsv, yolo 중 선택")
    roi_xyxy: list[int] | None = Field(None, description="[x1, y1, x2, y2] 또는 빈 리스트 []로 해제")
    show_depth: bool | None = None


# =============================================================================
# 5. Hand-Eye 캘리브레이션 & Dobot MoveL/MoveC 픽킹 경로 스키마
# =============================================================================

class CalibrationPointPair(BaseModel):
    """카메라 3D 좌표(m) <-> Dobot 실측 좌표(mm) 대응 기준점 쌍."""

    label: str = Field("P1", description="기준점 이름 (예: center, top_left)")
    cam_x_m: float = Field(..., description="카메라 X 좌표 (m)")
    cam_y_m: float = Field(..., description="카메라 Y 좌표 (m)")
    cam_z_m: float = Field(..., gt=0.0, description="카메라 Z 깊이 (m)")
    dobot_x_mm: float = Field(..., description="Dobot 실측 X 좌표 (mm)")
    dobot_y_mm: float = Field(..., description="Dobot 실측 Y 좌표 (mm)")
    dobot_z_mm: float = Field(..., description="Dobot 실측 Z 좌표 (mm)")


class CalibrationSolveRequest(BaseModel):
    points: list[CalibrationPointPair] = Field(..., min_length=3, description="최소 3개(권장 4~6개) 기준점 쌍")
    persist: bool = Field(True, description="True이면 calibration_data.json 파일로 저장")


class CalibrationTuningUpdate(BaseModel):
    fine_offset_mm: list[float] | None = Field(None, description="미세 보정 [dx, dy, dz] (mm)")
    approach_height_mm: float | None = Field(None, ge=5.0, le=180.0, description="상공 접근 높이 (mm)")
    hover_test_offset_mm: float | None = Field(None, ge=-30.0, le=100.0, description="허공 안전 테스트 Z 오프셋 (mm)")
    conveyor_place_pose_mm: list[float] | None = Field(
        None,
        description="고정 컨베이어 벨트 적재 좌표 [x, y, z] (mm)",
    )
    movec_fallback_policy: str | None = Field(
        None,
        description="MoveC 실패/알람 시 정책: 'movej' (자동 전환) 또는 'stop' (즉시 정지)",
    )
    use_fixed_pick_z: bool | None = Field(
        None,
        description="True이면 카메라 Z 대신 고정 파지 Z(fixed_pick_z_mm) 사용",
    )
    fixed_pick_z_mm: float | None = Field(
        None,
        ge=-50.0,
        le=175.0,
        description="고정 파지 Z 높이 (mm)",
    )
    workspace_limits_mm: dict[str, list[float]] | None = Field(
        None,
        description="안전 작업 영역 {'x': [min, max], 'y': [min, max], 'z': [min, max]} (mm)",
    )
    persist: bool = Field(True, description="True이면 파일에 저장")


class CalibrationStatusResponse(BaseModel):
    is_calibrated: bool
    matrix_4x4: list[list[float]]
    fine_offset_mm: list[float]
    approach_height_mm: float
    hover_test_offset_mm: float
    conveyor_place_pose_mm: list[float] = Field(default_factory=lambda: [250.0, 0.0, 50.0])
    movec_fallback_policy: str = "movej"
    use_fixed_pick_z: bool = False
    fixed_pick_z_mm: float = 57.0
    workspace_limits_mm: dict[str, list[float]]
    rmse_mm: float | None = None
    max_error_mm: float | None = None
    det_rotation: float = 1.0
    points: list[dict[str, Any]] = Field(default_factory=list)
    per_point_errors_mm: list[dict[str, Any]] = Field(default_factory=list)
    verdict: str | None = None


class DobotWaypoint(BaseModel):
    step: int
    name: str
    motion: str  # "MoveL", "MoveC", "MoveJ", "IO_WAIT"
    x_mm: float
    y_mm: float
    z_mm: float
    r_deg: float = 0.0
    cir_x_mm: float | None = None
    cir_y_mm: float | None = None
    cir_z_mm: float | None = None
    suction: bool | None = None
    command: str
    note: str = ""


class DobotPickPlanRequest(BaseModel):
    target_color: TargetColor = Field(TargetColor.RED, description="카메라로 찾을 목표 블록 색상 (camera_pose 미지정 시)")
    camera_pose: Pose3D | None = Field(None, description="직접 변환할 카메라 3D 좌표(m). 비우면 카메라에서 자동 탐지")
    approach_height_mm: float | None = Field(None, ge=5.0, le=180.0)
    hover_test_offset_mm: float | None = Field(None, ge=-30.0, le=100.0)
    include_place_sequence: bool = Field(True, description="컨베이어 시작점 적재(Place) 경로 포함 여부")
    use_stable_detection: bool = Field(True, description="True이면 다중 프레임 중앙값으로 정밀 좌표 측정")


class DobotPickPlanResponse(BaseModel):
    detected: bool = True
    color_label: str = "UNKNOWN"
    is_calibrated: bool
    in_workspace: bool
    safe_to_execute: bool
    camera_pose: Pose3D | None = None
    dobot_pick_pose_m: Pose3D | None = None
    dobot_pick_pose_mm: dict[str, float] | None = None
    approach_height_mm: float = 55.0
    hover_test_offset_mm: float = 0.0
    warnings: list[str] = Field(default_factory=list)
    waypoints: list[DobotWaypoint] = Field(default_factory=list)
    message: str = ""


class DobotPoseResponse(BaseModel):
    connected: bool
    mode: str
    port: str | None = None
    x_mm: float = 0.0
    y_mm: float = 0.0
    z_mm: float = 0.0
    r_deg: float = 0.0
    j1_deg: float = 0.0
    j2_deg: float = 0.0
    j3_deg: float = 0.0
    j4_deg: float = 0.0
    message: str = ""


class DobotSuctionRequest(BaseModel):
    active: bool = Field(..., description="True: 흡착/파지 ON, False: OFF")


class DobotExecutePickRequest(BaseModel):
    target_color: TargetColor = Field(TargetColor.RED, description="이동할 목표 블록 색상")
    execution_mode: str = Field(
        "hover_only",
        description="hover_only (상공+하강 위치확인, 흡착OFF), pick_only (파지+상승), pick_and_place (적재까지 전체)",
    )
    hover_test_offset_mm: float | None = Field(None, ge=-30.0, le=100.0)
    allow_uncalibrated: bool = Field(False, description="캘리브레이션 미완료 시에도 강제 실행 허용 여부 (기본 False)")
    use_stable_detection: bool = Field(True, description="True이면 5프레임 중앙값 측정 사용")


class DobotExecutePickResponse(BaseModel):
    success: bool
    execution_mode: str
    plan: DobotPickPlanResponse
    executed_steps: int = 0
    message: str = ""


# =============================================================================
# 6. `factory_voice` 음성 / LLM 명령 연동 스키마
# =============================================================================

class VoiceCommandRequest(BaseModel):
    text: str = Field(..., min_length=1, max_length=200, description="한국어 음성 전사문 또는 텍스트 명령")
    request_id: str | None = Field(None, description="중복 방지용 UUID (미전달 시 자동 생성)")
    dry_run: bool = Field(False, description="True이면 파싱·검증만 수행하고 공정은 시작하지 않음")


class VoiceCommandResponse(BaseModel):
    request_id: str
    accepted: bool
    status: str  # ACCEPTED, ABORTED, CLARIFY, REJECTED, DUPLICATE, BUSY, UNAVAILABLE, IGNORED, ERROR
    text: str
    normalized_text: str = ""
    color: str | None = None
    quantity: int | None = None
    parser_mode: str = "mock"
    model: str | None = None
    reason: str = ""
    elapsed_ms: int = 0
    timestamp: str = Field(default_factory=utc_now_iso)


class VoiceConfigUpdate(BaseModel):
    llm_mode: str | None = Field(None, description="auto, mock, ollama 중 선택")
    model: str | None = Field(None, description="Ollama 모델 태그 (예: qwen3.5:9b)")


class VoiceStatusResponse(BaseModel):
    llm_mode: str
    configured_model: str
    active_parser: str
    active_model: str | None = None
    ollama_reachable: bool = False
    ollama_models: list[str] = Field(default_factory=list)
    whisper_available: bool = False
    ros2_service_attached: bool = False
    ros2_services: list[str] = Field(default_factory=list)
    history: list[VoiceCommandResponse] = Field(default_factory=list)


# =============================================================================
# 7. Raspberry Pi 5 컨베이어 벨트 제어 스키마 (`/api/v1/rail/*`)
# =============================================================================

class RailStatusResponse(BaseModel):
    connected: bool
    mode: str
    host: str = ""
    port: int = 0
    running: bool = False
    direction: str = "CCW"
    angle: int = 135
    transfer_sec: float = 4.0
    message: str = ""


class RailTransferRequest(BaseModel):
    duration_sec: float | None = Field(None, ge=0.1, le=30.0, description="정량 이송 시간(초)")
    target_zone: str = Field("SOARM_SORT_ZONE", description="목표 구역 이름")
    direction: str | None = Field(None, description="이동 방향: CCW(기본) 또는 CW")


class RailServoRequest(BaseModel):
    angle: int = Field(135, ge=90, le=180, description="서보 각도 (90~180°)")


# =============================================================================
# 8. RoboDK 디지털 트윈 (`BlockFactory.rdk`) 제어 스키마 (`/api/v1/twin/*`)
# =============================================================================

class TwinStatusResponse(BaseModel):
    enabled: bool = True
    connected: bool = False
    sync_mode: str = "scripted"
    route_shape: str = "U_SHAPED"
    live_dobot_active: bool = False
    live_waffle_active: bool = False
    suction_active: bool = False
    host: str = "127.0.0.1"
    port: int = 0
    station_name: str = ""
    station_path: str = ""
    phase: str = "DISCONNECTED"
    busy: bool = False
    active_color: str = "RED"
    waffle_location: str = "START"
    tick_sec: float = 0.035
    last_error: str | None = None


class TwinConfigUpdate(BaseModel):
    enabled: bool | None = None
    sync_mode: str | None = Field(
        None,
        description="동기화 모드: scripted(좌표 기반 ㄷ자 시뮬레이션) | ros_mirror(실제 ROS 2 실시간 모방)",
    )
    host: str | None = None
    port: int | None = Field(None, ge=0, le=65535, description="0이면 자동 탐색(20501/20500/20576)")
    tick_sec: float | None = Field(None, ge=0.0, le=0.2, description="프레임 간 지연 시간(초)")


class TwinDemoRequest(BaseModel):
    target_color: TargetColor = Field(TargetColor.RED, description="시연할 블록 색상 (RED 또는 BLUE)")


# =============================================================================
# 9. TurtleBot3 SLAM/Nav2 (`TurtleBot36 · soarm_map`) 제어 스키마 (`/api/v1/turtlebot/*`)
# =============================================================================

class TurtleBotStatusResponse(BaseModel):
    connected: bool = False
    mode: str = "mock"
    backend: str = "mock"
    dry_run: bool = True
    busy: bool = False
    ros_domain_id: int = 36
    map_file: str = "soarm_map.yaml"
    pose_a: dict | None = None
    pose_b: dict | None = None
    message: str = ""


class TurtleBotCheckRequest(BaseModel):
    route: str = Field("outbound", description="점검 대상: outbound | return | align_a")


class TurtleBotNavigateRequest(BaseModel):
    route: str = Field("outbound", description="경로: outbound(A->B) | return(B->A)")
    execute: bool = Field(False, description="False=무이동 사전 점검(기본 안전값), True=실제 Nav2 이동 요청")
    phase: str | None = Field(None, description="선택 구간 (outbound: start|left|1|2|B|candidate / return: B|wp_1|stage)")
