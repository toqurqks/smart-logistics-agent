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
        description="강제 실패시킬 단계 (None, DETECTING, DOBOT_PICK_PLACE, RAIL_TRANSFER, SOARM_SORT, TURTLEBOT_DELIVERY)",
    )
    override_camera_x: float = Field(0.05, description="Mock Depth 카메라 X 좌표 (m)")
    override_camera_y: float = Field(-0.03, description="Mock Depth 카메라 Y 좌표 (m)")
    override_camera_z: float = Field(0.45, description="Mock Depth 카메라 Z(깊이) 좌표 (m)")
