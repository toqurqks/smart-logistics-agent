"""
Mock(모의/가상) 장비 어댑터 구현체.

실제 Dobot, 컨베이어 벨트, SO-ARM, TurtleBot, Depth 카메라가 연결되지 않은 환경에서도
전체 통신 흐름, 상태 머신, 좌표 변환, 웹 대시보드, 예외/비상정지 동작을
실제처럼 시뮬레이션하고 검증할 수 있게 해줍니다.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass

from adapters.base import (
    DobotAdapter,
    FeedbackCallback,
    RailAdapter,
    SoArmAdapter,
    TurtleBotAdapter,
    VisionAdapter,
)
from core.calibration import pose_m_to_dobot_mm
from models.schemas import (
    MockSimulationConfig,
    Pose3D,
    StepActionResult,
    TargetColor,
    VisionDetectResult,
)


@dataclass
class MockRuntimeState:
    """웹 UI에서 실시간으로 조정 가능한 Mock 시뮬레이션 파라미터."""

    config: MockSimulationConfig


async def _simulate_work(
    total_sec: float,
    messages: list[str],
    on_feedback: FeedbackCallback | None,
) -> None:
    """단계 진행 피드백을 일정 간격으로 발행하며 대기 (취소 시 즉시 CancelledError 전파)."""
    if not messages:
        await asyncio.sleep(total_sec)
        return
    interval = max(total_sec / len(messages), 0.02)
    for msg in messages:
        if on_feedback:
            await on_feedback(msg)
        await asyncio.sleep(interval)


class MockVisionAdapter(VisionAdapter):
    mode = "mock"

    def __init__(self, runtime: MockRuntimeState) -> None:
        self.runtime = runtime

    async def detect_object(
        self,
        target_color: TargetColor,
        on_feedback: FeedbackCallback | None = None,
    ) -> VisionDetectResult:
        cfg = self.runtime.config
        await _simulate_work(
            cfg.step_delay_sec,
            [
                f"[Mock Vision] Depth 카메라 프레임 캡처 중 (목표 색상: {target_color.value})",
                "[Mock Vision] RGB-D 색상 세그멘테이션 및 3D 포인트 클라우드 중심점 계산 중...",
            ],
            on_feedback,
        )

        if cfg.fail_stage == "DETECTING":
            return VisionDetectResult(
                detected=False,
                color_label="NONE",
                pose=None,
                confidence=0.0,
                message="[Mock Vision] 강제 실패 시뮬레이션: 시야 내 목표 물체를 찾지 못했습니다.",
            )

        detected_color = "RED" if target_color == TargetColor.ALL else target_color.value
        pose = Pose3D(
            x=cfg.override_camera_x,
            y=cfg.override_camera_y,
            z=cfg.override_camera_z,
            roll=0.0,
            pitch=0.0,
            yaw=0.0,
            frame_id="camera_color_optical_frame",
        )
        return VisionDetectResult(
            detected=True,
            color_label=detected_color,
            pose=pose,
            confidence=0.97,
            message=f"[Mock Vision] {detected_color} 블록 감지 완료 (x={pose.x}, y={pose.y}, z={pose.z} m)",
        )


class MockDobotAdapter(DobotAdapter):
    mode = "mock"

    def __init__(self, runtime: MockRuntimeState) -> None:
        self.runtime = runtime

    async def is_ready(self) -> bool:
        return True

    async def pick_and_place(
        self,
        job_id: str,
        pick_pose: Pose3D,
        place_pose: Pose3D,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        cfg = self.runtime.config
        pick_mm = pose_m_to_dobot_mm(pick_pose)
        place_mm = pose_m_to_dobot_mm(place_pose)

        await _simulate_work(
            cfg.step_delay_sec,
            [
                f"[Mock Dobot] 목표 상공 이동 중 (x={pick_mm['x_mm']}mm, y={pick_mm['y_mm']}mm, z={pick_mm['z_mm']}mm)",
                "[Mock Dobot] 물체 파지(Suction/Gripper ON) 및 상승 중...",
                f"[Mock Dobot] 컨베이어 시작점 이동 및 적재 중 (x={place_mm['x_mm']}mm, y={place_mm['y_mm']}mm)",
            ],
            on_feedback,
        )

        if cfg.fail_stage == "DOBOT_PICK_PLACE":
            return StepActionResult(
                success=False,
                stage="DOBOT_PICK_PLACE",
                message="[Mock Dobot] 강제 실패 시뮬레이션: 파지 실패 또는 작업 한계 오류.",
            )

        return StepActionResult(
            success=True,
            stage="DOBOT_PICK_PLACE",
            message="[Mock Dobot] Pick & Place 및 컨베이어 시작점 적재 완료.",
            details={"job_id": job_id, "pick_mm": pick_mm, "place_mm": place_mm},
        )

    async def emergency_stop(self) -> None:
        return None


class MockRailAdapter(RailAdapter):
    mode = "mock"

    def __init__(self, runtime: MockRuntimeState) -> None:
        self.runtime = runtime

    async def is_ready(self) -> bool:
        return True

    async def transfer(
        self,
        job_id: str,
        target_zone: str = "SOARM_SORT_ZONE",
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        cfg = self.runtime.config
        await _simulate_work(
            cfg.step_delay_sec,
            [
                "[Mock Rail] 컨베이어 벨트 구동 시작 (시작점 -> 분류 구역)",
                f"[Mock Rail] 물체 이송 중... 목표 구역: {target_zone} (진행률 50%)",
                f"[Mock Rail] {target_zone} 종점 도달 센서 감지 -> 벨트 정지",
            ],
            on_feedback,
        )

        if cfg.fail_stage == "RAIL_TRANSFER":
            return StepActionResult(
                success=False,
                stage="RAIL_TRANSFER",
                message="[Mock Rail] 강제 실패 시뮬레이션: 컨베이어 종점 도달 신호 미수신(타임아웃).",
            )

        return StepActionResult(
            success=True,
            stage="RAIL_TRANSFER",
            message=f"[Mock Rail] 컨베이어 벨트 이송 완료 ({target_zone} 도착).",
            details={"job_id": job_id, "target_zone": target_zone},
        )

    async def emergency_stop(self) -> None:
        return None


class MockSoArmAdapter(SoArmAdapter):
    mode = "mock"

    def __init__(self, runtime: MockRuntimeState) -> None:
        self.runtime = runtime

    async def is_ready(self) -> bool:
        return True

    async def trigger_sort(
        self,
        job_id: str,
        color_label: str,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        cfg = self.runtime.config
        slot_name = "구역 A (빨강)" if color_label == "RED" else "구역 B (파랑)"
        await _simulate_work(
            cfg.step_delay_sec,
            [
                f"[Mock SO-ARM] ACT/Diffusion 정책 추론 트리거 수신 (색상: {color_label})",
                "[Mock SO-ARM] 자체 카메라 관측 및 모방학습 액션 시퀀스 실행 중...",
                f"[Mock SO-ARM] 컨베이어 위 물체 파지 -> TurtleBot 적재함 '{slot_name}' 분류 적재 완료",
            ],
            on_feedback,
        )

        if cfg.fail_stage == "SOARM_SORT":
            return StepActionResult(
                success=False,
                stage="SOARM_SORT",
                message="[Mock SO-ARM] 강제 실패 시뮬레이션: 모방학습 파지/분류 적재 검증 실패.",
            )

        return StepActionResult(
            success=True,
            stage="SOARM_SORT",
            message=f"[Mock SO-ARM] 모방학습 분류 및 적재 검증 완료 ({slot_name}).",
            details={"job_id": job_id, "color_label": color_label, "slot": slot_name, "loaded_verified": True},
        )

    async def emergency_stop(self) -> None:
        return None


class MockTurtleBotAdapter(TurtleBotAdapter):
    mode = "mock"

    def __init__(self, runtime: MockRuntimeState) -> None:
        self.runtime = runtime

    async def is_ready(self) -> bool:
        return True

    async def deliver(
        self,
        job_id: str,
        goal_pose: Pose3D,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        cfg = self.runtime.config
        await _simulate_work(
            cfg.step_delay_sec,
            [
                "[Mock TurtleBot] 출발 전 적재 상태 확인 완료",
                f"[Mock TurtleBot] Nav2 자율주행 중 -> 목표 (x={goal_pose.x}m, y={goal_pose.y}m)",
                "[Mock TurtleBot] Dobot 지정 도착점 도달 및 정지 완료",
            ],
            on_feedback,
        )

        if cfg.fail_stage == "TURTLEBOT_DELIVERY":
            return StepActionResult(
                success=False,
                stage="TURTLEBOT_DELIVERY",
                message="[Mock TurtleBot] 강제 실패 시뮬레이션: 자율주행 경로 차단 또는 목표 도달 실패.",
            )

        return StepActionResult(
            success=True,
            stage="TURTLEBOT_DELIVERY",
            message="[Mock TurtleBot] 지정 도착점 복귀 완료.",
            details={"job_id": job_id, "goal_pose": goal_pose.model_dump()},
        )

    async def emergency_stop(self) -> None:
        return None
