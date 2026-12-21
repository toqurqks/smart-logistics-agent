"""
장비별 추상 통신 인터페이스(ABC) 정의.

중앙 제어기(FactoryCoordinator)는 오직 이 파일의 인터페이스만 호출합니다.
따라서 실제 기기 연동 시 MockAdapter -> ROS2Adapter 로 교체해도
상태 머신, 웹 UI, API 코드는 단 한 줄도 수정할 필요가 없습니다.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Awaitable, Callable
from dataclasses import dataclass

from models.schemas import (
    DetectedObjectInfo,
    Pose3D,
    StepActionResult,
    TargetColor,
    VisionDetectResult,
    VisionInspectionResponse,
    VisionRuntimeConfig,
    VisionRuntimeConfigUpdate,
)

FeedbackCallback = Callable[[str], Awaitable[None]]


class VisionAdapter(ABC):
    """STEP 02: Depth 카메라(RealSense D435i) 물체 색상 및 3D 좌표 인식."""

    mode: str = "base"

    @abstractmethod
    async def detect_object(
        self,
        target_color: TargetColor,
        on_feedback: FeedbackCallback | None = None,
    ) -> VisionDetectResult:
        """물체 감지 요청 (`/vision/detect_object` Service 대응)."""

    async def inspect_scene(
        self,
        target_color: TargetColor = TargetColor.ALL,
        *,
        refresh: bool = True,
    ) -> VisionInspectionResponse:
        """웹 대시보드용 현재 시야 내 탐지 물체 목록 조회."""
        return VisionInspectionResponse(
            adapter_mode=self.mode,
            target_color=target_color.value,
            count=0,
            objects=[],
            message=f"{self.mode} 어댑터는 실시간 씬 조회를 지원하지 않습니다.",
        )

    async def get_snapshot_jpeg(
        self,
        target_color: TargetColor = TargetColor.ALL,
        *,
        refresh: bool = True,
        show_depth: bool | None = None,
    ) -> bytes | None:
        """웹 대시보드용 탐지 오버레이 JPEG 이미지 반환."""
        return None

    def get_vision_config(self) -> VisionRuntimeConfig:
        return VisionRuntimeConfig(adapter_mode=self.mode)

    def update_vision_config(self, update: VisionRuntimeConfigUpdate) -> VisionRuntimeConfig:
        return self.get_vision_config()

    def close(self) -> None:
        return None


class DobotAdapter(ABC):
    """STEP 03: Dobot Pick & Place (변환된 좌표 파지 -> 컨베이어 레일 시작점 적재)."""

    mode: str = "base"

    @abstractmethod
    async def is_ready(self) -> bool:
        """다음 작업 수락 가능 여부(장비 준비 상태) 확인."""

    @abstractmethod
    async def pick_and_place(
        self,
        job_id: str,
        pick_pose: Pose3D,
        place_pose: Pose3D,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        """Pick & Place 실행 (`/dobot/pick_place` Action 대응)."""

    @abstractmethod
    async def emergency_stop(self) -> None:
        """비상 정지 / 진행 중 Action 취소."""

    async def get_current_pose(self) -> dict[str, object]:
        """현재 Dobot 엔드이펙터 좌표 조회 (캘리브레이션 티칭 및 모니터링용)."""
        raise NotImplementedError(f"{self.mode} 어댑터는 실시간 좌표 조회를 지원하지 않습니다.")

    async def execute_waypoints(
        self,
        waypoints: list[dict[str, object]],
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        """MoveJ / MoveL 웨이포인트 시퀀스 직접 실행."""
        raise NotImplementedError(f"{self.mode} 어댑터는 웨이포인트 직접 실행을 지원하지 않습니다.")

    async def set_suction(self, active: bool) -> dict[str, object]:
        """흡착컵/그리퍼 수동 ON/OFF."""
        raise NotImplementedError(f"{self.mode} 어댑터는 수동 엔드이펙터 제어를 지원하지 않습니다.")

    async def home(self) -> dict[str, object]:
        """Dobot 홈(원점 복귀)."""
        raise NotImplementedError(f"{self.mode} 어댑터는 홈 복귀를 지원하지 않습니다.")

    def close(self) -> None:
        return None


class RailAdapter(ABC):
    """STEP 04: 컨베이어 벨트(레일) 시작점 -> SO-ARM 분류 구역 종점 이송."""

    mode: str = "base"

    @abstractmethod
    async def is_ready(self) -> bool:
        """레일 준비 상태 확인."""

    @abstractmethod
    async def transfer(
        self,
        job_id: str,
        target_zone: str = "SOARM_SORT_ZONE",
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        """컨베이어 벨트 이송 실행 (`/rail/transfer` Action 대응)."""

    @abstractmethod
    async def emergency_stop(self) -> None:
        """레일 즉시 정지."""


class SoArmAdapter(ABC):
    """STEP 05: SO-ARM(ACT/Diffusion 모방학습 정책) 추론 트리거 및 분류·적재."""

    mode: str = "base"

    @abstractmethod
    async def is_ready(self) -> bool:
        """SO-ARM 준비 상태 확인."""

    @abstractmethod
    async def trigger_sort(
        self,
        job_id: str,
        color_label: str,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        """컨베이어 이송 완료 후 SO-ARM 정책 추론 트리거 (`/soarm/sort` Action 대응)."""

    @abstractmethod
    async def emergency_stop(self) -> None:
        """SO-ARM 추론/동작 중단."""


class TurtleBotAdapter(ABC):
    """STEP 06 (선택): TurtleBot3 적재 검증 및 Dobot 지정 구역 자율주행 복귀."""

    mode: str = "base"

    @abstractmethod
    async def is_ready(self) -> bool:
        """TurtleBot3 대기 상태 및 적재함 준비 확인."""

    @abstractmethod
    async def deliver(
        self,
        job_id: str,
        goal_pose: Pose3D,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        """지정 구역 자율주행 복귀 (`/turtlebot/deliver` Action 대응)."""

    @abstractmethod
    async def emergency_stop(self) -> None:
        """주행 목표 취소 및 정지."""


@dataclass
class AdapterBundle:
    """중앙 제어기에 주입되는 5개 장비 어댑터 묶음."""

    vision: VisionAdapter
    dobot: DobotAdapter
    rail: RailAdapter
    soarm: SoArmAdapter
    turtlebot: TurtleBotAdapter
    shutdown_hooks: list[Callable[[], None]]

    def modes_summary(self) -> dict[str, str]:
        return {
            "vision": self.vision.mode,
            "dobot": self.dobot.mode,
            "rail": self.rail.mode,
            "soarm": self.soarm.mode,
            "turtlebot": self.turtlebot.mode,
        }

    def close(self) -> None:
        for hook in self.shutdown_hooks:
            try:
                hook()
            except Exception:
                pass
