"""
ROS 2 Humble (rclpy) Service / Action 클라이언트 어댑터 스텁.

=============================================================================
[TODO: USER_FILL / TEAM_INTEGRATION]
실제 ROS 2 장비(Ubuntu + ROS 2 Humble)와 연결할 때 이 파일의 주석을 해제하고
팀에서 정의한 커스텀 인터페이스 패키지(`agentic_logistics_interfaces` 등)를
import하여 연결하면 됩니다.
=============================================================================

전환 방법:
1. ROS 2 워크스페이스에서 커스텀 `.srv` / `.action` 빌드 및 `source install/setup.bash`
2. 아래 각 어댑터 클래스의 `[TODO]` 부분에 실제 Service/Action 타입 연결
3. `config.py` 또는 환경변수에서 `ADAPTER_MODE=ros2` (또는 장비별 `DOBOT_MODE=ros2` 등) 설정

참고: Windows 등 rclpy가 설치되지 않은 환경에서도 이 파일은 안전하게 import되며,
실제로 `mode="ros2"`로 실행할 때만 rclpy 존재 여부를 검사합니다.
"""

from __future__ import annotations

import asyncio
import threading
from typing import Any

from adapters.base import (
    DobotAdapter,
    FeedbackCallback,
    RailAdapter,
    SoArmAdapter,
    TurtleBotAdapter,
    VisionAdapter,
)
from config import settings
from models.schemas import Pose3D, StepActionResult, TargetColor, VisionDetectResult

try:
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node

    ROS2_AVAILABLE = True
except ImportError:  # Windows 또는 ROS 2 미설치 환경
    rclpy = None  # type: ignore[assignment]
    ActionClient = Any  # type: ignore[misc, assignment]
    MultiThreadedExecutor = Any  # type: ignore[misc, assignment]
    Node = Any  # type: ignore[misc, assignment]
    ROS2_AVAILABLE = False


# =============================================================================
# [TODO: TEAM_INTEGRATION] `logistics_interfaces` 빌드 후 아래 import 주석 해제
# (`colcon build --packages-select logistics_interfaces && source install/setup.bash`)
# =============================================================================
# from geometry_msgs.msg import PoseStamped
# from logistics_interfaces.srv import DetectObject
# from logistics_interfaces.action import (
#     DobotPickPlace,
#     RailTransfer,
#     SoArmSort,
#     TurtleBotDeliver,
# )


class ROS2BridgeManager:
    """
    FastAPI(asyncio)와 ROS 2(rclpy MultiThreadedExecutor)를 함께 돌리기 위한 브릿지.
    백그라운드 스레드에서 rclpy executor를 spin하고,
    각 ROS 2 어댑터가 공유할 단일 ROS 2 Node를 제공합니다.
    """

    def __init__(self, node_name: str = settings.ros2_node_name) -> None:
        if not ROS2_AVAILABLE:
            raise RuntimeError(
                "ROS 2 (rclpy) 환경을 찾을 수 없습니다. "
                "Ubuntu + ROS 2 Humble 환경에서 `source /opt/ros/humble/setup.bash` 후 실행하거나, "
                "로컬 테스트 시 `ADAPTER_MODE=mock`을 사용하세요."
            )

        if not rclpy.ok():
            rclpy.init()

        self.node = rclpy.create_node(node_name)
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self._spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin_thread.start()

    async def await_ros_future(self, ros_future: Any) -> Any:
        """ROS 2 rclpy Future를 FastAPI asyncio 코루틴에서 안전하게 await하는 헬퍼."""
        loop = asyncio.get_running_loop()
        py_future: asyncio.Future[Any] = loop.create_future()

        def _on_done(fut: Any) -> None:
            try:
                res = fut.result()
            except Exception as exc:
                loop.call_soon_threadsafe(py_future.set_exception, exc)
            else:
                loop.call_soon_threadsafe(py_future.set_result, res)

        ros_future.add_done_callback(_on_done)
        return await py_future

    def shutdown(self) -> None:
        if not ROS2_AVAILABLE:
            return
        try:
            self.executor.shutdown()
            self.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


# =============================================================================
# 1. Vision 어댑터 — ROS 2 Service Client (`/vision/detect_object`)
# =============================================================================
class ROS2VisionAdapter(VisionAdapter):
    """[TODO: USER_FILL] 김태수님 담당 — RealSense D435i 비전 노드 연동."""

    mode = "ros2"

    def __init__(self, bridge: ROS2BridgeManager) -> None:
        self.bridge = bridge
        self.service_name = settings.ros2_vision_service
        # [TODO: USER_FILL] 커스텀 서비스 타입 연결 후 주석 해제:
        # self.client = bridge.node.create_client(DetectObject, self.service_name)

    async def detect_object(
        self,
        target_color: TargetColor,
        on_feedback: FeedbackCallback | None = None,
    ) -> VisionDetectResult:
        if on_feedback:
            await on_feedback(f"[ROS2 Vision] `{self.service_name}` 서비스 호출 준비 중...")

        # =====================================================================
        # [TODO: USER_FILL] 아래 ROS 2 Service 호출 스텁의 주석을 해제해 연결하세요.
        # =====================================================================
        # if not self.client.wait_for_service(timeout_sec=3.0):
        #     return VisionDetectResult(detected=False, message=f"{self.service_name} 서비스 미응답")
        #
        # req = DetectObject.Request()
        # req.target_color = target_color.value
        # res = await self.bridge.await_ros_future(self.client.call_async(req))
        #
        # if not res.detected:
        #     return VisionDetectResult(detected=False, color_label="NONE", message="물체 미감지")
        #
        # pose = Pose3D(
        #     x=res.pose.pose.position.x,
        #     y=res.pose.pose.position.y,
        #     z=res.pose.pose.position.z,
        #     frame_id=res.pose.header.frame_id or "camera_color_optical_frame",
        # )
        # return VisionDetectResult(
        #     detected=True,
        #     color_label=res.color_label,
        #     pose=pose,
        #     message="ROS2 Vision 감지 완료",
        # )

        raise NotImplementedError(
            f"[ROS2VisionAdapter] `{self.service_name}` 서비스 타입 연결이 필요합니다. "
            "adapters/ros2_adapters.py의 [TODO: USER_FILL] 구간을 채워주세요."
        )


# =============================================================================
# 2. Dobot 어댑터 — ROS 2 Action Client (`/dobot/pick_place`)
# =============================================================================
class ROS2DobotAdapter(DobotAdapter):
    """[TODO: USER_FILL] 김태수님 담당 — Dobot Magician Pick & Place Action 연동."""

    mode = "ros2"

    def __init__(self, bridge: ROS2BridgeManager) -> None:
        self.bridge = bridge
        self.action_name = settings.ros2_dobot_action
        self._active_goal_handle: Any = None
        # [TODO: USER_FILL] ActionClient 초기화 주석 해제:
        # self.action_client = ActionClient(bridge.node, DobotPickPlace, self.action_name)

    async def is_ready(self) -> bool:
        # [TODO: USER_FILL] return self.action_client.wait_for_server(timeout_sec=2.0)
        return True

    async def pick_and_place(
        self,
        job_id: str,
        pick_pose: Pose3D,
        place_pose: Pose3D,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        if on_feedback:
            await on_feedback(f"[ROS2 Dobot] `{self.action_name}` Action Goal 전송 준비 중...")

        # =====================================================================
        # [TODO: USER_FILL] 아래 ROS 2 Action 호출 스텁의 주석을 해제해 연결하세요.
        # =====================================================================
        # if not self.action_client.wait_for_server(timeout_sec=3.0):
        #     return StepActionResult(success=False, stage="DOBOT_PICK_PLACE", message="Dobot Action 서버 미응답")
        #
        # goal = DobotPickPlace.Goal()
        # goal.job_id = job_id
        # goal.pick_pose.header.frame_id = pick_pose.frame_id
        # goal.pick_pose.pose.position.x = pick_pose.x
        # goal.pick_pose.pose.position.y = pick_pose.y
        # goal.pick_pose.pose.position.z = pick_pose.z
        # goal.place_pose.header.frame_id = place_pose.frame_id
        # goal.place_pose.pose.position.x = place_pose.x
        # goal.place_pose.pose.position.y = place_pose.y
        # goal.place_pose.pose.position.z = place_pose.z
        #
        # loop = asyncio.get_running_loop()
        # def _fb_cb(fb_msg: Any) -> None:
        #     if on_feedback:
        #         asyncio.run_coroutine_threadsafe(on_feedback(f"[ROS2 Dobot] {fb_msg.feedback.phase}"), loop)
        #
        # goal_handle = await self.bridge.await_ros_future(
        #     self.action_client.send_goal_async(goal, feedback_callback=_fb_cb)
        # )
        # if not goal_handle.accepted:
        #     return StepActionResult(success=False, stage="DOBOT_PICK_PLACE", message="Dobot Goal 거절됨")
        #
        # self._active_goal_handle = goal_handle
        # wrapped = await self.bridge.await_ros_future(goal_handle.get_result_async())
        # self._active_goal_handle = None
        # return StepActionResult(
        #     success=bool(wrapped.result.success),
        #     stage="DOBOT_PICK_PLACE",
        #     message=wrapped.result.message,
        # )

        raise NotImplementedError(
            f"[ROS2DobotAdapter] `{self.action_name}` Action 타입 연결이 필요합니다. "
            "adapters/ros2_adapters.py의 [TODO: USER_FILL] 구간을 채워주세요."
        )

    async def emergency_stop(self) -> None:
        if self._active_goal_handle is not None:
            self._active_goal_handle.cancel_goal_async()
            self._active_goal_handle = None


# =============================================================================
# 3. Rail(컨베이어 벨트) 어댑터 — ROS 2 Action Client (`/rail/transfer`)
# =============================================================================
class ROS2RailAdapter(RailAdapter):
    """[TODO: USER_FILL] 김태수님 담당 — 컨베이어 벨트 이송 Action 연동."""

    mode = "ros2"

    def __init__(self, bridge: ROS2BridgeManager) -> None:
        self.bridge = bridge
        self.action_name = settings.ros2_rail_action
        self._active_goal_handle: Any = None
        # [TODO: USER_FILL]
        # self.action_client = ActionClient(bridge.node, RailTransfer, self.action_name)

    async def is_ready(self) -> bool:
        # [TODO: USER_FILL] return self.action_client.wait_for_server(timeout_sec=2.0)
        return True

    async def transfer(
        self,
        job_id: str,
        target_zone: str = "SOARM_SORT_ZONE",
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        if on_feedback:
            await on_feedback(f"[ROS2 Rail] `{self.action_name}` Action Goal 전송 준비 중...")

        # =====================================================================
        # [TODO: USER_FILL] 컨베이어 벨트 Action 호출 스텁
        # =====================================================================
        # goal = RailTransfer.Goal()
        # goal.job_id = job_id
        # goal.target_zone = target_zone
        # goal_handle = await self.bridge.await_ros_future(self.action_client.send_goal_async(goal))
        # if not goal_handle.accepted:
        #     return StepActionResult(success=False, stage="RAIL_TRANSFER", message="Rail Goal 거절됨")
        # self._active_goal_handle = goal_handle
        # wrapped = await self.bridge.await_ros_future(goal_handle.get_result_async())
        # self._active_goal_handle = None
        # return StepActionResult(
        #     success=bool(wrapped.result.success),
        #     stage="RAIL_TRANSFER",
        #     message=wrapped.result.message,
        # )

        raise NotImplementedError(
            f"[ROS2RailAdapter] `{self.action_name}` Action 타입 연결이 필요합니다. "
            "adapters/ros2_adapters.py의 [TODO: USER_FILL] 구간을 채워주세요."
        )

    async def emergency_stop(self) -> None:
        if self._active_goal_handle is not None:
            self._active_goal_handle.cancel_goal_async()
            self._active_goal_handle = None


# =============================================================================
# 4. SO-ARM 어댑터 — ROS 2 Action Client (`/soarm/sort`)
# =============================================================================
class ROS2SoArmAdapter(SoArmAdapter):
    """
    [TODO: TEAM_INTEGRATION] 손영훈님 담당 SO-ARM (ACT/Diffusion Policy) 추론 트리거.

    컨베이어 벨트 이송 완료 직후 중앙 서버가 이 메서드를 호출하여
    학습된 SO-ARM 노드의 추론/분류 Action을 트리거하고, 적재 완료 Result를 대기합니다.
    """

    mode = "ros2"

    def __init__(self, bridge: ROS2BridgeManager) -> None:
        self.bridge = bridge
        self.action_name = settings.ros2_soarm_action
        self._active_goal_handle: Any = None
        # [TODO: TEAM_INTEGRATION]
        # self.action_client = ActionClient(bridge.node, SoArmSort, self.action_name)

    async def is_ready(self) -> bool:
        # [TODO: TEAM_INTEGRATION] return self.action_client.wait_for_server(timeout_sec=2.0)
        return True

    async def trigger_sort(
        self,
        job_id: str,
        color_label: str,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        if on_feedback:
            await on_feedback(f"[ROS2 SO-ARM] `{self.action_name}` ACT/Diffusion 추론 트리거 전송 중...")

        # =====================================================================
        # [TODO: TEAM_INTEGRATION] SO-ARM 모방학습 Action 트리거 스텁
        # =====================================================================
        # goal = SoArmSort.Goal()
        # goal.job_id = job_id
        # goal.color_label = color_label  # 필요 시 색상 힌트 전달 (자체 카메라 판별 시 생략 가능)
        # goal_handle = await self.bridge.await_ros_future(self.action_client.send_goal_async(goal))
        # if not goal_handle.accepted:
        #     return StepActionResult(success=False, stage="SOARM_SORT", message="SO-ARM Goal 거절됨")
        # self._active_goal_handle = goal_handle
        # wrapped = await self.bridge.await_ros_future(goal_handle.get_result_async())
        # self._active_goal_handle = None
        # return StepActionResult(
        #     success=bool(wrapped.result.success and wrapped.result.loaded_verified),
        #     stage="SOARM_SORT",
        #     message=wrapped.result.message,
        # )

        raise NotImplementedError(
            f"[ROS2SoArmAdapter] `{self.action_name}` Action 타입 연결이 필요합니다. "
            "adapters/ros2_adapters.py의 [TODO: TEAM_INTEGRATION] 구간을 채워주세요."
        )

    async def emergency_stop(self) -> None:
        if self._active_goal_handle is not None:
            self._active_goal_handle.cancel_goal_async()
            self._active_goal_handle = None


# =============================================================================
# 5. TurtleBot3 어댑터 — ROS 2 Action Client (`/turtlebot/deliver`)
# =============================================================================
class ROS2TurtleBotAdapter(TurtleBotAdapter):
    """[TODO: TEAM_INTEGRATION] 손영훈님 담당 TurtleBot3 자율주행 복귀 (Nav2 래퍼)."""

    mode = "ros2"

    def __init__(self, bridge: ROS2BridgeManager) -> None:
        self.bridge = bridge
        self.action_name = settings.ros2_turtlebot_action
        self._active_goal_handle: Any = None
        # [TODO: TEAM_INTEGRATION]
        # self.action_client = ActionClient(bridge.node, TurtleBotDeliver, self.action_name)

    async def is_ready(self) -> bool:
        # [TODO: TEAM_INTEGRATION] return self.action_client.wait_for_server(timeout_sec=2.0)
        return True

    async def deliver(
        self,
        job_id: str,
        goal_pose: Pose3D,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        if on_feedback:
            await on_feedback(f"[ROS2 TurtleBot] `{self.action_name}` 자율주행 복귀 Goal 전송 중...")

        # =====================================================================
        # [TODO: TEAM_INTEGRATION] TurtleBot3 복귀 Action 호출 스텁 (Nav2 NavigateToPose 래퍼)
        # =====================================================================
        # goal = TurtleBotDeliver.Goal()
        # goal.job_id = job_id
        # goal.target_pose.header.frame_id = goal_pose.frame_id
        # goal.target_pose.pose.position.x = goal_pose.x
        # goal.target_pose.pose.position.y = goal_pose.y
        # goal_handle = await self.bridge.await_ros_future(self.action_client.send_goal_async(goal))
        # if not goal_handle.accepted:
        #     return StepActionResult(success=False, stage="TURTLEBOT_DELIVERY", message="TurtleBot Goal 거절됨")
        # self._active_goal_handle = goal_handle
        # wrapped = await self.bridge.await_ros_future(goal_handle.get_result_async())
        # self._active_goal_handle = None
        # return StepActionResult(
        #     success=bool(wrapped.result.success),
        #     stage="TURTLEBOT_DELIVERY",
        #     message=wrapped.result.message,
        # )

        raise NotImplementedError(
            f"[ROS2TurtleBotAdapter] `{self.action_name}` Action 타입 연결이 필요합니다. "
            "adapters/ros2_adapters.py의 [TODO: TEAM_INTEGRATION] 구간을 채워주세요."
        )

    async def emergency_stop(self) -> None:
        if self._active_goal_handle is not None:
            self._active_goal_handle.cancel_goal_async()
            self._active_goal_handle = None
