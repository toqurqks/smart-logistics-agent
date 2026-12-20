"""
설정에 따라 Mock 어댑터 또는 ROS 2 어댑터를 생성하는 팩토리 모듈.

장비별로 개별 모드 지정이 가능하므로, 예를 들어:
  VISION_MODE=ros2 DOBOT_MODE=ros2 RAIL_MODE=mock SOARM_MODE=mock
처럼 실제 장비가 준비되는 순서대로 하나씩 점진적으로 전환할 수 있습니다.
"""

from __future__ import annotations

from adapters.base import AdapterBundle
from adapters.mock_adapters import (
    MockDobotAdapter,
    MockRailAdapter,
    MockRuntimeState,
    MockSoArmAdapter,
    MockTurtleBotAdapter,
    MockVisionAdapter,
)
from adapters.ros2_adapters import (
    ROS2BridgeManager,
    ROS2DobotAdapter,
    ROS2RailAdapter,
    ROS2SoArmAdapter,
    ROS2TurtleBotAdapter,
    ROS2VisionAdapter,
)
from config import ServerConfig
from models.schemas import MockSimulationConfig


def create_adapter_bundle(
    cfg: ServerConfig,
    mock_runtime: MockRuntimeState | None = None,
) -> tuple[AdapterBundle, MockRuntimeState]:
    runtime = mock_runtime or MockRuntimeState(config=MockSimulationConfig())

    modes = {
        "vision": cfg.mode_for("vision"),
        "dobot": cfg.mode_for("dobot"),
        "rail": cfg.mode_for("rail"),
        "soarm": cfg.mode_for("soarm"),
        "turtlebot": cfg.mode_for("turtlebot"),
    }

    bridge: ROS2BridgeManager | None = None
    shutdown_hooks = []
    if "ros2" in modes.values():
        bridge = ROS2BridgeManager(node_name=cfg.ros2_node_name)
        shutdown_hooks.append(bridge.shutdown)

    vision = ROS2VisionAdapter(bridge) if modes["vision"] == "ros2" else MockVisionAdapter(runtime)  # type: ignore[arg-type]
    dobot = ROS2DobotAdapter(bridge) if modes["dobot"] == "ros2" else MockDobotAdapter(runtime)  # type: ignore[arg-type]
    rail = ROS2RailAdapter(bridge) if modes["rail"] == "ros2" else MockRailAdapter(runtime)  # type: ignore[arg-type]
    soarm = ROS2SoArmAdapter(bridge) if modes["soarm"] == "ros2" else MockSoArmAdapter(runtime)  # type: ignore[arg-type]
    turtlebot = (
        ROS2TurtleBotAdapter(bridge) if modes["turtlebot"] == "ros2" else MockTurtleBotAdapter(runtime)  # type: ignore[arg-type]
    )

    bundle = AdapterBundle(
        vision=vision,
        dobot=dobot,
        rail=rail,
        soarm=soarm,
        turtlebot=turtlebot,
        shutdown_hooks=shutdown_hooks,
    )
    return bundle, runtime
