#!/usr/bin/env python3
"""
하위 장비(컨베이어 레일 / SO-ARM / TurtleBot3) 실기기 연동 전
ROS 2 Action 전체 파이프라인(`ADAPTER_MODE=ros2`)을 엔드투엔드로 검증하기 위한
통합 더미(Mock) Action 서버 노드.

제공 Action:
  - `/rail/transfer`      (`logistics_interfaces/action/RailTransfer`)
  - `/soarm/sort`         (`logistics_interfaces/action/SoArmSort`)
  - `/turtlebot/deliver`  (`logistics_interfaces/action/TurtleBotDeliver`)

실행 예시 (Ubuntu ROS 2 Humble 워크스페이스 소싱 후):
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  python3 scripts/mock_ros2_downstream_nodes.py --step-sec 1.5
"""

from __future__ import annotations

import argparse
import time
from typing import Any

import rclpy
from logistics_interfaces.action import RailTransfer, SoArmSort, TurtleBotDeliver
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


class MockDownstreamActionNode(Node):
    def __init__(self, step_sec: float = 1.2) -> None:
        super().__init__("mock_downstream_action_servers")
        self.step_sec = max(0.1, float(step_sec))
        cb_group = ReentrantCallbackGroup()

        self._rail_srv = ActionServer(
            self,
            RailTransfer,
            "/rail/transfer",
            execute_callback=self._exec_rail,
            goal_callback=self._accept_goal,
            cancel_callback=self._accept_cancel,
            callback_group=cb_group,
        )
        self._soarm_srv = ActionServer(
            self,
            SoArmSort,
            "/soarm/sort",
            execute_callback=self._exec_soarm,
            goal_callback=self._accept_goal,
            cancel_callback=self._accept_cancel,
            callback_group=cb_group,
        )
        self._tb_srv = ActionServer(
            self,
            TurtleBotDeliver,
            "/turtlebot/deliver",
            execute_callback=self._exec_turtlebot,
            goal_callback=self._accept_goal,
            cancel_callback=self._accept_cancel,
            callback_group=cb_group,
        )
        self.get_logger().info(
            "하위 장비 Mock ROS 2 Action 서버 준비 완료: "
            "[/rail/transfer, /soarm/sort, /turtlebot/deliver] "
            f"(step_sec={self.step_sec:.2f}s)"
        )

    def _accept_goal(self, _goal_req: Any) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _accept_cancel(self, _goal_handle: Any) -> CancelResponse:
        self.get_logger().warn("Action 취소 요청 수신 -> 즉시 중단")
        return CancelResponse.ACCEPT

    def _sleep_cancelable(self, goal_handle: Any, duration_sec: float) -> bool:
        """취소 요청을 감시하며 대기. 취소되면 True 반환."""
        deadline = time.monotonic() + duration_sec
        while time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                return True
            time.sleep(0.05)
        return goal_handle.is_cancel_requested

    def _exec_rail(self, goal_handle: Any) -> Any:
        req = goal_handle.request
        fb = RailTransfer.Feedback()
        res = RailTransfer.Result()
        phases = [("STARTING", 0.25), ("TRANSFERRING", 0.65), ("STOPPING", 1.0)]
        for phase, prog in phases:
            if self._sleep_cancelable(goal_handle, self.step_sec / len(phases)):
                goal_handle.canceled()
                res.success = False
                res.arrived_at_end = False
                res.message = "[Mock ROS2 Rail] 취소 요청으로 이송 중단"
                return res
            fb.phase = phase
            fb.progress = float(prog)
            goal_handle.publish_feedback(fb)

        goal_handle.succeed()
        res.success = True
        res.arrived_at_end = True
        res.message = f"[Mock ROS2 Rail] {req.target_zone} 이송 완료 (job={req.job_id})"
        self.get_logger().info(res.message)
        return res

    def _exec_soarm(self, goal_handle: Any) -> Any:
        req = goal_handle.request
        fb = SoArmSort.Feedback()
        res = SoArmSort.Result()
        slot = "SLOT_A_RED" if (req.color_label or "").upper() == "RED" else "SLOT_B_BLUE"
        phases = [("OBSERVING", 0.2), ("INFERRING_POLICY", 0.5), ("GRASPING", 0.75), ("VERIFYING", 1.0)]
        for phase, prog in phases:
            if self._sleep_cancelable(goal_handle, self.step_sec / len(phases)):
                goal_handle.canceled()
                res.success = False
                res.loaded_verified = False
                res.sorted_slot = ""
                res.message = "[Mock ROS2 SO-ARM] 취소 요청으로 분류 중단"
                return res
            fb.phase = phase
            fb.progress = float(prog)
            goal_handle.publish_feedback(fb)

        goal_handle.succeed()
        res.success = True
        res.loaded_verified = True
        res.sorted_slot = slot
        res.message = f"[Mock ROS2 SO-ARM] {req.color_label} -> {slot} 적재 검증 완료"
        self.get_logger().info(res.message)
        return res

    def _exec_turtlebot(self, goal_handle: Any) -> Any:
        req = goal_handle.request
        fb = TurtleBotDeliver.Feedback()
        res = TurtleBotDeliver.Result()
        steps = [("CHECKING_LOAD", 1.2), ("NAVIGATING", 0.5), ("DOCKING", 0.05)]
        for phase, rem in steps:
            if self._sleep_cancelable(goal_handle, self.step_sec / len(steps)):
                goal_handle.canceled()
                res.success = False
                res.distance_remaining_m = float(rem)
                res.message = "[Mock ROS2 TurtleBot] 취소 요청으로 주행 중단"
                return res
            fb.phase = phase
            fb.distance_remaining_m = float(rem)
            goal_handle.publish_feedback(fb)

        goal_handle.succeed()
        res.success = True
        res.distance_remaining_m = 0.02
        p = req.target_pose.pose.position
        res.message = f"[Mock ROS2 TurtleBot] 목표 ({p.x:.2f}, {p.y:.2f}) 복귀 완료"
        self.get_logger().info(res.message)
        return res


def main() -> None:
    parser = argparse.ArgumentParser(description="하위 장비 Mock ROS 2 Action 서버 (Rail/SO-ARM/TurtleBot)")
    parser.add_argument("--step-sec", type=float, default=1.2, help="각 Action 단계별 모의 소요 시간(초)")
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = MockDownstreamActionNode(step_sec=args.step_sec)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
