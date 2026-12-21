"""
ROS 2 Humble Dobot Magician Action 서버 노드 (`logistics_dobot / dobot_action_server`).

제공 인터페이스:
  - Action  : `/dobot/pick_place` (`logistics_interfaces/action/DobotPickPlace`)
  - Topic   : `/dobot/pose` (`geometry_msgs/msg/PoseStamped`, `frame_id="dobot_base_frame"`, mm->m)
  - Services:
      - `/dobot/home` (`std_srvs/srv/Trigger`)
      - `/dobot/suction` (`std_srvs/srv/SetBool`)
      - `/dobot/emergency_stop` (`std_srvs/srv/Trigger`)

특징:
  - 흡착컵 끝단 반경 오프셋(`59.7mm`) 자동 보정
  - 모션 전 알람 해제 + 수직 선상승(`MoveL`) -> 바구니 상공 이동(`MoveJ`) -> Z축 수직 파지(`MoveL`)
  - `mock_mode:=true` 지원 (하드웨어 미연결/충전 중 통신 스모크 테스트용)
"""

from __future__ import annotations

import math
import threading
import time
from typing import Any

import rclpy
from geometry_msgs.msg import PoseStamped
from logistics_interfaces.action import DobotPickPlace
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

from logistics_dobot.dobot_driver import DobotMagicianDriver, DobotPose, PTPMode


def _yaw_deg_from_quat(q: Any) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


class LogisticsDobotActionServer(Node):
    def __init__(self) -> None:
        super().__init__("logistics_dobot_node")

        self.declare_parameter("action_name", "/dobot/pick_place")
        self.declare_parameter("pose_topic", "/dobot/pose")
        self.declare_parameter("port", "")
        self.declare_parameter("velocity_ratio", 40.0)
        self.declare_parameter("tool_type", "suction")
        self.declare_parameter("tool_radial_offset_mm", 59.7)
        self.declare_parameter("approach_height_mm", 85.0)
        self.declare_parameter("z_max_mm", 175.0)
        self.declare_parameter("mock_mode", False)

        self.mock_mode = bool(self.get_parameter("mock_mode").value)
        self.tool_type = str(self.get_parameter("tool_type").value).lower()
        self.approach_height_mm = float(self.get_parameter("approach_height_mm").value)
        self.z_max_mm = float(self.get_parameter("z_max_mm").value)

        self._lock = threading.Lock()
        self._goal_busy_lock = threading.Lock()
        self._goal_active = False
        self._cancel_requested = threading.Event()
        self._mock_pose = DobotPose(
            x_mm=180.0,
            y_mm=0.0,
            z_mm=120.0,
            r_deg=0.0,
            j1_deg=0.0,
            j2_deg=0.0,
            j3_deg=0.0,
            j4_deg=0.0,
        )
        self._mock_suction = False

        self.driver: DobotMagicianDriver | None = None
        if self.mock_mode:
            self.get_logger().info("Dobot Action 서버를 MOCK 모드로 시작합니다 (실제 로봇 미이동).")
        else:
            port = str(self.get_parameter("port").value).strip() or None
            vel = float(self.get_parameter("velocity_ratio").value)
            offset_mm = float(self.get_parameter("tool_radial_offset_mm").value)
            self.driver = DobotMagicianDriver(
                port=port,
                velocity_ratio=vel,
                acceleration_ratio=vel,
                tool_radial_offset_mm=offset_mm,
            )
            connected_port = self.driver.connect()
            self.get_logger().info(f"Dobot Magician 연결 완료: {connected_port} (tip offset={offset_mm}mm)")

        cb_group = ReentrantCallbackGroup()

        action_name = str(self.get_parameter("action_name").value)
        self._action_server = ActionServer(
            self,
            DobotPickPlace,
            action_name,
            execute_callback=self._execute_pick_place,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=cb_group,
        )

        pose_topic = str(self.get_parameter("pose_topic").value)
        self._pose_pub = self.create_publisher(PoseStamped, pose_topic, 5)
        self._pose_timer = self.create_timer(0.5, self._publish_pose, callback_group=cb_group)

        self._home_srv = self.create_service(Trigger, "/dobot/home", self._handle_home, callback_group=cb_group)
        self._suction_srv = self.create_service(SetBool, "/dobot/suction", self._handle_suction, callback_group=cb_group)
        self._estop_srv = self.create_service(
            Trigger, "/dobot/emergency_stop", self._handle_estop, callback_group=cb_group
        )

        self.get_logger().info(
            f"Dobot 인터페이스 준비 완료: action={action_name}, pose={pose_topic}, "
            "services=[/dobot/home, /dobot/suction, /dobot/emergency_stop]"
        )

    def _goal_callback(self, _goal_request: Any) -> GoalResponse:
        with self._goal_busy_lock:
            if self._goal_active:
                self.get_logger().warn("이미 실행 중인 Dobot Action이 있어 중복 Goal을 거절합니다.")
                return GoalResponse.REJECT
            self._goal_active = True
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle: Any) -> CancelResponse:
        self.get_logger().warn("Dobot Action 취소 요청 수신 -> emergency_stop 실행")
        self._cancel_requested.set()
        if not self.mock_mode and self.driver is not None:
            self.driver.emergency_stop()
        return CancelResponse.ACCEPT

    def _get_current_pose(self) -> DobotPose:
        if self.mock_mode or self.driver is None:
            return self._mock_pose
        return self.driver.get_pose(as_tip=True)

    def _publish_pose(self) -> None:
        try:
            pose = self._get_current_pose()
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "dobot_base_frame"
            msg.pose.position.x = float(pose.x_mm) / 1000.0
            msg.pose.position.y = float(pose.y_mm) / 1000.0
            msg.pose.position.z = float(pose.z_mm) / 1000.0
            half_r = math.radians(pose.r_deg) * 0.5
            msg.pose.orientation.x = 0.0
            msg.pose.orientation.y = 0.0
            msg.pose.orientation.z = math.sin(half_r)
            msg.pose.orientation.w = math.cos(half_r)
            self._pose_pub.publish(msg)
        except Exception as exc:
            self.get_logger().debug(f"/dobot/pose 발행 건너뜀: {exc}")

    def _move(self, mode: PTPMode, x_mm: float, y_mm: float, z_mm: float, r_deg: float) -> None:
        if self._cancel_requested.is_set():
            raise InterruptedError("Action 취소로 모션 중단")
        if self.mock_mode or self.driver is None:
            time.sleep(0.08)
            self._mock_pose = DobotPose(
                x_mm=x_mm,
                y_mm=y_mm,
                z_mm=z_mm,
                r_deg=r_deg,
                j1_deg=0.0,
                j2_deg=0.0,
                j3_deg=0.0,
                j4_deg=0.0,
            )
            return
        self.driver.move_ptp(mode, x_mm, y_mm, z_mm, r_deg, wait=True)

    def _set_tool(self, active: bool) -> None:
        if self._cancel_requested.is_set():
            raise InterruptedError("Action 취소로 툴 제어 중단")
        if self.mock_mode or self.driver is None:
            time.sleep(0.05)
            self._mock_suction = active
            return
        if self.tool_type == "gripper":
            self.driver.set_gripper(enable=True, grip=active, queued=True, wait_ms=350, wait=True)
            if not active:
                self.driver.set_gripper(enable=False, grip=False, queued=True, wait_ms=100, wait=True)
        else:
            if active:
                self.driver.set_suction_cup(enable=True, suck=True, queued=True, wait_ms=400, wait=True)
            else:
                self.driver.set_suction_cup(enable=False, suck=False, queued=True, wait_ms=300, wait=True)

    def _execute_pick_place(self, goal_handle: Any) -> Any:
        goal = goal_handle.request
        result = DobotPickPlace.Result()
        fb = DobotPickPlace.Feedback()

        pick_x = float(goal.pick_pose.pose.position.x) * 1000.0
        pick_y = float(goal.pick_pose.pose.position.y) * 1000.0
        pick_z = float(goal.pick_pose.pose.position.z) * 1000.0
        pick_r = _yaw_deg_from_quat(goal.pick_pose.pose.orientation)

        place_x = float(goal.place_pose.pose.position.x) * 1000.0
        place_y = float(goal.place_pose.pose.position.y) * 1000.0
        place_z = float(goal.place_pose.pose.position.z) * 1000.0
        place_r = _yaw_deg_from_quat(goal.place_pose.pose.orientation)

        # 런타임 파라미터 변경(`ros2 param set`)을 즉시 반영
        approach_height_mm = float(self.get_parameter("approach_height_mm").value)
        z_max_mm = float(self.get_parameter("z_max_mm").value)

        pick_above_z = min(pick_z + approach_height_mm, z_max_mm)
        place_above_z = min(place_z + approach_height_mm, z_max_mm)

        # job_id 접두사로 안전 단계 실행 모드 구분 (DobotPickPlace.action 스키마 호환 유지)
        raw_job_id = str(getattr(goal, "job_id", "") or "")
        if raw_job_id.startswith("hover_only:"):
            exec_mode = "hover_only"
        elif raw_job_id.startswith("pick_only:"):
            exec_mode = "pick_only"
        else:
            exec_mode = "pick_and_place"

        def _pub_fb(phase: str, progress: float) -> None:
            fb.phase = phase
            fb.progress = float(progress)
            goal_handle.publish_feedback(fb)

        try:
            with self._lock:
                self._cancel_requested.clear()
                try:
                    if not self.mock_mode and self.driver is not None:
                        self.driver.clear_alarms()

                    # 안전 선상승 (바구니 테두리 회피)
                    cur = self._get_current_pose()
                    if cur.z_mm < pick_above_z - 3.0:
                        _pub_fb("PRE_LIFT", 0.08)
                        self._move(PTPMode.MOVL_XYZ, cur.x_mm, cur.y_mm, pick_above_z, cur.r_deg)

                    _pub_fb("APPROACH_PICK", 0.2 if exec_mode == "pick_and_place" else 0.45)
                    self._move(PTPMode.MOVJ_XYZ, pick_x, pick_y, pick_above_z, pick_r)

                    _pub_fb("DESCEND_PICK", 0.35 if exec_mode == "pick_and_place" else (1.0 if exec_mode == "hover_only" else 0.65))
                    self._move(PTPMode.MOVL_XYZ, pick_x, pick_y, pick_z, pick_r)

                    if exec_mode == "hover_only":
                        goal_handle.succeed()
                        result.success = True
                        result.message = (
                            f"[Dobot {'MOCK' if self.mock_mode else 'Magician'}] "
                            f"Hover 위치확인 완료 ({pick_x:.1f},{pick_y:.1f},{pick_z:.1f}) mm (흡착 OFF)"
                        )
                        self.get_logger().info(result.message)
                        return result

                    _pub_fb("GRASPING", 0.48 if exec_mode == "pick_and_place" else 0.80)
                    self._set_tool(True)

                    _pub_fb("RETRACT_PICK", 0.60 if exec_mode == "pick_and_place" else 1.0)
                    self._move(PTPMode.MOVL_XYZ, pick_x, pick_y, pick_above_z, pick_r)

                    if exec_mode == "pick_only":
                        goal_handle.succeed()
                        result.success = True
                        result.message = (
                            f"[Dobot {'MOCK' if self.mock_mode else 'Magician'}] "
                            f"Pick-only 파지·상승 완료 ({pick_x:.1f},{pick_y:.1f},{pick_z:.1f}) mm"
                        )
                        self.get_logger().info(result.message)
                        return result

                    _pub_fb("APPROACH_PLACE", 0.72)
                    self._move(PTPMode.MOVJ_XYZ, place_x, place_y, place_above_z, place_r)

                    _pub_fb("DESCEND_PLACE", 0.84)
                    self._move(PTPMode.MOVL_XYZ, place_x, place_y, place_z, place_r)

                    _pub_fb("RELEASING", 0.92)
                    self._set_tool(False)

                    _pub_fb("RETRACT_PLACE", 1.0)
                    self._move(PTPMode.MOVL_XYZ, place_x, place_y, place_above_z, place_r)

                    goal_handle.succeed()
                    result.success = True
                    result.message = (
                        f"[Dobot {'MOCK' if self.mock_mode else 'Magician'}] "
                        f"Pick({pick_x:.1f},{pick_y:.1f},{pick_z:.1f}) -> "
                        f"Place({place_x:.1f},{place_y:.1f},{place_z:.1f}) mm 완료"
                    )
                    self.get_logger().info(result.message)
                    return result
                except InterruptedError as exc:
                    goal_handle.canceled()
                    result.success = False
                    result.message = str(exc)
                    return result
                except Exception as exc:
                    goal_handle.abort()
                    result.success = False
                    result.message = f"Dobot 실행 오류: {exc}"
                    self.get_logger().error(result.message)
                    return result
        finally:
            with self._goal_busy_lock:
                self._goal_active = False

    def _handle_home(self, _req: Any, res: Any) -> Any:
        try:
            with self._lock:
                self._cancel_requested.clear()
                if self.mock_mode or self.driver is None:
                    self._mock_pose = DobotPose(200.0, 0.0, 120.0, 0.0, 0.0, 0.0, 0.0, 0.0)
                    res.success = True
                    res.message = "[Dobot MOCK] 홈 복귀 완료"
                else:
                    self.driver.home(wait=True, timeout_sec=35.0)
                    res.success = True
                    res.message = "Dobot Magician 홈 복귀 완료"
        except Exception as exc:
            res.success = False
            res.message = f"Dobot 홈 복귀 실패: {exc}"
        return res

    def _handle_suction(self, req: Any, res: Any) -> Any:
        try:
            with self._lock:
                self._cancel_requested.clear()
                self._set_tool(bool(req.data))
            res.success = True
            res.message = f"Dobot 흡착 {'ON' if req.data else 'OFF'} 완료"
        except Exception as exc:
            res.success = False
            res.message = f"Dobot 흡착 제어 실패: {exc}"
        return res

    def _handle_estop(self, _req: Any, res: Any) -> Any:
        self._cancel_requested.set()
        if not self.mock_mode and self.driver is not None:
            self.driver.emergency_stop()
        res.success = True
        res.message = "Dobot 비상 정지 전송 완료"
        return res

    def destroy_node(self) -> bool:
        if self.driver is not None:
            self.driver.close()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LogisticsDobotActionServer()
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
