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
  - 모션 전 알람 해제 + `MoveL`(고도 상승) -> `MoveL`(수평 상공 이동, 알람 시 `MoveJ` 자동 폴백) -> `MoveL`(수직 하강/파지)
  - 고정 컨베이어 벨트 위치 적재 시에도 동일하게 `MoveL -> MoveL -> MoveL` 수행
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

try:
    from dobot_msgs.srv import SuctionCupControl

    DOBOT_MSGS_AVAILABLE = True
except ImportError:
    SuctionCupControl = Any  # type: ignore[misc, assignment]
    DOBOT_MSGS_AVAILABLE = False

from logistics_dobot.dobot_driver import (
    VALID_MOVEC_FALLBACK_POLICIES,
    DobotMagicianDriver,
    DobotPose,
    PTPMode,
    compute_arc_cir_point,
    compute_reachable_safe_z_mm,
)


def _yaw_deg_from_quat(q: Any) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


def parse_execution_mode(job_id: str) -> str:
    """Action Goal의 `job_id` 프리픽스로 실행 모드(`hover_only`, `pick_only`, `pick_and_place`)를 판별합니다."""
    raw = (job_id or "").strip().lower()
    if raw.startswith("mode:hover_only"):
        return "hover_only"
    if raw.startswith("mode:pick_only"):
        return "pick_only"
    return "pick_and_place"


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
        self.declare_parameter("movec_fallback_policy", "movej")
        self.declare_parameter("external_suction_service", "")
        self.declare_parameter("mock_mode", False)

        self.mock_mode = bool(self.get_parameter("mock_mode").value)
        self.tool_type = str(self.get_parameter("tool_type").value).lower()
        self.approach_height_mm = float(self.get_parameter("approach_height_mm").value)
        self.z_max_mm = float(self.get_parameter("z_max_mm").value)
        policy = str(self.get_parameter("movec_fallback_policy").value).strip().lower()
        if policy not in VALID_MOVEC_FALLBACK_POLICIES:
            raise ValueError(
                f"지원하지 않는 movec_fallback_policy 파라미터: {policy} "
                f"(허용값: {VALID_MOVEC_FALLBACK_POLICIES})"
            )
        self.movec_fallback_policy = policy

        self._lock = threading.Lock()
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
                movec_fallback_policy=self.movec_fallback_policy,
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

        self._ext_suction_service_name = str(self.get_parameter("external_suction_service").value).strip()
        self._ext_suction_client: Any = None
        self._dobot_suction_compat_srv: Any = None
        if DOBOT_MSGS_AVAILABLE:
            if self._ext_suction_service_name:
                self._ext_suction_client = self.create_client(
                    SuctionCupControl,
                    self._ext_suction_service_name,
                    callback_group=cb_group,
                )
                self.get_logger().info(
                    f"외부 Dobot 흡착 서비스 연동 활성화: {self._ext_suction_service_name}"
                )
            else:
                self._dobot_suction_compat_srv = self.create_service(
                    SuctionCupControl,
                    "dobot_suction_cup_service",
                    self._handle_suction_compat,
                    callback_group=cb_group,
                )
                self.get_logger().info(
                    "호환 흡착 서비스 등록 완료: /dobot_suction_cup_service (dobot_msgs/srv/SuctionCupControl)"
                )

        self.get_logger().info(
            f"Dobot 인터페이스 준비 완료: action={action_name}, pose={pose_topic}, "
            "services=[/dobot/home, /dobot/suction, /dobot/emergency_stop]"
        )

    def _goal_callback(self, _goal_request: Any) -> GoalResponse:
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
        self.driver.move_ptp(mode, x_mm, y_mm, z_mm, r_deg, wait=True, check_alarms=True)

    def _move_c(
        self,
        to_x_mm: float,
        to_y_mm: float,
        to_z_mm: float,
        to_r_deg: float,
        *,
        start_pose: DobotPose | None = None,
        on_fallback: Any = None,
    ) -> None:
        if self._cancel_requested.is_set():
            raise InterruptedError("Action 취소로 모션 중단")
        sp = start_pose or self._get_current_pose()
        cir = compute_arc_cir_point(
            sp.x_mm,
            sp.y_mm,
            to_x_mm,
            to_y_mm,
            to_z_mm,
            sp.r_deg,
            to_r_deg,
        )
        if self.mock_mode or self.driver is None:
            time.sleep(0.08)
            self._mock_pose = DobotPose(
                x_mm=to_x_mm,
                y_mm=to_y_mm,
                z_mm=to_z_mm,
                r_deg=to_r_deg,
                j1_deg=0.0,
                j2_deg=0.0,
                j3_deg=0.0,
                j4_deg=0.0,
            )
            return
        self.driver.move_c(
            to_x_mm,
            to_y_mm,
            to_z_mm,
            to_r_deg,
            cir_point=cir,
            start_pose=sp,
            wait=True,
            fallback_policy=self.movec_fallback_policy,
            on_fallback=on_fallback,
        )

    def _move_l_safe(
        self,
        to_x_mm: float,
        to_y_mm: float,
        to_z_mm: float,
        to_r_deg: float,
        *,
        start_pose: DobotPose | None = None,
        on_fallback: Any = None,
    ) -> None:
        if self._cancel_requested.is_set():
            raise InterruptedError("Action 취소로 모션 중단")
        if self.mock_mode or self.driver is None:
            time.sleep(0.08)
            self._mock_pose = DobotPose(
                x_mm=to_x_mm,
                y_mm=to_y_mm,
                z_mm=to_z_mm,
                r_deg=to_r_deg,
                j1_deg=0.0,
                j2_deg=0.0,
                j3_deg=0.0,
                j4_deg=0.0,
            )
            return
        self.driver.move_l_safe(
            to_x_mm,
            to_y_mm,
            to_z_mm,
            to_r_deg,
            start_pose=start_pose,
            wait=True,
            fallback_policy=self.movec_fallback_policy,
            on_fallback=on_fallback,
        )

    def _set_tool(self, active: bool) -> str:
        if self._cancel_requested.is_set():
            raise InterruptedError("Action 취소로 툴 제어 중단")
        if self.mock_mode or self.driver is None:
            time.sleep(0.05)
            self._mock_suction = active
            return f"enable={active}, suck={active} (mock)"
        if self._ext_suction_client is not None and self.tool_type != "gripper":
            if not self._ext_suction_client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError(
                    f"외부 흡착 서비스({self._ext_suction_service_name})가 응답하지 않습니다."
                )
            req = SuctionCupControl.Request()
            req.enable_suction = bool(active)
            fut = self._ext_suction_client.call_async(req)
            deadline = time.monotonic() + 3.0
            while not fut.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            if not fut.done():
                raise TimeoutError(f"외부 흡착 서비스({self._ext_suction_service_name}) 호출 타임아웃")
            ext_res = fut.result()
            if not getattr(ext_res, "success", True):
                raise RuntimeError(getattr(ext_res, "message", "외부 흡착 서비스 실패"))
            return f"external({self._ext_suction_service_name}): {getattr(ext_res, 'message', 'ok')}"

        try:
            self.driver.clear_alarms()
        except Exception:
            pass
        if self.tool_type == "gripper":
            self.driver.set_gripper(enable=True, grip=active, queued=False, wait_ms=350, wait=False)
            if not active:
                self.driver.set_gripper(enable=False, grip=False, queued=False, wait_ms=100, wait=False)
            return f"gripper={active}"

        # magician_ros2 suction_cup_server.py 와 동일한 즉시 실행 패턴 (ON: True/True, OFF: False/False, 500ms 대기)
        if active:
            self.driver.set_suction_cup(enable=True, suck=True, queued=False, wait_ms=500, wait=False)
        else:
            self.driver.set_suction_cup(enable=False, suck=False, queued=False, wait_ms=500, wait=False)

        try:
            en, sk = self.driver.get_suction_cup_state()
            status = f"enable={en}, suck={sk}"
            self.get_logger().info(f"[Suction] 펌웨어 응답 상태: {status}")
            return status
        except Exception as exc:
            self.get_logger().warn(f"[Suction] 펌웨어 상태 확인 실패: {exc}")
            return f"상태 확인 실패({exc})"

    def _execute_pick_place(self, goal_handle: Any) -> Any:
        goal = goal_handle.request
        result = DobotPickPlace.Result()
        fb = DobotPickPlace.Feedback()
        exec_mode = parse_execution_mode(getattr(goal, "job_id", ""))
        label = "MOCK" if self.mock_mode else "Magician"

        pick_x = float(goal.pick_pose.pose.position.x) * 1000.0
        pick_y = float(goal.pick_pose.pose.position.y) * 1000.0
        pick_z = float(goal.pick_pose.pose.position.z) * 1000.0
        pick_r = _yaw_deg_from_quat(goal.pick_pose.pose.orientation)

        place_x = float(goal.place_pose.pose.position.x) * 1000.0
        place_y = float(goal.place_pose.pose.position.y) * 1000.0
        place_z = float(goal.place_pose.pose.position.z) * 1000.0
        place_r = _yaw_deg_from_quat(goal.place_pose.pose.orientation)

        pick_above_z = min(pick_z + self.approach_height_mm, self.z_max_mm)
        place_above_z = min(place_z + self.approach_height_mm, self.z_max_mm)

        def _pub_fb(phase: str, progress: float) -> None:
            fb.phase = phase
            fb.progress = float(progress)
            goal_handle.publish_feedback(fb)

        def _on_transit_fallback(progress: float):
            def _cb(msg: str) -> None:
                self.get_logger().warn(msg)
                _pub_fb("MOVEL_FALLBACK_MOVEJ", progress)
            return _cb

        self._cancel_requested.clear()
        with self._lock:
            try:
                if not self.mock_mode and self.driver is not None:
                    self.driver.clear_alarms()

                # 1. Pick 시퀀스: MoveL(안전고도 상승) -> MoveL/MoveJ(블록 상공 이동) -> MoveL(하강) -> 흡착 ON
                cur = self._get_current_pose()
                offset_mm = (
                    self.driver.effective_radial_offset_mm
                    if self.driver is not None
                    else float(self.get_parameter("tool_radial_offset_mm").value)
                )
                cur_r_tip = math.hypot(cur.x_mm, cur.y_mm)
                need_inner_extend = cur_r_tip < 205.0
                if need_inner_extend:
                    if cur_r_tip > 1e-3:
                        scale = 215.0 / cur_r_tip
                        lift_x, lift_y = cur.x_mm * scale, cur.y_mm * scale
                    else:
                        lift_x, lift_y = 215.0, 0.0
                else:
                    lift_x, lift_y = cur.x_mm, cur.y_mm

                min_clear_z = min(pick_z + 40.0, pick_above_z)
                raw_pick_safe_z = min(max(cur.z_mm, pick_above_z), self.z_max_mm)
                pick_safe_z, pick_z_capped = compute_reachable_safe_z_mm(
                    pick_x,
                    pick_y,
                    raw_pick_safe_z,
                    min_z_mm=min_clear_z,
                    radial_offset_mm=offset_mm,
                )
                pick_safe_z, cur_z_capped = compute_reachable_safe_z_mm(
                    lift_x,
                    lift_y,
                    pick_safe_z,
                    min_z_mm=min_clear_z,
                    radial_offset_mm=offset_mm,
                )
                if pick_z_capped or cur_z_capped:
                    self.get_logger().warn(
                        f"Pick 상부 도달 한계 보호: 안전 고도 Z {raw_pick_safe_z:.1f}mm -> {pick_safe_z:.1f}mm 로 제한"
                    )

                raw_place_safe_z = min(max(pick_above_z, place_above_z), self.z_max_mm)
                place_safe_z, place_z_capped = compute_reachable_safe_z_mm(
                    place_x,
                    place_y,
                    raw_place_safe_z,
                    min_z_mm=min(max(pick_z, place_z) + 40.0, raw_place_safe_z),
                    radial_offset_mm=offset_mm,
                )
                place_safe_z, place_pick_z_capped = compute_reachable_safe_z_mm(
                    pick_x,
                    pick_y,
                    place_safe_z,
                    min_z_mm=min(max(pick_z, place_z) + 40.0, raw_place_safe_z),
                    radial_offset_mm=offset_mm,
                )
                if place_z_capped or place_pick_z_capped:
                    self.get_logger().warn(
                        f"Place 상부 도달 한계 보호: 안전 고도 Z {raw_place_safe_z:.1f}mm -> {place_safe_z:.1f}mm 로 제한"
                    )

                if need_inner_extend:
                    self.get_logger().warn(
                        f"[1/9 LIFT_TO_SAFE_Z] 내부 데드존 회피 확장(반경 {cur_r_tip:.1f}mm -> 215.0mm): "
                        f"MoveJ ({lift_x:.1f}, {lift_y:.1f}, {pick_safe_z:.1f}) mm"
                    )
                    _pub_fb("LIFT_TO_SAFE_Z", 0.10)
                    self._move(PTPMode.MOVJ_XYZ, lift_x, lift_y, pick_safe_z, cur.r_deg)
                else:
                    self.get_logger().info(
                        f"[1/9 LIFT_TO_SAFE_Z] MoveL ({cur.x_mm:.1f}, {cur.y_mm:.1f}, {pick_safe_z:.1f}) mm"
                    )
                    _pub_fb("LIFT_TO_SAFE_Z", 0.10)
                    self._move(PTPMode.MOVL_XYZ, cur.x_mm, cur.y_mm, pick_safe_z, cur.r_deg)

                lift_pose = self._get_current_pose()
                self.get_logger().info(
                    f"[2/9 APPROACH_PICK] MoveL/MoveJ ({pick_x:.1f}, {pick_y:.1f}, {pick_safe_z:.1f}) mm"
                )
                _pub_fb("APPROACH_PICK", 0.22)
                self._move_l_safe(
                    pick_x,
                    pick_y,
                    pick_safe_z,
                    pick_r,
                    start_pose=lift_pose,
                    on_fallback=_on_transit_fallback(0.24),
                )

                self.get_logger().info(
                    f"[3/9 DESCEND_PICK] MoveL ({pick_x:.1f}, {pick_y:.1f}, {pick_z:.1f}) mm"
                )
                _pub_fb("DESCEND_PICK", 0.36)
                self._move(PTPMode.MOVL_XYZ, pick_x, pick_y, pick_z, pick_r)

                if exec_mode == "hover_only":
                    _pub_fb("HOVER_ARRIVED", 1.00)
                    goal_handle.succeed()
                    result.success = True
                    result.message = (
                        f"[Dobot {label}] [1차 위치확인 hover_only] "
                        f"Pick({pick_x:.1f},{pick_y:.1f},{pick_z:.1f}) mm 도착 정지 (흡착 OFF)"
                    )
                    self.get_logger().info(result.message)
                    return result

                self.get_logger().info("[4/9 GRASPING] 흡착 이펙터 ON")
                _pub_fb("GRASPING", 0.48)
                self._set_tool(True)

                # 2. Place 시퀀스: MoveL(상승) -> MoveL/MoveJ(컨베이어벨트 이동) -> MoveL(하강) -> 흡착 OFF -> MoveL(다시 올라오기)
                retract_z = pick_safe_z if exec_mode == "pick_only" else place_safe_z
                self.get_logger().info(
                    f"[5/9 RETRACT_PICK] MoveL ({pick_x:.1f}, {pick_y:.1f}, {retract_z:.1f}) mm"
                )
                _pub_fb("RETRACT_PICK", 0.60)
                self._move(PTPMode.MOVL_XYZ, pick_x, pick_y, retract_z, pick_r)

                if exec_mode == "pick_only":
                    _pub_fb("PICK_HOLDING", 1.00)
                    goal_handle.succeed()
                    result.success = True
                    result.message = (
                        f"[Dobot {label}] [2차 파지 테스트 pick_only] "
                        f"Pick({pick_x:.1f},{pick_y:.1f},{pick_z:.1f}) mm 파지 후 "
                        f"안전 고도({retract_z:.1f}mm) 상승 완료 (흡착 ON 유지)"
                    )
                    self.get_logger().info(result.message)
                    return result

                retract_pose = self._get_current_pose()
                self.get_logger().info(
                    f"[6/9 APPROACH_PLACE] MoveL/MoveJ 컨베이어벨트 ({place_x:.1f}, {place_y:.1f}, {place_safe_z:.1f}) mm"
                )
                _pub_fb("APPROACH_PLACE", 0.72)
                self._move_l_safe(
                    place_x,
                    place_y,
                    place_safe_z,
                    place_r,
                    start_pose=retract_pose,
                    on_fallback=_on_transit_fallback(0.74),
                )

                self.get_logger().info(
                    f"[7/9 DESCEND_PLACE] MoveL ({place_x:.1f}, {place_y:.1f}, {place_z:.1f}) mm"
                )
                _pub_fb("DESCEND_PLACE", 0.84)
                self._move(PTPMode.MOVL_XYZ, place_x, place_y, place_z, place_r)

                self.get_logger().info("[8/9 RELEASING] 흡착 이펙터 OFF")
                _pub_fb("RELEASING", 0.92)
                self._set_tool(False)

                self.get_logger().info(
                    f"[9/9 RETRACT_PLACE] MoveL ({place_x:.1f}, {place_y:.1f}, {place_safe_z:.1f}) mm"
                )
                _pub_fb("RETRACT_PLACE", 1.00)
                self._move(PTPMode.MOVL_XYZ, place_x, place_y, place_safe_z, place_r)

                goal_handle.succeed()
                result.success = True
                result.message = (
                    f"[Dobot {'MOCK' if self.mock_mode else 'Magician'}] "
                    f"MoveL->MoveL->MoveL->흡착ON->컨베이어->하강->흡착OFF->상승 "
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

    def _handle_home(self, _req: Any, res: Any) -> Any:
        try:
            with self._lock:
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
                state_info = self._set_tool(bool(req.data))
            res.success = True
            res.message = f"Dobot 흡착 {'ON' if req.data else 'OFF'} 완료 ({state_info})"
        except Exception as exc:
            res.success = False
            res.message = f"Dobot 흡착 제어 실패: {exc}"
        return res

    def _handle_suction_compat(self, req: Any, res: Any) -> Any:
        try:
            with self._lock:
                state_info = self._set_tool(bool(req.enable_suction))
            res.success = True
            res.message = f"Suction cup state changed ({state_info})"
        except Exception as exc:
            res.success = False
            res.message = f"Suction cup control failed: {exc}"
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
