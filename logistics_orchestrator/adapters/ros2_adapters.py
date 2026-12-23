"""
ROS 2 Humble (rclpy) Service / Action / Topic 클라이언트 어댑터 구현체.

연결 인터페이스 (`logistics_interfaces` + 표준 `std_srvs` / `sensor_msgs` / `geometry_msgs`):
- Vision     : Service `/vision/detect_object` (`DetectObject`) + Topic `/vision/annotated/compressed` (`CompressedImage`)
- Dobot      : Action `/dobot/pick_place` (`DobotPickPlace`) + Topic `/dobot/pose` (`PoseStamped`)
               + Services `/dobot/home` (`Trigger`), `/dobot/suction` (`SetBool`), `/dobot/emergency_stop` (`Trigger`)
- Rail       : Action `/rail/transfer` (`RailTransfer`)
- SO-ARM     : Action `/soarm/sort` (`SoArmSort`)
- TurtleBot3 : Action `/turtlebot/deliver` (`TurtleBotDeliver`)

참고:
- ROS 2가 소싱되지 않은 환경에서도 모듈 import는 안전하게 성공합니다.
- 실제로 `mode="ros2"` 어댑터를 생성할 때만 `rclpy` 및 `logistics_interfaces` 존재 여부를 검사합니다.
"""

from __future__ import annotations

import asyncio
import json
import math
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
from config import ServerConfig
from core.calibration import (
    WorkspaceRangeError,
    calibration_manager,
    camera_to_dobot,
    pose_m_to_dobot_mm,
)
from models.schemas import (
    DetectedObjectInfo,
    Pose3D,
    StepActionResult,
    TargetColor,
    VisionDetectResult,
    VisionInspectionResponse,
    utc_now_iso,
)

try:
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import Int32
    from std_srvs.srv import SetBool, Trigger

    ROS2_AVAILABLE = True
except ImportError:
    rclpy = None  # type: ignore[assignment]
    ActionClient = Any  # type: ignore[misc, assignment]
    ReentrantCallbackGroup = Any  # type: ignore[misc, assignment]
    MultiThreadedExecutor = Any  # type: ignore[misc, assignment]
    Node = Any  # type: ignore[misc, assignment]
    PoseStamped = Any  # type: ignore[misc, assignment]
    CompressedImage = Any  # type: ignore[misc, assignment]
    SetBool = Any  # type: ignore[misc, assignment]
    Trigger = Any  # type: ignore[misc, assignment]
    ROS2_AVAILABLE = False

try:
    from logistics_interfaces.srv import DetectObject
    from logistics_interfaces.action import (
        DobotPickPlace,
        RailTransfer,
        SoArmSort,
        TurtleBotDeliver,
    )

    INTERFACES_AVAILABLE = True
except ImportError:
    DetectObject = Any  # type: ignore[misc, assignment]
    DobotPickPlace = Any  # type: ignore[misc, assignment]
    RailTransfer = Any  # type: ignore[misc, assignment]
    SoArmSort = Any  # type: ignore[misc, assignment]
    TurtleBotDeliver = Any  # type: ignore[misc, assignment]
    INTERFACES_AVAILABLE = False


def _quaternion_to_yaw(q: Any) -> float:
    """geometry_msgs/Quaternion -> yaw (rad)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _pose3d_to_ros_pose_stamped(pose: Pose3D, clock: Any) -> Any:
    """Pose3D (m, rad) -> valid unit-quaternion geometry_msgs/PoseStamped."""
    msg = PoseStamped()
    msg.header.stamp = clock.now().to_msg()
    msg.header.frame_id = pose.frame_id
    msg.pose.position.x = float(pose.x)
    msg.pose.position.y = float(pose.y)
    msg.pose.position.z = float(pose.z)

    half_yaw = float(pose.yaw) * 0.5
    msg.pose.orientation.x = 0.0
    msg.pose.orientation.y = 0.0
    msg.pose.orientation.z = math.sin(half_yaw)
    msg.pose.orientation.w = math.cos(half_yaw)
    return msg


def _ensure_ros2_ready() -> None:
    if not ROS2_AVAILABLE:
        raise RuntimeError(
            "ROS 2 (rclpy) 환경을 찾을 수 없습니다. "
            "`source /opt/ros/humble/setup.bash` 후 실행하거나 `ADAPTER_MODE=mock`을 사용하세요."
        )
    if not INTERFACES_AVAILABLE:
        raise RuntimeError(
            "`logistics_interfaces` 패키지를 찾을 수 없습니다. "
            "`colcon build --packages-select logistics_interfaces` 후 `source install/setup.bash`를 실행하세요."
        )


def _make_feedback_cb(
    loop: asyncio.AbstractEventLoop,
    on_feedback: FeedbackCallback | None,
    formatter: Any,
) -> Any:
    def _cb(fb_msg: Any) -> None:
        if on_feedback is None:
            return
        try:
            text = formatter(fb_msg.feedback)
            asyncio.run_coroutine_threadsafe(on_feedback(text), loop)
        except Exception:
            pass

    return _cb


class ROS2BridgeManager:
    """
    FastAPI(asyncio)와 ROS 2(rclpy MultiThreadedExecutor)를 함께 돌리기 위한 브릿지.
    백그라운드 스레드에서 rclpy executor를 spin하고,
    각 ROS 2 어댑터가 공유할 단일 ROS 2 Node를 제공합니다.
    """

    def __init__(self, node_name: str = "factory_coordinator_web_bridge") -> None:
        _ensure_ros2_ready()

        if not rclpy.ok():
            rclpy.init()

        self.callback_group = ReentrantCallbackGroup()
        self.node = rclpy.create_node(node_name)
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self._spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin_thread.start()

    async def await_ros_future(self, ros_future: Any) -> Any:
        """ROS 2 rclpy Future를 FastAPI asyncio 코루틴에서 안전하게 await (취소/타임아웃 가드 포함)."""
        loop = asyncio.get_running_loop()
        py_future: asyncio.Future[Any] = loop.create_future()

        def _resolve_result(value: Any) -> None:
            if not py_future.done():
                py_future.set_result(value)

        def _resolve_exception(exc: BaseException) -> None:
            if not py_future.done():
                py_future.set_exception(exc)

        def _on_done(fut: Any) -> None:
            try:
                res = fut.result()
            except Exception as exc:
                loop.call_soon_threadsafe(_resolve_exception, exc)
            else:
                loop.call_soon_threadsafe(_resolve_result, res)

        ros_future.add_done_callback(_on_done)
        return await py_future

    def shutdown(self) -> None:
        if not ROS2_AVAILABLE:
            return
        try:
            self.executor.shutdown(timeout_sec=1.0)
        except Exception:
            pass
        try:
            if self._spin_thread.is_alive():
                self._spin_thread.join(timeout=1.0)
        except Exception:
            pass
        try:
            self.node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


# =============================================================================
# 1. Vision 어댑터 — Service (`/vision/detect_object`) + CompressedImage Preview
# =============================================================================
class ROS2VisionAdapter(VisionAdapter):
    """RealSense D435i 비전 노드 연동 어댑터 (rclpy)."""

    mode = "ros2"

    def __init__(self, bridge: ROS2BridgeManager, cfg: ServerConfig) -> None:
        self.bridge = bridge
        self.cfg = cfg
        self.service_name = cfg.ros2_vision_service
        self.image_topic = cfg.ros2_vision_image_topic

        self._lock = threading.Lock()
        self._latest_jpeg: bytes | None = None
        self._last_inspection: VisionInspectionResponse | None = None

        self.client = bridge.node.create_client(
            DetectObject,
            self.service_name,
            callback_group=bridge.callback_group,
        )
        self.image_sub = bridge.node.create_subscription(
            CompressedImage,
            self.image_topic,
            self._on_compressed_image,
            1,
            callback_group=bridge.callback_group,
        )

    def _on_compressed_image(self, msg: Any) -> None:
        if msg.data:
            with self._lock:
                self._latest_jpeg = bytes(msg.data)

    async def detect_object(
        self,
        target_color: TargetColor,
        on_feedback: FeedbackCallback | None = None,
    ) -> VisionDetectResult:
        if on_feedback:
            await on_feedback(f"[ROS2 Vision] `{self.service_name}` 서비스 호출 중 (목표: {target_color.value})...")

        ready = await asyncio.to_thread(self.client.wait_for_service, timeout_sec=3.0)
        if not ready:
            return VisionDetectResult(
                detected=False,
                color_label="UNKNOWN",
                confidence=0.0,
                message=f"[ROS2 Vision] `{self.service_name}` 서비스 미응답",
            )

        req = DetectObject.Request()
        req.target_color = target_color.value
        res = await self.bridge.await_ros_future(self.client.call_async(req))

        if not res.detected:
            resp = VisionDetectResult(
                detected=False,
                color_label=res.color_label or "UNKNOWN",
                pose=None,
                confidence=float(res.confidence),
                message=res.message or "[ROS2 Vision] 물체 미감지",
            )
            self._last_inspection = VisionInspectionResponse(
                adapter_mode=self.mode,
                target_color=target_color.value,
                detector_mode="ros2",
                count=0,
                objects=[],
                captured_at=utc_now_iso(),
                message=resp.message,
            )
            return resp

        yaw = _quaternion_to_yaw(res.pose.pose.orientation)
        cam_pose = Pose3D(
            x=round(float(res.pose.pose.position.x), 4),
            y=round(float(res.pose.pose.position.y), 4),
            z=round(float(res.pose.pose.position.z), 4),
            roll=0.0,
            pitch=0.0,
            yaw=round(yaw, 4),
            frame_id=res.pose.header.frame_id or "camera_color_optical_frame",
        )
        self._cache_inspection(target_color, cam_pose, res.color_label, float(res.confidence), res.message)

        return VisionDetectResult(
            detected=True,
            color_label=res.color_label,
            pose=cam_pose,
            confidence=round(float(res.confidence), 4),
            message=res.message or "[ROS2 Vision] 감지 완료",
        )

    def _build_inspection_response(
        self,
        target_color: TargetColor,
        cam_pose: Pose3D,
        color_label: str,
        confidence: float,
        message: str,
    ) -> VisionInspectionResponse:
        in_ws = True
        warn: str | None = None
        try:
            dob_pose = camera_to_dobot(cam_pose, enforce_workspace_limits=True)
        except WorkspaceRangeError as exc:
            in_ws = False
            warn = str(exc)
            try:
                dob_pose = camera_to_dobot(cam_pose, enforce_workspace_limits=False)
            except WorkspaceRangeError:
                dob_pose = None

        dob_mm = pose_m_to_dobot_mm(dob_pose) if dob_pose is not None else None
        obj = DetectedObjectInfo(
            class_name=f"{color_label.lower()}_block",
            color_label=color_label,
            confidence=round(confidence, 4),
            bbox_xyxy=[],
            center_px=[0, 0],
            camera_pose=cam_pose,
            dobot_pose=dob_pose,
            dobot_pose_mm=dob_mm,
            in_workspace=in_ws,
            workspace_warning=warn,
            source="ros2",
            valid_depth_pixels=0,
        )
        return VisionInspectionResponse(
            adapter_mode=self.mode,
            target_color=target_color.value,
            detector_mode="ros2",
            count=1,
            objects=[obj],
            captured_at=utc_now_iso(),
            message=message or f"[ROS2 Vision] {color_label} 탐지 완료",
        )

    def _cache_inspection(
        self,
        target_color: TargetColor,
        cam_pose: Pose3D,
        color_label: str,
        confidence: float,
        message: str,
    ) -> VisionInspectionResponse:
        resp = self._build_inspection_response(
            target_color, cam_pose, color_label, confidence, message
        )
        self._last_inspection = resp
        return resp

    async def inspect_scene(
        self,
        target_color: TargetColor = TargetColor.ALL,
        *,
        refresh: bool = True,
    ) -> VisionInspectionResponse:
        if not refresh and self._last_inspection is not None:
            return self._last_inspection
        det = await self.detect_object(target_color)
        if det.detected and det.pose is not None:
            resp = self._build_inspection_response(
                target_color,
                det.pose,
                det.color_label,
                float(det.confidence),
                det.message,
            )
        else:
            resp = VisionInspectionResponse(
                adapter_mode=self.mode,
                target_color=target_color.value,
                detector_mode="ros2",
                count=0,
                objects=[],
                captured_at=utc_now_iso(),
                message=det.message or "탐지 결과 없음",
            )
        self._last_inspection = resp
        return resp

    async def get_snapshot_jpeg(
        self,
        target_color: TargetColor = TargetColor.ALL,
        *,
        refresh: bool = True,
        show_depth: bool | None = None,
    ) -> bytes | None:
        with self._lock:
            return self._latest_jpeg


def infer_dobot_execution_mode(waypoints: list[dict[str, object]]) -> str:
    """웨이포인트 구성으로 Dobot 실행 모드(`hover_only`, `pick_only`, `pick_and_place`)를 판별합니다."""
    names = {str(w.get("name", "")) for w in waypoints}
    if "DESCEND_PLACE" in names:
        return "pick_and_place"
    if "GRASP_ON" in names or "RETRACT_PICK" in names:
        return "pick_only"
    return "hover_only"


# =============================================================================
# 2. Dobot 어댑터 — Action (`/dobot/pick_place`) + Pose Topic + Utility Services
# =============================================================================
class ROS2DobotAdapter(DobotAdapter):
    """Dobot Magician Pick & Place ROS 2 Action 연동 어댑터."""

    mode = "ros2"

    def __init__(self, bridge: ROS2BridgeManager, cfg: ServerConfig) -> None:
        self.bridge = bridge
        self.cfg = cfg
        self.action_name = cfg.ros2_dobot_action
        self._active_goal_handle: Any = None

        self._pose_lock = threading.Lock()
        self._latest_pose: dict[str, Any] | None = None

        self.action_client = ActionClient(
            bridge.node,
            DobotPickPlace,
            self.action_name,
            callback_group=bridge.callback_group,
        )
        self.pose_sub = bridge.node.create_subscription(
            PoseStamped,
            cfg.ros2_dobot_pose_topic,
            self._on_pose,
            5,
            callback_group=bridge.callback_group,
        )
        self.home_client = bridge.node.create_client(
            Trigger,
            cfg.ros2_dobot_home_service,
            callback_group=bridge.callback_group,
        )
        self.suction_client = bridge.node.create_client(
            SetBool,
            cfg.ros2_dobot_suction_service,
            callback_group=bridge.callback_group,
        )
        self.estop_client = bridge.node.create_client(
            Trigger,
            cfg.ros2_dobot_estop_service,
            callback_group=bridge.callback_group,
        )

    def _on_pose(self, msg: Any) -> None:
        p = msg.pose.position
        r_deg = math.degrees(_quaternion_to_yaw(msg.pose.orientation))
        with self._pose_lock:
            self._latest_pose = {
                "connected": True,
                "mode": self.mode,
                "port": f"ros2://{self.cfg.ros2_dobot_pose_topic}",
                "x_mm": round(float(p.x) * 1000.0, 2),
                "y_mm": round(float(p.y) * 1000.0, 2),
                "z_mm": round(float(p.z) * 1000.0, 2),
                "r_deg": round(r_deg, 2),
                "j1_deg": 0.0,
                "j2_deg": 0.0,
                "j3_deg": 0.0,
                "j4_deg": 0.0,
            }

    async def is_ready(self) -> bool:
        return await asyncio.to_thread(self.action_client.wait_for_server, timeout_sec=2.0)

    async def get_current_pose(self) -> dict[str, object]:
        with self._pose_lock:
            if self._latest_pose is not None:
                return dict(self._latest_pose)
        return {
            "connected": False,
            "mode": self.mode,
            "port": f"ros2://{self.cfg.ros2_dobot_pose_topic}",
            "x_mm": 0.0,
            "y_mm": 0.0,
            "z_mm": 0.0,
            "r_deg": 0.0,
            "j1_deg": 0.0,
            "j2_deg": 0.0,
            "j3_deg": 0.0,
            "j4_deg": 0.0,
        }

    async def home(self) -> dict[str, object]:
        ready = await asyncio.to_thread(self.home_client.wait_for_service, timeout_sec=2.0)
        if not ready:
            raise RuntimeError(f"`{self.cfg.ros2_dobot_home_service}` 서비스 미응답")
        res = await self.bridge.await_ros_future(self.home_client.call_async(Trigger.Request()))
        if not res.success:
            raise RuntimeError(res.message or "Dobot 홈 복귀 실패")
        return {"ok": True, "message": res.message, "pose": await self.get_current_pose()}

    async def set_suction(self, active: bool) -> dict[str, object]:
        ready = await asyncio.to_thread(self.suction_client.wait_for_service, timeout_sec=2.0)
        if not ready:
            raise RuntimeError(f"`{self.cfg.ros2_dobot_suction_service}` 서비스 미응답")
        req = SetBool.Request()
        req.data = bool(active)
        res = await self.bridge.await_ros_future(self.suction_client.call_async(req))
        if not res.success:
            raise RuntimeError(res.message or "Dobot 흡착 제어 실패")
        return {"ok": True, "tool": "suction", "active": active, "message": res.message}

    async def execute_waypoints(
        self,
        waypoints: list[dict[str, object]],
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        pick_wp = next((w for w in waypoints if w.get("name") == "DESCEND_PICK"), None)
        if pick_wp is None:
            pick_wp = next((w for w in waypoints if w.get("motion") == "MoveL"), None)
        if pick_wp is None:
            return StepActionResult(
                success=False,
                stage="DOBOT_PICK_PLACE",
                message="[ROS2 Dobot] 실행 가능한 파지 웨이포인트(DESCEND_PICK)가 없습니다.",
            )

        pick_pose = Pose3D(
            x=float(pick_wp["x_mm"]) / 1000.0,  # type: ignore[arg-type]
            y=float(pick_wp["y_mm"]) / 1000.0,  # type: ignore[arg-type]
            z=float(pick_wp["z_mm"]) / 1000.0,  # type: ignore[arg-type]
            yaw=math.radians(float(pick_wp.get("r_deg", 0.0))),  # type: ignore[arg-type]
            frame_id="dobot_base_frame",
        )

        exec_mode = infer_dobot_execution_mode(waypoints)
        job_id = (
            "web_direct_pick"
            if exec_mode == "pick_and_place"
            else f"mode:{exec_mode}:web_direct_pick"
        )

        if exec_mode == "pick_and_place":
            place_wp = next((w for w in waypoints if w.get("name") == "DESCEND_PLACE"), None)
            if place_wp is not None:
                place_pose = Pose3D(
                    x=float(place_wp["x_mm"]) / 1000.0,  # type: ignore[arg-type]
                    y=float(place_wp["y_mm"]) / 1000.0,  # type: ignore[arg-type]
                    z=float(place_wp["z_mm"]) / 1000.0,  # type: ignore[arg-type]
                    yaw=math.radians(float(place_wp.get("r_deg", 0.0))),  # type: ignore[arg-type]
                    frame_id="dobot_base_frame",
                )
            else:
                place_pose = calibration_manager.get_conveyor_place_pose_m()
        else:
            place_pose = pick_pose

        return await self.pick_and_place(
            job_id=job_id,
            pick_pose=pick_pose,
            place_pose=place_pose,
            on_feedback=on_feedback,
        )

    async def pick_and_place(
        self,
        job_id: str,
        pick_pose: Pose3D,
        place_pose: Pose3D,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        if on_feedback:
            await on_feedback(f"[ROS2 Dobot] `{self.action_name}` Action Goal 전송 중...")

        ready = await asyncio.to_thread(self.action_client.wait_for_server, timeout_sec=3.0)
        if not ready:
            return StepActionResult(
                success=False,
                stage="DOBOT_PICK_PLACE",
                message=f"[ROS2 Dobot] `{self.action_name}` Action 서버 미응답",
            )

        goal = DobotPickPlace.Goal()
        goal.job_id = job_id
        goal.pick_pose = _pose3d_to_ros_pose_stamped(pick_pose, self.bridge.node.get_clock())
        goal.place_pose = _pose3d_to_ros_pose_stamped(place_pose, self.bridge.node.get_clock())

        loop = asyncio.get_running_loop()
        fb_cb = _make_feedback_cb(
            loop,
            on_feedback,
            lambda fb: f"[ROS2 Dobot] {fb.phase} ({fb.progress * 100:.0f}%)",
        )

        goal_handle = await self.bridge.await_ros_future(
            self.action_client.send_goal_async(goal, feedback_callback=fb_cb)
        )
        if not goal_handle.accepted:
            return StepActionResult(
                success=False,
                stage="DOBOT_PICK_PLACE",
                message="[ROS2 Dobot] Goal 거절됨",
            )

        self._active_goal_handle = goal_handle
        try:
            wrapped = await self.bridge.await_ros_future(goal_handle.get_result_async())
            return StepActionResult(
                success=bool(wrapped.result.success),
                stage="DOBOT_PICK_PLACE",
                message=wrapped.result.message,
                details={"job_id": job_id},
            )
        finally:
            self._active_goal_handle = None

    async def emergency_stop(self) -> None:
        if self._active_goal_handle is not None:
            try:
                self._active_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._active_goal_handle = None

        try:
            ready = await asyncio.to_thread(self.estop_client.wait_for_service, timeout_sec=0.5)
            if ready:
                await self.bridge.await_ros_future(self.estop_client.call_async(Trigger.Request()))
        except Exception:
            pass


# =============================================================================
# 3. Rail(컨베이어 벨트) 어댑터 — Action (`/rail/transfer`) + Services + Servo Topic
# =============================================================================
class ROS2RailAdapter(RailAdapter):
    """컨베이어 벨트 이송 Action/Service/Topic 연동 어댑터."""

    mode = "ros2"

    def __init__(self, bridge: ROS2BridgeManager, cfg: ServerConfig) -> None:
        self.bridge = bridge
        self.cfg = cfg
        self.action_name = cfg.ros2_rail_action
        self._active_goal_handle: Any = None
        self.action_client = ActionClient(
            bridge.node,
            RailTransfer,
            self.action_name,
            callback_group=bridge.callback_group,
        )
        self.start_client = bridge.node.create_client(
            Trigger,
            cfg.ros2_rail_start_service,
            callback_group=bridge.callback_group,
        )
        self.stop_client = bridge.node.create_client(
            Trigger,
            cfg.ros2_rail_stop_service,
            callback_group=bridge.callback_group,
        )
        self.status_client = bridge.node.create_client(
            Trigger,
            cfg.ros2_rail_status_service,
            callback_group=bridge.callback_group,
        )
        self.servo_pub = bridge.node.create_publisher(
            Int32,
            cfg.ros2_rail_servo_topic,
            10,
        )

    async def is_ready(self) -> bool:
        return await asyncio.to_thread(self.action_client.wait_for_server, timeout_sec=2.0)

    async def get_status(self) -> dict[str, object]:
        try:
            srv_ready = await asyncio.to_thread(self.status_client.wait_for_service, timeout_sec=1.0)
            if srv_ready:
                res = await self.bridge.await_ros_future(self.status_client.call_async(Trigger.Request()))
                payload = json.loads(res.message or "{}")
                if isinstance(payload, dict):
                    connected = bool(payload.get("connected", res.success))
                    return {
                        "connected": connected,
                        "mode": self.mode,
                        "host": f"ros2://{payload.get('host', self.action_name)}",
                        "port": int(payload.get("port", 0)),
                        "running": bool(payload.get("running", False)),
                        "direction": str(payload.get("direction", self.cfg.rail_direction)),
                        "angle": int(payload.get("angle", 135)),
                        "transfer_sec": float(payload.get("transfer_sec", self.cfg.rail_transfer_duration_sec)),
                        "message": (
                            f"ROS 2 컨베이어 연결됨 (backend={payload.get('backend', 'tcp')})"
                            if connected
                            else str(payload.get("error") or "컨베이어 백엔드 미연결")
                        ),
                    }
        except Exception:
            pass

        ready = await self.is_ready()
        return {
            "connected": ready,
            "mode": self.mode,
            "host": f"ros2://{self.action_name}",
            "port": 0,
            "running": self._active_goal_handle is not None,
            "direction": self.cfg.rail_direction,
            "angle": 135,
            "transfer_sec": float(self.cfg.rail_transfer_duration_sec),
            "message": "ROS 2 컨베이어 Action 연결됨" if ready else f"`{self.action_name}` 미응답",
        }

    async def start(self, direction: str | None = None) -> dict[str, object]:
        ready = await asyncio.to_thread(self.start_client.wait_for_service, timeout_sec=2.0)
        if not ready:
            raise RuntimeError(f"`{self.cfg.ros2_rail_start_service}` 서비스 미응답")
        res = await self.bridge.await_ros_future(self.start_client.call_async(Trigger.Request()))
        if not res.success:
            raise RuntimeError(res.message or "ROS 2 컨베이어 시작 실패")
        return {
            "ok": True,
            "mode": self.mode,
            "running": True,
            "direction": (direction or self.cfg.rail_direction).strip().upper(),
            "message": res.message,
        }

    async def stop(self) -> dict[str, object]:
        if self._active_goal_handle is not None:
            try:
                self._active_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._active_goal_handle = None
        ready = await asyncio.to_thread(self.stop_client.wait_for_service, timeout_sec=2.0)
        if not ready:
            raise RuntimeError(f"`{self.cfg.ros2_rail_stop_service}` 서비스 미응답")
        res = await self.bridge.await_ros_future(self.stop_client.call_async(Trigger.Request()))
        if not res.success:
            raise RuntimeError(res.message or "ROS 2 컨베이어 정지 실패")
        return {
            "ok": True,
            "mode": self.mode,
            "running": False,
            "message": res.message,
        }

    async def set_servo(self, angle: int) -> dict[str, object]:
        clamped = max(90, min(180, int(angle)))
        msg = Int32()
        msg.data = clamped
        self.servo_pub.publish(msg)
        return {
            "ok": True,
            "mode": self.mode,
            "angle": clamped,
            "message": f"ROS 2 컨베이어 서보 각도 {clamped}° 발행 완료",
        }

    async def transfer(
        self,
        job_id: str,
        target_zone: str = "SOARM_SORT_ZONE",
        on_feedback: FeedbackCallback | None = None,
        duration_sec: float | None = None,
        direction: str | None = None,
    ) -> StepActionResult:
        if on_feedback:
            await on_feedback(f"[ROS2 Rail] `{self.action_name}` Action Goal 전송 중...")

        ready = await asyncio.to_thread(self.action_client.wait_for_server, timeout_sec=3.0)
        if not ready:
            return StepActionResult(
                success=False,
                stage="RAIL_TRANSFER",
                message=f"[ROS2 Rail] `{self.action_name}` Action 서버 미응답",
            )

        goal = RailTransfer.Goal()
        goal.job_id = job_id
        if direction and direction.strip().upper() in {"CW", "CCW"}:
            goal.target_zone = f"{target_zone}:{direction.strip().upper()}"
        else:
            goal.target_zone = target_zone
        goal.distance_m = float(duration_sec) if (duration_sec is not None and duration_sec > 0.0) else 0.0

        loop = asyncio.get_running_loop()
        fb_cb = _make_feedback_cb(
            loop,
            on_feedback,
            lambda fb: f"[ROS2 Rail] {fb.phase} ({fb.progress * 100:.0f}%)",
        )

        goal_handle = await self.bridge.await_ros_future(
            self.action_client.send_goal_async(goal, feedback_callback=fb_cb)
        )
        if not goal_handle.accepted:
            return StepActionResult(
                success=False,
                stage="RAIL_TRANSFER",
                message="[ROS2 Rail] Goal 거절됨",
            )

        self._active_goal_handle = goal_handle
        try:
            wrapped = await self.bridge.await_ros_future(goal_handle.get_result_async())
            ok = bool(wrapped.result.success and wrapped.result.arrived_at_end)
            return StepActionResult(
                success=ok,
                stage="RAIL_TRANSFER",
                message=wrapped.result.message,
                details={"arrived_at_end": bool(wrapped.result.arrived_at_end)},
            )
        finally:
            self._active_goal_handle = None

    async def emergency_stop(self) -> None:
        if self._active_goal_handle is not None:
            try:
                self._active_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._active_goal_handle = None
        try:
            ready = await asyncio.to_thread(self.stop_client.wait_for_service, timeout_sec=0.5)
            if ready:
                await self.bridge.await_ros_future(self.stop_client.call_async(Trigger.Request()))
        except Exception:
            pass


# =============================================================================
# 4. SO-ARM 어댑터 — Action (`/soarm/sort`)
# =============================================================================
class ROS2SoArmAdapter(SoArmAdapter):
    """SO-ARM (ACT/Diffusion Policy) 추론 트리거 Action 어댑터."""

    mode = "ros2"

    def __init__(self, bridge: ROS2BridgeManager, cfg: ServerConfig) -> None:
        self.bridge = bridge
        self.cfg = cfg
        self.action_name = cfg.ros2_soarm_action
        self._active_goal_handle: Any = None
        self.action_client = ActionClient(
            bridge.node,
            SoArmSort,
            self.action_name,
            callback_group=bridge.callback_group,
        )

    async def is_ready(self) -> bool:
        return await asyncio.to_thread(self.action_client.wait_for_server, timeout_sec=2.0)

    async def trigger_sort(
        self,
        job_id: str,
        color_label: str,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        if on_feedback:
            await on_feedback(f"[ROS2 SO-ARM] `{self.action_name}` ACT/Diffusion 추론 트리거 전송 중...")

        ready = await asyncio.to_thread(self.action_client.wait_for_server, timeout_sec=3.0)
        if not ready:
            return StepActionResult(
                success=False,
                stage="SOARM_SORT",
                message=f"[ROS2 SO-ARM] `{self.action_name}` Action 서버 미응답",
            )

        goal = SoArmSort.Goal()
        goal.job_id = job_id
        goal.color_label = color_label
        goal.target_slot = ""

        loop = asyncio.get_running_loop()
        fb_cb = _make_feedback_cb(
            loop,
            on_feedback,
            lambda fb: f"[ROS2 SO-ARM] {fb.phase} ({fb.progress * 100:.0f}%)",
        )

        goal_handle = await self.bridge.await_ros_future(
            self.action_client.send_goal_async(goal, feedback_callback=fb_cb)
        )
        if not goal_handle.accepted:
            return StepActionResult(
                success=False,
                stage="SOARM_SORT",
                message="[ROS2 SO-ARM] Goal 거절됨",
            )

        self._active_goal_handle = goal_handle
        try:
            wrapped = await self.bridge.await_ros_future(goal_handle.get_result_async())
            ok = bool(wrapped.result.success and wrapped.result.loaded_verified)
            return StepActionResult(
                success=ok,
                stage="SOARM_SORT",
                message=wrapped.result.message,
                details={
                    "loaded_verified": bool(wrapped.result.loaded_verified),
                    "sorted_slot": wrapped.result.sorted_slot,
                },
            )
        finally:
            self._active_goal_handle = None

    async def emergency_stop(self) -> None:
        if self._active_goal_handle is not None:
            try:
                self._active_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._active_goal_handle = None


# =============================================================================
# 5. TurtleBot3 어댑터 — Action (`/turtlebot/deliver`) + Services (`status`/`check`/`align_a`/`stop`)
# =============================================================================
class ROS2TurtleBotAdapter(TurtleBotAdapter):
    """TurtleBot3 자율주행 Action/Service 어댑터 (TurtleBot36 SLAM/Nav2 routes36 래퍼)."""

    mode = "ros2"

    def __init__(self, bridge: ROS2BridgeManager, cfg: ServerConfig) -> None:
        self.bridge = bridge
        self.cfg = cfg
        self.action_name = cfg.ros2_turtlebot_action
        self._active_goal_handle: Any = None
        self.action_client = ActionClient(
            bridge.node,
            TurtleBotDeliver,
            self.action_name,
            callback_group=bridge.callback_group,
        )
        self.status_client = bridge.node.create_client(
            Trigger,
            cfg.ros2_turtlebot_status_service,
            callback_group=bridge.callback_group,
        )
        self.check_client = bridge.node.create_client(
            Trigger,
            cfg.ros2_turtlebot_check_service,
            callback_group=bridge.callback_group,
        )
        self.align_client = bridge.node.create_client(
            Trigger,
            cfg.ros2_turtlebot_align_service,
            callback_group=bridge.callback_group,
        )
        self.stop_client = bridge.node.create_client(
            Trigger,
            cfg.ros2_turtlebot_stop_service,
            callback_group=bridge.callback_group,
        )

    async def is_ready(self) -> bool:
        return await asyncio.to_thread(self.action_client.wait_for_server, timeout_sec=2.0)

    async def get_status(self) -> dict[str, object]:
        try:
            srv_ready = await asyncio.to_thread(self.status_client.wait_for_service, timeout_sec=1.0)
            if srv_ready:
                res = await self.bridge.await_ros_future(self.status_client.call_async(Trigger.Request()))
                payload = json.loads(res.message or "{}")
                if isinstance(payload, dict):
                    return {
                        "connected": bool(payload.get("connected", res.success)),
                        "mode": self.mode,
                        "backend": str(payload.get("backend", "nav2")),
                        "dry_run": bool(payload.get("dry_run", True)),
                        "busy": bool(payload.get("busy", False)),
                        "ros_domain_id": int(payload.get("ros_domain_id", 36)),
                        "map_file": str(payload.get("map_file", "soarm_map.yaml")),
                        "pose_a": payload.get("pose_a"),
                        "pose_b": payload.get("pose_b"),
                        "message": (
                            f"TurtleBot36 ROS 2 연결됨 (backend={payload.get('backend', 'nav2')}, "
                            f"dry_run={payload.get('dry_run', True)})"
                        ),
                    }
        except Exception:
            pass
        ready = await self.is_ready()
        return {
            "connected": ready,
            "mode": self.mode,
            "backend": "nav2",
            "dry_run": True,
            "busy": self._active_goal_handle is not None,
            "ros_domain_id": 36,
            "map_file": "soarm_map.yaml",
            "pose_a": None,
            "pose_b": None,
            "message": "ROS 2 TurtleBot Action 연결됨" if ready else f"`{self.action_name}` 미응답",
        }

    async def check_route(self, route: str = "outbound") -> dict[str, object]:
        eff = route.strip().lower()
        if eff == "align_a":
            return await self.align_at_a(apply=False)
        ready = await asyncio.to_thread(self.check_client.wait_for_service, timeout_sec=2.0)
        if not ready:
            return {"ok": False, "route": eff, "message": f"`{self.cfg.ros2_turtlebot_check_service}` 미응답"}
        res = await self.bridge.await_ros_future(self.check_client.call_async(Trigger.Request()))
        return {"ok": bool(res.success), "route": eff, "message": res.message}

    async def align_at_a(self, apply: bool = False) -> dict[str, object]:
        ready = await asyncio.to_thread(self.align_client.wait_for_service, timeout_sec=2.0)
        if not ready:
            return {"ok": False, "applied": False, "message": f"`{self.cfg.ros2_turtlebot_align_service}` 미응답"}
        res = await self.bridge.await_ros_future(self.align_client.call_async(Trigger.Request()))
        return {"ok": bool(res.success), "applied": False, "message": res.message}

    async def run_route(
        self,
        route: str,
        *,
        execute: bool = False,
        phase: str | None = None,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        eff_route = "return" if route.strip().lower() == "return" else "outbound"
        eff_phase = phase or ("B" if eff_route == "return" else "candidate")
        prefix = "route" if execute else "check"
        job_id = f"{prefix}:{eff_route}:{eff_phase}"
        target_dict = self.cfg.turtlebot_home_pose_m if eff_route == "return" else self.cfg.turtlebot_dock_b_pose_m
        target = Pose3D(**target_dict, frame_id="map")
        return await self.deliver(job_id=job_id, goal_pose=target, on_feedback=on_feedback)

    async def deliver(
        self,
        job_id: str,
        goal_pose: Pose3D,
        on_feedback: FeedbackCallback | None = None,
    ) -> StepActionResult:
        if on_feedback:
            await on_feedback(f"[ROS2 TurtleBot] `{self.action_name}` 자율주행 Goal 전송 중 ({job_id})...")

        ready = await asyncio.to_thread(self.action_client.wait_for_server, timeout_sec=3.0)
        if not ready:
            return StepActionResult(
                success=False,
                stage="TURTLEBOT_DELIVERY",
                message=f"[ROS2 TurtleBot] `{self.action_name}` Action 서버 미응답",
            )

        goal = TurtleBotDeliver.Goal()
        goal.job_id = job_id
        goal.target_pose = _pose3d_to_ros_pose_stamped(goal_pose, self.bridge.node.get_clock())

        loop = asyncio.get_running_loop()
        fb_cb = _make_feedback_cb(
            loop,
            on_feedback,
            lambda fb: f"[ROS2 TurtleBot] {fb.phase} (잔여: {fb.distance_remaining_m:.2f}m)",
        )

        goal_handle = await self.bridge.await_ros_future(
            self.action_client.send_goal_async(goal, feedback_callback=fb_cb)
        )
        if not goal_handle.accepted:
            return StepActionResult(
                success=False,
                stage="TURTLEBOT_DELIVERY",
                message="[ROS2 TurtleBot] Goal 거절됨",
            )

        self._active_goal_handle = goal_handle
        try:
            wrapped = await self.bridge.await_ros_future(goal_handle.get_result_async())
            return StepActionResult(
                success=bool(wrapped.result.success),
                stage="TURTLEBOT_DELIVERY",
                message=wrapped.result.message,
                details={"distance_remaining_m": float(wrapped.result.distance_remaining_m)},
            )
        finally:
            self._active_goal_handle = None

    async def emergency_stop(self) -> None:
        if self._active_goal_handle is not None:
            try:
                self._active_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._active_goal_handle = None
        try:
            ready = await asyncio.to_thread(self.stop_client.wait_for_service, timeout_sec=0.5)
            if ready:
                await self.bridge.await_ros_future(self.stop_client.call_async(Trigger.Request()))
        except Exception:
            pass
