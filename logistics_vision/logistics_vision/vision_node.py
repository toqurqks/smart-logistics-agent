"""
ROS 2 Humble 비전 서비스 노드 (`logistics_vision / vision_node`).

제공 인터페이스:
  - Service: `/vision/detect_object` (`logistics_interfaces/srv/DetectObject`)
    요청: `target_color` ("RED", "BLUE", "ALL")
    응답: `detected`, `color_label`, `pose` (`camera_color_optical_frame`, meter), `confidence`, `message`
  - Topic  : `/vision/annotated/compressed` (`sensor_msgs/msg/CompressedImage`, JPEG)
    웹 대시보드 실시간 카메라/탐지 오버레이 스트림용

실행 방법 (Ubuntu ROS 2 Humble 워크스페이스 빌드 후):
  ros2 run logistics_vision vision_node --ros-args -p detector_mode:=hybrid -p roi_xyxy:="[300, 80, 610, 360]"
"""

from __future__ import annotations

import threading
from typing import Any

import cv2
import numpy as np

from logistics_vision.config import VisionConfig
from logistics_vision.depth_utils import CameraIntrinsics
from logistics_vision.realsense_camera import RGBDFrame, RealSenseCamera
from logistics_vision.verify_camera_3d import render_overlay
from logistics_vision.yolo_detector import YoloDepthDetector, normalize_target_color


def _import_ros2() -> dict[str, Any]:
    try:
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import CompressedImage
        from logistics_interfaces.srv import DetectObject
    except ImportError as exc:
        raise RuntimeError(
            "ROS 2 (rclpy) 또는 `logistics_interfaces` 패키지를 찾을 수 없습니다.\n"
            "  1) `source /opt/ros/humble/setup.bash`\n"
            "  2) `colcon build --packages-select logistics_interfaces logistics_vision && source install/setup.bash`\n"
            "  (ROS 2 없이 카메라 3D 좌표만 바로 검증하려면 `python3 -m logistics_vision.verify_camera_3d`를 실행하세요.)"
        ) from exc
    return {
        "rclpy": rclpy,
        "Node": Node,
        "PoseStamped": PoseStamped,
        "CompressedImage": CompressedImage,
        "DetectObject": DetectObject,
    }


def _make_mock_frame(cfg: VisionConfig) -> RGBDFrame:
    color = np.full((cfg.height, cfg.width, 3), (28, 38, 56), dtype=np.uint8)
    # 합성 빨강/파랑 블록
    color[170:230, 360:420] = (20, 20, 230)
    color[240:300, 440:500] = (230, 60, 20)
    depth = np.full((cfg.height, cfg.width), 500, dtype=np.uint16)
    intr = CameraIntrinsics(
        width=cfg.width,
        height=cfg.height,
        fx=606.95,
        fy=606.86,
        ppx=cfg.width * 0.5,
        ppy=cfg.height * 0.5,
    )
    return RGBDFrame(color_bgr=color, depth_raw=depth, depth_scale=0.001, intrinsics=intr)


def main(args: list[str] | None = None) -> None:
    ros = _import_ros2()
    rclpy = ros["rclpy"]
    Node = ros["Node"]
    PoseStamped = ros["PoseStamped"]
    CompressedImage = ros["CompressedImage"]
    DetectObject = ros["DetectObject"]

    class LogisticsVisionNode(Node):
        def __init__(self) -> None:
            super().__init__("logistics_vision_node")

            self.declare_parameter("service_name", "/vision/detect_object")
            self.declare_parameter("preview_topic", "/vision/annotated/compressed")
            self.declare_parameter("publish_preview", True)
            self.declare_parameter("preview_hz", 5.0)
            self.declare_parameter("detector_mode", "hybrid")
            self.declare_parameter("model_path", "yolov8n.pt")
            self.declare_parameter("device", "cpu")
            self.declare_parameter("conf_threshold", 0.35)
            self.declare_parameter("color_mode", "auto")
            self.declare_parameter("enable_hsv_fallback", True)
            self.declare_parameter("roi_xyxy", [0, 0, 0, 0])
            self.declare_parameter("width", 640)
            self.declare_parameter("height", 480)
            self.declare_parameter("fps", 30)
            self.declare_parameter("stable_frames", 5)
            self.declare_parameter("min_depth_m", 0.15)
            self.declare_parameter("max_depth_m", 1.20)
            self.declare_parameter("frame_id", "camera_color_optical_frame")
            self.declare_parameter("mock_mode", False)

            raw_roi = list(self.get_parameter("roi_xyxy").value)
            roi_tuple = (
                (int(raw_roi[0]), int(raw_roi[1]), int(raw_roi[2]), int(raw_roi[3]))
                if len(raw_roi) == 4 and raw_roi[2] > raw_roi[0] and raw_roi[3] > raw_roi[1]
                else None
            )

            self.mock_mode = bool(self.get_parameter("mock_mode").value)
            self.cfg = VisionConfig(
                width=int(self.get_parameter("width").value),
                height=int(self.get_parameter("height").value),
                fps=int(self.get_parameter("fps").value),
                roi_xyxy=roi_tuple,
                detector_mode=str(self.get_parameter("detector_mode").value),
                model_path=str(self.get_parameter("model_path").value),
                device=str(self.get_parameter("device").value),
                conf_threshold=float(self.get_parameter("conf_threshold").value),
                color_mode=str(self.get_parameter("color_mode").value),
                enable_hsv_fallback=bool(self.get_parameter("enable_hsv_fallback").value),
                stable_frames=int(self.get_parameter("stable_frames").value),
                min_depth_m=float(self.get_parameter("min_depth_m").value),
                max_depth_m=float(self.get_parameter("max_depth_m").value),
                frame_id=str(self.get_parameter("frame_id").value),
            )

            self._lock = threading.Lock()
            self.camera: RealSenseCamera | None = None
            if self.mock_mode:
                self.get_logger().info("Vision 노드 MOCK 모드로 시작 (가상 RGB-D 프레임 사용)")
            else:
                self.camera = RealSenseCamera(self.cfg)
                self.camera.start()
                self.get_logger().info(f"RealSense 카메라 시작 완료: {self.camera.device_info}")

            self.detector = YoloDepthDetector(self.cfg)
            if not self.mock_mode and self.cfg.detector_mode != "hsv":
                self.detector._ensure_model()
            self.get_logger().info(
                f"비전 검출기 준비 완료: mode={self.cfg.detector_mode}, device={self.cfg.device}, roi={self.cfg.roi_xyxy}"
            )

            service_name = str(self.get_parameter("service_name").value)
            self.srv = self.create_service(DetectObject, service_name, self._handle_detect)
            self.get_logger().info(f"Vision 서비스 준비 완료: {service_name}")

            self._preview_pub = None
            self._preview_timer = None
            if bool(self.get_parameter("publish_preview").value):
                preview_topic = str(self.get_parameter("preview_topic").value)
                preview_hz = max(0.5, float(self.get_parameter("preview_hz").value))
                self._preview_pub = self.create_publisher(CompressedImage, preview_topic, 1)
                self._preview_timer = self.create_timer(1.0 / preview_hz, self._publish_preview)
                self.get_logger().info(f"Vision 프리뷰 토픽 발행 중: {preview_topic} ({preview_hz:.1f} Hz)")

        def _get_frame(self) -> RGBDFrame:
            if self.mock_mode or self.camera is None:
                return _make_mock_frame(self.cfg)
            return self.camera.get_aligned_frame()

        def _publish_preview(self) -> None:
            if self._preview_pub is None:
                return
            if not self._lock.acquire(blocking=False):
                return
            try:
                frame = self._get_frame()
                mode = "hsv" if self.mock_mode else self.cfg.detector_mode
                dets = self.detector.detect_frame(frame, target_color="ALL", detector_mode=mode)
                canvas = render_overlay(
                    frame,
                    dets,
                    target_color="ALL",
                    detector_mode=mode,
                    roi_xyxy=self.cfg.roi_xyxy,
                    show_depth=False,
                )
                ok, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                if not ok:
                    return
                msg = CompressedImage()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = self.cfg.frame_id
                msg.format = "jpeg"
                msg.data = buf.tobytes()
                self._preview_pub.publish(msg)
            except Exception as exc:
                self.get_logger().warn(f"프리뷰 발행 오류: {exc}")
            finally:
                self._lock.release()

        def _handle_detect(self, request: Any, response: Any) -> Any:
            target_color = normalize_target_color(request.target_color)
            self.get_logger().info(f"물체 감지 요청 수신: target_color={target_color}")

            with self._lock:
                try:
                    mode = "hsv" if self.mock_mode else self.cfg.detector_mode
                    det, _ = self.detector.detect_target_stable(
                        self._get_frame,
                        target_color=target_color,
                        num_frames=self.cfg.stable_frames,
                        detector_mode=mode,
                    )
                except Exception as exc:
                    response.detected = False
                    response.color_label = "UNKNOWN"
                    response.confidence = 0.0
                    response.message = f"카메라/추론 오류: {exc}"
                    self.get_logger().error(response.message)
                    return response

            if det is None:
                response.detected = False
                response.color_label = "UNKNOWN"
                response.confidence = 0.0
                response.message = f"목표 물체({target_color})를 찾지 못했거나 유효 Depth가 부족합니다."
                self.get_logger().warn(response.message)
                return response

            pose_msg = PoseStamped()
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.header.frame_id = det.frame_id
            pose_msg.pose.position.x = float(det.x_m)
            pose_msg.pose.position.y = float(det.y_m)
            pose_msg.pose.position.z = float(det.z_m)
            pose_msg.pose.orientation.x = 0.0
            pose_msg.pose.orientation.y = 0.0
            pose_msg.pose.orientation.z = 0.0
            pose_msg.pose.orientation.w = 1.0

            response.detected = True
            response.color_label = det.color_label
            response.pose = pose_msg
            response.confidence = float(det.confidence)
            response.message = (
                f"{det.color_label}({det.class_name}) 감지 성공: "
                f"({det.x_m:+.4f}, {det.y_m:+.4f}, {det.z_m:.4f}) m [{det.source}]"
            )
            self.get_logger().info(response.message)
            return response

        def destroy_node(self) -> bool:
            if self.camera is not None:
                self.camera.stop()
            return super().destroy_node()

    rclpy.init(args=args)
    node = LogisticsVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
