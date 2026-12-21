"""
로컬 RealSense D435i + YOLO/HSV 직접 연동 비전 어댑터 (`VISION_MODE=realsense`).

ROS 2 노드 없이도 중앙 관제 웹 서버(`logistics_orchestrator`)에서 바로:
1. 워크플로우 STEP 02 물체 3D 좌표 감지 (`detect_object`, 5프레임 중앙값 안정화)
2. 웹 대시보드 실시간 카메라 영상(MJPEG/스냅샷) 및 탐지된 물체 목록 조회 (`inspect_scene`, `get_snapshot_jpeg`)
3. 웹 UI에서 ROI / 검출 모드(`hybrid`, `hsv`, `yolo`) / Depth 보기 실시간 전환
을 수행할 수 있습니다.
"""

from __future__ import annotations

import asyncio
import sys
import threading
from pathlib import Path
from typing import Any

from adapters.base import FeedbackCallback, VisionAdapter
from config import ServerConfig
from core.calibration import WorkspaceRangeError, camera_to_dobot, pose_m_to_dobot_mm
from models.schemas import (
    DetectedObjectInfo,
    Pose3D,
    TargetColor,
    VisionDetectResult,
    VisionInspectionResponse,
    VisionRuntimeConfig,
    VisionRuntimeConfigUpdate,
    utc_now_iso,
)

# 형제 디렉토리 `../logistics_vision`을 자동으로 import 경로에 추가
_REPO_ROOT = Path(__file__).resolve().parent.parent.parent
_VISION_PKG_DIR = _REPO_ROOT / "logistics_vision"
if _VISION_PKG_DIR.exists() and str(_VISION_PKG_DIR) not in sys.path:
    sys.path.insert(0, str(_VISION_PKG_DIR))


def build_detected_object_info(det: Any) -> DetectedObjectInfo:
    """`logistics_vision.Detection3D` -> 웹/API 응답용 `DetectedObjectInfo` 변환."""
    cam_pose = Pose3D(
        x=round(float(det.x_m), 4),
        y=round(float(det.y_m), 4),
        z=round(float(det.z_m), 4),
        roll=0.0,
        pitch=0.0,
        yaw=0.0,
        frame_id=det.frame_id,
    )

    dobot_pose: Pose3D | None = None
    dobot_mm: dict[str, float] | None = None
    in_workspace = True
    warning: str | None = None
    try:
        dobot_pose = camera_to_dobot(cam_pose, enforce_workspace_limits=True)
        dobot_mm = pose_m_to_dobot_mm(dobot_pose)
    except WorkspaceRangeError as exc:
        in_workspace = False
        warning = str(exc)
        dobot_pose = camera_to_dobot(cam_pose, enforce_workspace_limits=False)
        dobot_mm = pose_m_to_dobot_mm(dobot_pose)

    return DetectedObjectInfo(
        class_name=str(det.class_name),
        color_label=str(det.color_label),
        confidence=round(float(det.confidence), 4),
        bbox_xyxy=[int(v) for v in det.bbox_xyxy],
        center_px=[int(v) for v in det.center_px],
        camera_pose=cam_pose,
        dobot_pose=dobot_pose,
        dobot_pose_mm=dobot_mm,
        in_workspace=in_workspace,
        workspace_warning=warning,
        source=str(det.source),
        valid_depth_pixels=int(det.valid_depth_pixels),
    )


class RealSenseVisionAdapter(VisionAdapter):
    """로컬 RealSense D435i 직접 연결 비전 어댑터."""

    mode = "realsense"

    def __init__(self, cfg: ServerConfig) -> None:
        import cv2

        from logistics_vision.config import VisionConfig
        from logistics_vision.realsense_camera import RealSenseCamera
        from logistics_vision.verify_camera_3d import render_overlay
        from logistics_vision.yolo_detector import YoloDepthDetector

        self._cv2 = cv2
        self._render_overlay = render_overlay
        self._lock = threading.Lock()

        model_path = Path(cfg.vision_model_path)
        if not model_path.is_absolute():
            candidate = (Path(__file__).resolve().parent.parent / model_path).resolve()
            if candidate.exists():
                model_path = candidate

        self.vision_cfg = VisionConfig(
            roi_xyxy=cfg.vision_roi_xyxy,
            detector_mode=cfg.vision_detector_mode,
            model_path=str(model_path),
            device=cfg.vision_device,
            enable_hsv_fallback=(cfg.vision_detector_mode != "yolo"),
            stable_frames=cfg.vision_stable_frames,
        )
        self._show_depth: bool = False
        self._camera = RealSenseCamera(self.vision_cfg)
        self._detector = YoloDepthDetector(self.vision_cfg)

        self._last_inspection: VisionInspectionResponse | None = None
        self._last_jpeg: bytes | None = None

    def _ensure_camera_started_locked(self) -> None:
        if not self._camera.is_started:
            self._camera.start()

    def _encode_overlay_jpeg(
        self,
        frame: Any,
        detections: list[Any],
        target_color: str,
        show_depth: bool,
    ) -> bytes:
        canvas = self._render_overlay(
            frame,
            detections,
            target_color=target_color,
            detector_mode=self.vision_cfg.detector_mode,
            roi_xyxy=self.vision_cfg.roi_xyxy,
            show_depth=show_depth,
        )
        ok, buf = self._cv2.imencode(".jpg", canvas, [int(self._cv2.IMWRITE_JPEG_QUALITY), 85])
        if not ok:
            raise RuntimeError("JPEG 인코딩 실패")
        return bytes(buf.tobytes())

    def _capture_and_inspect_sync(
        self,
        target_color: TargetColor,
        show_depth: bool | None = None,
    ) -> tuple[VisionInspectionResponse, bytes | None]:
        use_depth = self._show_depth if show_depth is None else show_depth
        with self._lock:
            try:
                self._ensure_camera_started_locked()
                frame = self._camera.get_aligned_frame()
                dets = self._detector.detect_frame(
                    frame,
                    target_color=target_color.value,
                    detector_mode=self.vision_cfg.detector_mode,
                )
                objects = [build_detected_object_info(d) for d in dets]
                jpeg = self._encode_overlay_jpeg(frame, dets, target_color.value, use_depth)
                resp = VisionInspectionResponse(
                    adapter_mode=self.mode,
                    target_color=target_color.value,
                    detector_mode=self.vision_cfg.detector_mode,
                    roi_xyxy=list(self.vision_cfg.roi_xyxy) if self.vision_cfg.roi_xyxy else None,
                    count=len(objects),
                    objects=objects,
                    captured_at=utc_now_iso(),
                    message=(
                        f"실시간 카메라에서 {len(objects)}개 물체 탐지 완료"
                        if objects
                        else f"시야 내 목표 물체({target_color.value}) 없음"
                    ),
                )
                self._last_inspection = resp
                self._last_jpeg = jpeg
                return resp, jpeg
            except Exception as exc:
                resp = VisionInspectionResponse(
                    adapter_mode=self.mode,
                    target_color=target_color.value,
                    detector_mode=self.vision_cfg.detector_mode,
                    roi_xyxy=list(self.vision_cfg.roi_xyxy) if self.vision_cfg.roi_xyxy else None,
                    count=0,
                    objects=[],
                    captured_at=utc_now_iso(),
                    message=f"RealSense 캡처/탐지 오류: {exc}",
                )
                self._last_inspection = resp
                return resp, self._last_jpeg

    def _detect_stable_sync(self, target_color: TargetColor) -> VisionDetectResult:
        with self._lock:
            self._ensure_camera_started_locked()
            det, last_frame = self._detector.detect_target_stable(
                self._camera.get_aligned_frame,
                target_color=target_color.value,
                num_frames=self.vision_cfg.stable_frames,
                detector_mode=self.vision_cfg.detector_mode,
            )
            if last_frame is not None:
                dets_for_vis = [det] if det is not None else []
                try:
                    self._last_jpeg = self._encode_overlay_jpeg(
                        last_frame,
                        dets_for_vis,
                        target_color.value,
                        self._show_depth,
                    )
                except Exception:
                    pass

            if det is None:
                self._last_inspection = VisionInspectionResponse(
                    adapter_mode=self.mode,
                    target_color=target_color.value,
                    detector_mode=self.vision_cfg.detector_mode,
                    roi_xyxy=list(self.vision_cfg.roi_xyxy) if self.vision_cfg.roi_xyxy else None,
                    count=0,
                    objects=[],
                    captured_at=utc_now_iso(),
                    message=f"목표 물체({target_color.value})를 찾지 못했습니다.",
                )
                return VisionDetectResult(
                    detected=False,
                    color_label="UNKNOWN",
                    pose=None,
                    confidence=0.0,
                    message=f"[RealSense Vision] 목표 물체({target_color.value}) 미감지 또는 유효 Depth 부족",
                )

            obj = build_detected_object_info(det)
            self._last_inspection = VisionInspectionResponse(
                adapter_mode=self.mode,
                target_color=target_color.value,
                detector_mode=self.vision_cfg.detector_mode,
                roi_xyxy=list(self.vision_cfg.roi_xyxy) if self.vision_cfg.roi_xyxy else None,
                count=1,
                objects=[obj],
                captured_at=utc_now_iso(),
                message=f"[안정화 측정] {det.color_label} ({det.class_name}) 감지 완료",
            )
            return VisionDetectResult(
                detected=True,
                color_label=det.color_label,
                pose=obj.camera_pose,
                confidence=round(float(det.confidence), 4),
                message=(
                    f"[RealSense Vision] {det.color_label}({det.class_name}) 감지 완료 "
                    f"({det.x_m:+.4f}, {det.y_m:+.4f}, {det.z_m:.4f}) m [{det.source}]"
                ),
            )

    async def detect_object(
        self,
        target_color: TargetColor,
        on_feedback: FeedbackCallback | None = None,
    ) -> VisionDetectResult:
        if on_feedback:
            await on_feedback(
                f"[RealSense Vision] D435i {self.vision_cfg.stable_frames}프레임 중앙값 측정 중 "
                f"(목표: {target_color.value}, 모드: {self.vision_cfg.detector_mode})..."
            )
        return await asyncio.to_thread(self._detect_stable_sync, target_color)

    async def inspect_scene(
        self,
        target_color: TargetColor = TargetColor.ALL,
        *,
        refresh: bool = True,
    ) -> VisionInspectionResponse:
        if not refresh and self._last_inspection is not None:
            return self._last_inspection
        resp, _ = await asyncio.to_thread(self._capture_and_inspect_sync, target_color, None)
        return resp

    async def get_snapshot_jpeg(
        self,
        target_color: TargetColor = TargetColor.ALL,
        *,
        refresh: bool = True,
        show_depth: bool | None = None,
    ) -> bytes | None:
        if not refresh and self._last_jpeg is not None:
            return self._last_jpeg
        _, jpeg = await asyncio.to_thread(self._capture_and_inspect_sync, target_color, show_depth)
        return jpeg

    def get_vision_config(self) -> VisionRuntimeConfig:
        return VisionRuntimeConfig(
            adapter_mode=self.mode,
            detector_mode=self.vision_cfg.detector_mode,
            roi_xyxy=list(self.vision_cfg.roi_xyxy) if self.vision_cfg.roi_xyxy else None,
            show_depth=self._show_depth,
        )

    def update_vision_config(self, update: VisionRuntimeConfigUpdate) -> VisionRuntimeConfig:
        with self._lock:
            if update.detector_mode is not None:
                mode = update.detector_mode.strip().lower()
                if mode not in {"hybrid", "hsv", "yolo"}:
                    raise ValueError(f"지원하지 않는 detector_mode입니다: {update.detector_mode}")
                self.vision_cfg.detector_mode = mode
                self.vision_cfg.enable_hsv_fallback = mode != "yolo"
            if update.roi_xyxy is not None:
                if len(update.roi_xyxy) == 0:
                    self.vision_cfg.roi_xyxy = None
                elif len(update.roi_xyxy) == 4 and update.roi_xyxy[2] > update.roi_xyxy[0] and update.roi_xyxy[3] > update.roi_xyxy[1]:
                    self.vision_cfg.roi_xyxy = (
                        int(update.roi_xyxy[0]),
                        int(update.roi_xyxy[1]),
                        int(update.roi_xyxy[2]),
                        int(update.roi_xyxy[3]),
                    )
                else:
                    raise ValueError("roi_xyxy는 [x1, y1, x2, y2] (x2>x1, y2>y1) 또는 빈 리스트 []여야 합니다.")
            if update.show_depth is not None:
                self._show_depth = bool(update.show_depth)
        return self.get_vision_config()

    def close(self) -> None:
        with self._lock:
            self._camera.stop()
