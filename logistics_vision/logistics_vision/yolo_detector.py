"""
Ultralytics YOLO 객체 검출 + Depth 3D 좌표 추출 + 색상 분류 모듈.

지원 시나리오:
1. 커스텀 학습된 YOLO 모델 (예: red_block, blue_block 클래스): 클래스명에서 색상을 자동 매핑.
2. 사전학습 YOLO 모델 (예: yolov8n.pt) 또는 단일 클래스(block) 모델:
   바운딩 박스 중앙 ROI의 HSV 색상 분포로 RED / BLUE / UNKNOWN을 자동 판별.
3. (옵션) `enable_hsv_fallback=True`: 커스텀 가중치 학습 전 단색 큐브/블록이
   COCO 기본 YOLO에 잡히지 않을 때 HSV 색상 컨투어로 보조 검출.
"""

from __future__ import annotations

from typing import Any, Callable

import cv2
import numpy as np

from logistics_vision.config import VisionConfig
from logistics_vision.depth_utils import (
    Detection3D,
    aggregate_detections_median,
    deproject_pixel_to_point,
    extract_robust_depth_m,
)
from logistics_vision.realsense_camera import RGBDFrame

RED_KEYWORDS = ("red", "빨강", "빨간", "상품a", "product_a", "item_a")
BLUE_KEYWORDS = ("blue", "파랑", "파란", "상품b", "product_b", "item_b")


def normalize_target_color(raw: str) -> str:
    key = (raw or "ALL").strip().upper()
    if key in {"RED", "R", "빨강", "빨간", "빨간색", "빨간블록", "상품A", "A"}:
        return "RED"
    if key in {"BLUE", "B", "파랑", "파란", "파란색", "파란블록", "상품B"}:
        return "BLUE"
    return "ALL"


def classify_color_from_class_name(class_name: str) -> str:
    lowered = class_name.strip().lower().replace(" ", "")
    if any(k in lowered for k in RED_KEYWORDS):
        return "RED"
    if any(k in lowered for k in BLUE_KEYWORDS):
        return "BLUE"
    return "UNKNOWN"


def classify_color_hsv(
    color_bgr: np.ndarray,
    bbox_xyxy: tuple[int, int, int, int],
    cfg: VisionConfig,
) -> tuple[str, float]:
    """바운딩 박스 중앙 50% ROI의 HSV 픽셀 비율로 RED / BLUE / UNKNOWN 판별."""
    h, w = color_bgr.shape[:2]
    x1, y1, x2, y2 = bbox_xyxy
    x1 = max(0, min(w - 1, x1))
    y1 = max(0, min(h - 1, y1))
    x2 = max(x1 + 1, min(w, x2))
    y2 = max(y1 + 1, min(h, y2))

    # 테두리 배경 혼입을 줄이기 위해 내부 50% 영역만 사용
    bw = x2 - x1
    bh = y2 - y1
    mx = int(bw * 0.25)
    my = int(bh * 0.25)
    roi = color_bgr[y1 + my : max(y1 + my + 1, y2 - my), x1 + mx : max(x1 + mx + 1, x2 - mx)]
    if roi.size == 0:
        return "UNKNOWN", 0.0

    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    total = float(roi.shape[0] * roi.shape[1])

    red_mask1 = cv2.inRange(hsv, np.array(cfg.red_hsv_low_1), np.array(cfg.red_hsv_high_1))
    red_mask2 = cv2.inRange(hsv, np.array(cfg.red_hsv_low_2), np.array(cfg.red_hsv_high_2))
    red_ratio = float(np.count_nonzero(cv2.bitwise_or(red_mask1, red_mask2))) / total

    blue_mask = cv2.inRange(hsv, np.array(cfg.blue_hsv_low), np.array(cfg.blue_hsv_high))
    blue_ratio = float(np.count_nonzero(blue_mask)) / total

    if red_ratio >= cfg.hsv_color_ratio_threshold and red_ratio > blue_ratio:
        return "RED", red_ratio
    if blue_ratio >= cfg.hsv_color_ratio_threshold and blue_ratio > red_ratio:
        return "BLUE", blue_ratio
    return "UNKNOWN", max(red_ratio, blue_ratio)


def _deproject_from_frame(
    frame: RGBDFrame,
    u: int,
    v: int,
    cfg: VisionConfig,
    bbox_xyxy: tuple[int, int, int, int],
) -> tuple[tuple[float, float, float] | None, int]:
    depth_m, valid_px = extract_robust_depth_m(
        frame.depth_raw,
        u,
        v,
        depth_scale=frame.depth_scale,
        patch_radius_px=cfg.depth_patch_radius_px,
        min_depth_m=cfg.min_depth_m,
        max_depth_m=cfg.max_depth_m,
        min_valid_pixels=cfg.min_valid_depth_pixels,
        bbox_xyxy=bbox_xyxy,
    )
    if depth_m is None:
        return None, valid_px

    if frame.rs_intrinsics is not None:
        try:
            import pyrealsense2 as rs

            pt = rs.rs2_deproject_pixel_to_point(frame.rs_intrinsics, [float(u), float(v)], float(depth_m))
            return (float(pt[0]), float(pt[1]), float(pt[2])), valid_px
        except Exception:
            pass

    return deproject_pixel_to_point(frame.intrinsics, u, v, depth_m), valid_px


class YoloDepthDetector:
    """YOLO 2D 검출 결과에 정렬된 Depth를 결합해 3D 카메라 좌표(m)를 계산하는 검출기."""

    def __init__(
        self,
        cfg: VisionConfig | None = None,
        *,
        model: Any | None = None,
    ) -> None:
        self.cfg = cfg or VisionConfig()
        self._model = model
        self._allowed_classes_lower = {c.strip().lower() for c in self.cfg.allowed_classes if c.strip()}

    def _ensure_model(self) -> Any:
        if self._model is None:
            from ultralytics import YOLO

            self._model = YOLO(self.cfg.model_path)
        return self._model

    def _resolve_color_label(
        self,
        class_name: str,
        color_bgr: np.ndarray,
        bbox_xyxy: tuple[int, int, int, int],
    ) -> str:
        mode = self.cfg.color_mode.lower()
        if mode == "class":
            return classify_color_from_class_name(class_name)
        if mode == "hsv":
            label, _ = classify_color_hsv(color_bgr, bbox_xyxy, self.cfg)
            return label

        # mode == "auto": 클래스명에 색상이 있으면 우선 사용, 없으면 HSV 판별
        by_name = classify_color_from_class_name(class_name)
        if by_name != "UNKNOWN":
            return by_name
        label, _ = classify_color_hsv(color_bgr, bbox_xyxy, self.cfg)
        return label

    def _in_roi(self, u: int, v: int) -> bool:
        if self.cfg.roi_xyxy is None:
            return True
        rx1, ry1, rx2, ry2 = self.cfg.roi_xyxy
        return rx1 <= u <= rx2 and ry1 <= v <= ry2

    def detect_frame(
        self,
        frame: RGBDFrame,
        target_color: str = "ALL",
        *,
        use_hsv_fallback: bool | None = None,
        detector_mode: str | None = None,
    ) -> list[Detection3D]:
        """단일 RGB-D 프레임에서 목표 물체들의 3D 좌표를 검출합니다 (신뢰도 내림차순)."""
        wanted = normalize_target_color(target_color)
        mode = (detector_mode or self.cfg.detector_mode).lower()

        if mode == "hsv":
            detections = self._detect_hsv_fallback(frame, wanted)
            detections.sort(key=lambda d: d.confidence, reverse=True)
            return detections

        model = self._ensure_model()

        predict_kwargs: dict[str, Any] = {
            "conf": self.cfg.conf_threshold,
            "iou": self.cfg.iou_threshold,
            "verbose": False,
        }
        if self.cfg.device:
            predict_kwargs["device"] = self.cfg.device

        try:
            results = model.predict(frame.color_bgr, **predict_kwargs)
        except RuntimeError as exc:
            if "cuda" in str(exc).lower() and predict_kwargs.get("device") != "cpu":
                self.cfg.device = "cpu"
                predict_kwargs["device"] = "cpu"
                results = model.predict(frame.color_bgr, **predict_kwargs)
            else:
                raise
        detections: list[Detection3D] = []

        if results:
            res = results[0]
            names = getattr(res, "names", None) or getattr(model, "names", {})
            boxes = getattr(res, "boxes", None)
            if boxes is not None and len(boxes) > 0:
                xyxy_list = boxes.xyxy.cpu().numpy() if hasattr(boxes.xyxy, "cpu") else np.asarray(boxes.xyxy)
                conf_list = boxes.conf.cpu().numpy() if hasattr(boxes.conf, "cpu") else np.asarray(boxes.conf)
                cls_list = boxes.cls.cpu().numpy() if hasattr(boxes.cls, "cpu") else np.asarray(boxes.cls)

                for box, conf, cls_id in zip(xyxy_list, conf_list, cls_list):
                    cid = int(cls_id)
                    class_name = str(names.get(cid, cid) if isinstance(names, dict) else names[cid])
                    if self._allowed_classes_lower and class_name.lower() not in self._allowed_classes_lower:
                        continue

                    x1, y1, x2, y2 = (int(round(v)) for v in box[:4])
                    u = int(round((x1 + x2) * 0.5))
                    v = int(round((y1 + y2) * 0.5))
                    if not self._in_roi(u, v):
                        continue
                    bbox = (x1, y1, x2, y2)

                    color_label = self._resolve_color_label(class_name, frame.color_bgr, bbox)
                    if wanted != "ALL" and color_label != wanted:
                        continue

                    pt_3d, valid_px = _deproject_from_frame(frame, u, v, self.cfg, bbox)
                    if pt_3d is None:
                        continue

                    detections.append(
                        Detection3D(
                            class_name=class_name,
                            color_label=color_label,
                            confidence=float(conf),
                            bbox_xyxy=bbox,
                            center_px=(u, v),
                            x_m=pt_3d[0],
                            y_m=pt_3d[1],
                            z_m=pt_3d[2],
                            frame_id=self.cfg.frame_id,
                            source="yolo",
                            valid_depth_pixels=valid_px,
                        )
                    )

        fallback_enabled = (
            (mode == "hybrid")
            if use_hsv_fallback is None and mode in {"hybrid", "yolo"}
            else bool(use_hsv_fallback)
        )
        # hybrid/fallback 모드에서는 YOLO가 목표 색상(RED/BLUE) 물체를 찾지 못했을 때 HSV 블록 검출로 보완
        has_colored_yolo = any(d.color_label in {"RED", "BLUE"} for d in detections)
        if fallback_enabled and (not detections or (mode == "hybrid" and not has_colored_yolo)):
            hsv_dets = self._detect_hsv_fallback(frame, wanted)
            if hsv_dets:
                detections = hsv_dets

        detections.sort(key=lambda d: d.confidence, reverse=True)
        return detections

    def _detect_hsv_fallback(self, frame: RGBDFrame, wanted: str) -> list[Detection3D]:
        """커스텀 YOLO 학습 전 단색 빨강/파랑 블록 검증을 위한 HSV 보조 검출."""
        hsv = cv2.cvtColor(frame.color_bgr, cv2.COLOR_BGR2HSV)
        kernel = np.ones((3, 3), np.uint8)
        candidates: list[Detection3D] = []

        target_colors = ["RED", "BLUE"] if wanted == "ALL" else [wanted]
        for color_name in target_colors:
            if color_name == "RED":
                m1 = cv2.inRange(hsv, np.array(self.cfg.red_hsv_low_1), np.array(self.cfg.red_hsv_high_1))
                m2 = cv2.inRange(hsv, np.array(self.cfg.red_hsv_low_2), np.array(self.cfg.red_hsv_high_2))
                mask = cv2.bitwise_or(m1, m2)
            elif color_name == "BLUE":
                mask = cv2.inRange(hsv, np.array(self.cfg.blue_hsv_low), np.array(self.cfg.blue_hsv_high))
            else:
                continue

            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < self.cfg.hsv_min_area_px:
                    continue
                x, y, bw, bh = cv2.boundingRect(cnt)
                bbox = (x, y, x + bw, y + bh)
                moments = cv2.moments(cnt)
                if moments["m00"] > 1e-6:
                    u = int(round(moments["m10"] / moments["m00"]))
                    v = int(round(moments["m01"] / moments["m00"]))
                    u = max(x, min(x + bw - 1, u))
                    v = max(y, min(y + bh - 1, v))
                else:
                    u = x + bw // 2
                    v = y + bh // 2
                if not self._in_roi(u, v):
                    continue

                pt_3d, valid_px = _deproject_from_frame(frame, u, v, self.cfg, bbox)
                if pt_3d is None:
                    continue

                fill_ratio = min(1.0, float(area) / max(1.0, float(bw * bh)))
                area_score = min(1.0, float(area) / 2500.0)
                candidates.append(
                    Detection3D(
                        class_name=f"{color_name.lower()}_block",
                        color_label=color_name,
                        confidence=round(0.40 + 0.40 * area_score + 0.18 * fill_ratio, 3),
                        bbox_xyxy=bbox,
                        center_px=(u, v),
                        x_m=pt_3d[0],
                        y_m=pt_3d[1],
                        z_m=pt_3d[2],
                        frame_id=self.cfg.frame_id,
                        source="hsv_fallback",
                        valid_depth_pixels=valid_px,
                    )
                )

        return candidates

    def detect_target_stable(
        self,
        get_frame_fn: Callable[[], RGBDFrame],
        target_color: str = "ALL",
        *,
        num_frames: int | None = None,
        min_hits: int | None = None,
        use_hsv_fallback: bool | None = None,
        detector_mode: str | None = None,
    ) -> tuple[Detection3D | None, RGBDFrame | None]:
        """
        다중 프레임(기본 5프레임)에서 목표 물체를 검출하고 축별 중앙값(Median) 3D 좌표를 반환합니다.
        `/vision/detect_object` ROS 2 서비스와 검증 CLI(`s` 키 / `--headless`)가 동일 로직을 공유합니다.
        """
        n_frames = num_frames if num_frames is not None else self.cfg.stable_frames
        required_hits = min_hits if min_hits is not None else self.cfg.min_stable_hits

        collected: list[Detection3D] = []
        last_frame: RGBDFrame | None = None

        for _ in range(max(1, n_frames)):
            frame = get_frame_fn()
            last_frame = frame
            dets = self.detect_frame(
                frame,
                target_color=target_color,
                use_hsv_fallback=use_hsv_fallback,
                detector_mode=detector_mode,
            )
            if dets:
                collected.append(dets[0])

        if len(collected) < min(required_hits, n_frames):
            return None, last_frame

        return aggregate_detections_median(collected), last_frame
