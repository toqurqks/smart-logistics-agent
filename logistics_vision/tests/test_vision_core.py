"""하드웨어 없이 검증 가능한 `logistics_vision` 핵심 로직 자동 테스트."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

from logistics_vision.config import VisionConfig
from logistics_vision.depth_utils import (
    CameraIntrinsics,
    Detection3D,
    aggregate_detections_median,
    deproject_pixel_to_point,
    extract_robust_depth_m,
)
from logistics_vision.realsense_camera import RGBDFrame
from logistics_vision.yolo_detector import (
    YoloDepthDetector,
    classify_color_from_class_name,
    classify_color_hsv,
    normalize_target_color,
)


def _sample_intrinsics() -> CameraIntrinsics:
    return CameraIntrinsics(width=640, height=480, fx=600.0, fy=600.0, ppx=320.0, ppy=240.0)


def test_extract_robust_depth_filters_zeros_and_spikes() -> None:
    depth = np.full((480, 640), 450, dtype=np.uint16)  # 0.450 m
    # 중심 패치 안에 Depth=0 홀과 배경 스파이크(1.2m) 섞기
    depth[238:241, 318:321] = 0
    depth[242, 322] = 1200
    depth[237, 323] = 1500

    med_m, valid_px = extract_robust_depth_m(depth, 320, 240, depth_scale=0.001, patch_radius_px=5)
    assert med_m is not None
    assert abs(med_m - 0.450) < 1e-4
    assert valid_px > 50


def test_extract_robust_depth_returns_none_on_all_zero() -> None:
    depth = np.zeros((480, 640), dtype=np.uint16)
    med_m, valid_px = extract_robust_depth_m(depth, 320, 240)
    assert med_m is None
    assert valid_px == 0


def test_deproject_pixel_to_point_optical_frame() -> None:
    intr = _sample_intrinsics()
    # 중심 픽셀 -> (0, 0, z)
    x, y, z = deproject_pixel_to_point(intr, 320, 240, 0.50)
    assert abs(x) < 1e-9 and abs(y) < 1e-9 and abs(z - 0.50) < 1e-9

    # 오른쪽 +60px, 아래쪽 +30px at z=0.5m -> x=+0.05m, y=+0.025m
    x2, y2, z2 = deproject_pixel_to_point(intr, 380, 270, 0.50)
    assert abs(x2 - 0.05) < 1e-6
    assert abs(y2 - 0.025) < 1e-6
    assert abs(z2 - 0.50) < 1e-6


def test_color_classification_class_and_hsv() -> None:
    cfg = VisionConfig()
    assert classify_color_from_class_name("red_block") == "RED"
    assert classify_color_from_class_name("blue_cube") == "BLUE"
    assert classify_color_from_class_name("box") == "UNKNOWN"

    # 합성 BGR 이미지: 왼쪽 빨강 블록, 오른쪽 파랑 블록
    img = np.zeros((200, 300, 3), dtype=np.uint8)
    img[40:140, 30:130] = (20, 20, 230)   # BGR Red
    img[40:140, 170:270] = (230, 60, 20)  # BGR Blue

    red_lbl, _ = classify_color_hsv(img, (30, 40, 130, 140), cfg)
    blue_lbl, _ = classify_color_hsv(img, (170, 40, 270, 140), cfg)
    assert red_lbl == "RED"
    assert blue_lbl == "BLUE"


@dataclass
class _FakeBoxes:
    xyxy: np.ndarray
    conf: np.ndarray
    cls: np.ndarray

    def __len__(self) -> int:
        return len(self.xyxy)


@dataclass
class _FakeResult:
    boxes: _FakeBoxes
    names: dict[int, str]


class _FakeYoloModel:
    def __init__(self, results: list[_FakeResult]) -> None:
        self._results = results
        self.names = results[0].names if results else {}

    def predict(self, _img: Any, **_kwargs: Any) -> list[_FakeResult]:
        return self._results


def test_yolo_depth_detector_and_stable_median() -> None:
    cfg = VisionConfig(color_mode="auto", stable_frames=5, min_stable_hits=3)
    intr = _sample_intrinsics()

    color_bgr = np.zeros((480, 640, 3), dtype=np.uint8)
    # 빨간 물체 (bbox: 340..420, 220..300 -> center 380, 260)
    color_bgr[220:300, 340:420] = (15, 15, 235)
    # 파란 물체 (bbox: 180..260, 220..300 -> center 220, 260)
    color_bgr[220:300, 180:260] = (235, 50, 15)

    fake_result = _FakeResult(
        boxes=_FakeBoxes(
            xyxy=np.array([[340, 220, 420, 300], [180, 220, 260, 300]], dtype=np.float32),
            conf=np.array([0.92, 0.88], dtype=np.float32),
            cls=np.array([0, 0], dtype=np.float32),  # generic class "block" -> HSV로 RED/BLUE 자동 분류
        ),
        names={0: "block"},
    )
    detector = YoloDepthDetector(cfg, model=_FakeYoloModel([fake_result]))

    # 5프레임 중 1프레임에 튐(0.600m)을 섞어도 중앙값 0.450m로 안정화되어야 함
    depths_mm = [449, 450, 600, 451, 450]
    idx = {"i": 0}

    def _next_frame() -> RGBDFrame:
        d_mm = depths_mm[idx["i"]]
        idx["i"] += 1
        return RGBDFrame(
            color_bgr=color_bgr,
            depth_raw=np.full((480, 640), d_mm, dtype=np.uint16),
            depth_scale=0.001,
            intrinsics=intr,
        )

    det, _ = detector.detect_target_stable(_next_frame, target_color="RED", num_frames=5)
    assert det is not None
    assert det.color_label == "RED"
    assert det.center_px == (380, 260)
    assert abs(det.z_m - 0.450) < 0.002
    # u=380 -> +60px / 600 * 0.45 = +0.045m
    assert abs(det.x_m - 0.045) < 0.002


def test_hsv_fallback_detects_plain_blue_block_when_yolo_empty() -> None:
    cfg = VisionConfig(enable_hsv_fallback=True, hsv_min_area_px=400)
    intr = _sample_intrinsics()

    color_bgr = np.zeros((480, 640, 3), dtype=np.uint8)
    color_bgr[200:280, 280:360] = (230, 40, 10)  # Blue block centered at (320, 240)
    depth_raw = np.full((480, 640), 420, dtype=np.uint16)

    empty_result = _FakeResult(
        boxes=_FakeBoxes(xyxy=np.zeros((0, 4)), conf=np.zeros((0,)), cls=np.zeros((0,))),
        names={},
    )
    detector = YoloDepthDetector(cfg, model=_FakeYoloModel([empty_result]))
    frame = RGBDFrame(color_bgr=color_bgr, depth_raw=depth_raw, depth_scale=0.001, intrinsics=intr)

    dets = detector.detect_frame(frame, target_color="BLUE")
    assert len(dets) == 1
    assert dets[0].source == "hsv_fallback"
    assert dets[0].color_label == "BLUE"
    assert abs(dets[0].z_m - 0.420) < 0.002


def test_aggregate_detections_median_picks_dominant_and_median() -> None:
    samples = [
        Detection3D("block", "RED", 0.9, (0, 0, 10, 10), (5, 5), 0.10, -0.02, 0.45, valid_depth_pixels=20),
        Detection3D("block", "RED", 0.8, (0, 0, 10, 10), (5, 5), 0.11, -0.02, 0.46, valid_depth_pixels=22),
        Detection3D("block", "RED", 0.85, (0, 0, 10, 10), (5, 5), 0.50, -0.02, 0.99, valid_depth_pixels=18),  # spike
    ]
    agg = aggregate_detections_median(samples)
    assert agg is not None
    assert abs(agg.x_m - 0.11) < 1e-6
    assert abs(agg.z_m - 0.46) < 1e-6


def test_depth_recovers_when_center_has_hole_but_bbox_has_valid_pixels() -> None:
    depth = np.zeros((480, 640), dtype=np.uint16)
    # bbox (400..450, 80..130): 중심은 0(스테레오 홀), 외곽 내부 픽셀만 473mm 유효
    depth[85:125, 405:445] = 473
    depth[95:115, 415:435] = 0

    med_m, valid_px = extract_robust_depth_m(
        depth,
        425,
        105,
        depth_scale=0.001,
        patch_radius_px=5,
        bbox_xyxy=(400, 80, 450, 130),
    )
    assert med_m is not None
    assert abs(med_m - 0.473) < 1e-4
    assert valid_px > 100


def test_roi_filters_out_detections_outside_workspace() -> None:
    cfg = VisionConfig(detector_mode="hsv", roi_xyxy=(300, 20, 600, 300), hsv_min_area_px=300)
    intr = _sample_intrinsics()
    color_bgr = np.zeros((480, 640, 3), dtype=np.uint8)
    # ROI 밖 (좌측 파란 버튼)
    color_bgr[270:320, 50:100] = (235, 50, 15)
    # ROI 안 (바구니 안 빨간 블록)
    color_bgr[80:130, 410:460] = (20, 20, 235)
    depth_raw = np.full((480, 640), 460, dtype=np.uint16)

    detector = YoloDepthDetector(cfg)
    frame = RGBDFrame(color_bgr=color_bgr, depth_raw=depth_raw, depth_scale=0.001, intrinsics=intr)
    dets = detector.detect_frame(frame, target_color="ALL")
    assert len(dets) == 1
    assert dets[0].color_label == "RED"


def test_normalize_target_color_handles_spaces_and_korean() -> None:
    assert normalize_target_color("빨간 블록") == "RED"
    assert normalize_target_color("상품 A") == "RED"
    assert normalize_target_color("파란 블록") == "BLUE"
    assert normalize_target_color("상품 B") == "BLUE"
    assert normalize_target_color("전체") == "ALL"


def test_enable_hsv_fallback_false_is_respected_in_hybrid_mode() -> None:
    cfg = VisionConfig(detector_mode="hybrid", enable_hsv_fallback=False, hsv_min_area_px=300)
    intr = _sample_intrinsics()
    color_bgr = np.zeros((480, 640, 3), dtype=np.uint8)
    color_bgr[200:280, 280:360] = (230, 40, 10)  # Blue block
    depth_raw = np.full((480, 640), 450, dtype=np.uint16)

    empty_result = _FakeResult(
        boxes=_FakeBoxes(xyxy=np.zeros((0, 4)), conf=np.zeros((0,)), cls=np.zeros((0,))),
        names={},
    )
    detector = YoloDepthDetector(cfg, model=_FakeYoloModel([empty_result]))
    frame = RGBDFrame(color_bgr=color_bgr, depth_raw=depth_raw, depth_scale=0.001, intrinsics=intr)

    dets = detector.detect_frame(frame, target_color="BLUE")
    assert dets == []

