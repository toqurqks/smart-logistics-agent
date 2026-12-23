"""
Depth 이미지에서 노이즈/0값을 제거한 안정적 거리 추출 및 3D 좌표 복원 유틸리티.

pyrealsense2 / rclpy 의존성이 없는 순수 NumPy 모듈이므로
하드웨어가 연결되지 않은 환경에서도 단위 테스트가 가능합니다.
"""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass, field
from typing import Sequence

import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    """카메라 내부 파라미터 (pinhole / RealSense color intrinsics 호환)."""

    width: int
    height: int
    fx: float
    fy: float
    ppx: float
    ppy: float


@dataclass
class Detection3D:
    """검출된 단일 객체의 2D 바운딩 박스 + 3D 카메라 좌표(m)."""

    class_name: str
    color_label: str  # "RED", "BLUE", "UNKNOWN"
    confidence: float
    bbox_xyxy: tuple[int, int, int, int]  # (x1, y1, x2, y2)
    center_px: tuple[int, int]  # (u, v)
    x_m: float
    y_m: float
    z_m: float
    frame_id: str = "camera_color_optical_frame"
    source: str = "yolo"  # "yolo" 또는 "hsv_fallback"
    valid_depth_pixels: int = 0
    extra: dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {
            "class_name": self.class_name,
            "color_label": self.color_label,
            "confidence": round(float(self.confidence), 4),
            "bbox_xyxy": list(self.bbox_xyxy),
            "center_px": list(self.center_px),
            "pose_m": {
                "x": round(float(self.x_m), 4),
                "y": round(float(self.y_m), 4),
                "z": round(float(self.z_m), 4),
                "frame_id": self.frame_id,
            },
            "pose_mm": {
                "x_mm": round(float(self.x_m) * 1000.0, 1),
                "y_mm": round(float(self.y_m) * 1000.0, 1),
                "z_mm": round(float(self.z_m) * 1000.0, 1),
            },
            "source": self.source,
            "valid_depth_pixels": self.valid_depth_pixels,
        }


def extract_robust_depth_m(
    depth_image: np.ndarray,
    u: int,
    v: int,
    *,
    depth_scale: float = 0.001,
    patch_radius_px: int = 5,
    min_depth_m: float = 0.15,
    max_depth_m: float = 2.00,
    min_valid_pixels: int = 5,
    bbox_xyxy: tuple[int, int, int, int] | None = None,
) -> tuple[float | None, int]:
    """
    픽셀 (u, v) 주변 패치에서 0값 및 유효 범위 이탈 노이즈를 제거한 뒤 중앙값 깊이(m)를 반환합니다.

    bbox_xyxy가 주어지면 패치 크기를 바운딩 박스 내부(중앙 40%)로 자동 제한해
    작은 물체 바깥의 바닥/배경 깊이가 섞이는 문제를 방지합니다.
    """
    h, w = depth_image.shape[:2]
    if not (0 <= u < w and 0 <= v < h):
        return None, 0

    rx = patch_radius_px
    ry = patch_radius_px
    if bbox_xyxy is not None:
        x1, y1, x2, y2 = bbox_xyxy
        bw = max(1, x2 - x1)
        bh = max(1, y2 - y1)
        rx = min(patch_radius_px, max(1, int(bw * 0.2)))
        ry = min(patch_radius_px, max(1, int(bh * 0.2)))

    x_start = max(0, u - rx)
    x_end = min(w, u + rx + 1)
    y_start = max(0, v - ry)
    y_end = min(h, v + ry + 1)

    patch = depth_image[y_start:y_end, x_start:x_end].astype(np.float64) * depth_scale
    valid = patch[np.isfinite(patch) & (patch >= min_depth_m) & (patch <= max_depth_m)]

    # 패치 자체가 작은 경우(예: 3x3) 최소 유효 픽셀 기준을 패치 면적에 맞춰 완화
    effective_min = min(min_valid_pixels, max(1, patch.size // 3))

    # 중심부에 Depth=0 스테레오 음영 홀이 생긴 경우, bbox 내부(75% -> 100%)로 점진 확장해 복구
    used_bbox_fallback = False
    if valid.size < effective_min and bbox_xyxy is not None:
        x1, y1, x2, y2 = bbox_xyxy
        bw = max(1, x2 - x1)
        bh = max(1, y2 - y1)
        for margin_ratio in (0.12, 0.0):
            mx = int(bw * margin_ratio)
            my = int(bh * margin_ratio)
            bx1 = max(0, x1 + mx)
            by1 = max(0, y1 + my)
            bx2 = min(w, max(bx1 + 1, x2 - mx))
            by2 = min(h, max(by1 + 1, y2 - my))
            region = depth_image[by1:by2, bx1:bx2].astype(np.float64) * depth_scale
            cand = region[np.isfinite(region) & (region >= min_depth_m) & (region <= max_depth_m)]
            if cand.size >= min_valid_pixels:
                valid = cand
                effective_min = min_valid_pixels
                used_bbox_fallback = True
                break

    if valid.size < effective_min:
        return None, int(valid.size)

    # 확장 bbox 폴백 시 배경(바구니 바닥) 깊이가 더 깊게 섞이는 편향을 막기 위해 가까운 표면(35%) 기준 필터링
    if used_bbox_fallback:
        coarse_ref = float(np.percentile(valid, 35))
        inliers = valid[np.abs(valid - coarse_ref) <= 0.025]
        final_med = float(np.median(inliers)) if inliers.size >= effective_min else coarse_ref
        return final_med, int(valid.size)

    # 1차 중앙값 주변의 극단적 이상치(배경 스파이크 등, ±3cm 이상) 제거 후 재계산
    coarse_med = float(np.median(valid))
    inliers = valid[np.abs(valid - coarse_med) <= 0.03]
    final_med = float(np.median(inliers)) if inliers.size >= effective_min else coarse_med
    return final_med, int(valid.size)


def deproject_pixel_to_point(
    intrinsics: CameraIntrinsics,
    u: float,
    v: float,
    depth_m: float,
) -> tuple[float, float, float]:
    """
    Pinhole 카메라 모델로 픽셀 (u, v) + 깊이(m)를 카메라 광학 좌표계 3D 좌표(x, y, z) m로 변환.
    RealSense SDK의 `rs2_deproject_pixel_to_point` (무왜곡/정렬 프레임)와 동일한 좌표계 정의를 따릅니다:
      +X: 오른쪽, +Y: 아래쪽, +Z: 카메라 전방(깊이)
    """
    if not math.isfinite(depth_m) or depth_m <= 0.0:
        raise ValueError(f"유효하지 않은 depth_m 값입니다: {depth_m}")
    x_m = (float(u) - intrinsics.ppx) / intrinsics.fx * depth_m
    y_m = (float(v) - intrinsics.ppy) / intrinsics.fy * depth_m
    z_m = float(depth_m)
    return x_m, y_m, z_m


def aggregate_detections_median(
    samples: Sequence[Detection3D],
) -> Detection3D | None:
    """
    여러 프레임에서 수집된 동일 목표 객체 검출 결과를 축별 중앙값(Median)으로 안정화합니다.
    조명 반사나 일시적 Depth 튐(spike)을 강하게 억제합니다.
    """
    if not samples:
        return None

    xs = [s.x_m for s in samples]
    ys = [s.y_m for s in samples]
    zs = [s.z_m for s in samples]
    confs = [s.confidence for s in samples]

    med_x = float(np.median(xs))
    med_y = float(np.median(ys))
    med_z = float(np.median(zs))

    # 중앙값 좌표에 가장 가까운 프레임을 대표 메타데이터(bbox, center)로 선택
    best_idx = min(
        range(len(samples)),
        key=lambda i: (samples[i].x_m - med_x) ** 2
        + (samples[i].y_m - med_y) ** 2
        + (samples[i].z_m - med_z) ** 2,
    )
    rep = samples[best_idx]

    dominant_color = Counter(s.color_label for s in samples).most_common(1)[0][0]
    dominant_class = Counter(s.class_name for s in samples).most_common(1)[0][0]

    return Detection3D(
        class_name=dominant_class,
        color_label=dominant_color,
        confidence=float(np.mean(confs)),
        bbox_xyxy=rep.bbox_xyxy,
        center_px=rep.center_px,
        x_m=med_x,
        y_m=med_y,
        z_m=med_z,
        frame_id=rep.frame_id,
        source=rep.source,
        valid_depth_pixels=int(np.median([s.valid_depth_pixels for s in samples])),
        extra={
            "samples": float(len(samples)),
            "std_x_mm": round(float(np.std(xs)) * 1000.0, 2),
            "std_y_mm": round(float(np.std(ys)) * 1000.0, 2),
            "std_z_mm": round(float(np.std(zs)) * 1000.0, 2),
        },
    )
