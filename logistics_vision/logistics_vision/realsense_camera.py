"""
Intel RealSense D435i 직접 제어 모듈 (pyrealsense2).

Color 스트림 기준으로 Depth 프레임을 정합(rs.align)하고,
카메라 내부 파라미터(intrinsics)를 이용해 픽셀 (u, v) + 깊이(m)를
`camera_color_optical_frame` 기준 3D 좌표 (x, y, z) m로 정확히 복원합니다.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

from logistics_vision.config import VisionConfig
from logistics_vision.depth_utils import (
    CameraIntrinsics,
    deproject_pixel_to_point,
    extract_robust_depth_m,
)

try:
    import pyrealsense2 as rs

    REALSENSE_AVAILABLE = True
except ImportError:
    rs = None  # type: ignore[assignment]
    REALSENSE_AVAILABLE = False


@dataclass
class RGBDFrame:
    """정합(Aligned)된 Color(BGR) + Depth(uint16 raw) 프레임 묶음."""

    color_bgr: np.ndarray        # shape (H, W, 3), uint8, OpenCV BGR
    depth_raw: np.ndarray        # shape (H, W), uint16
    depth_scale: float           # raw unit -> meter (보통 0.001)
    intrinsics: CameraIntrinsics
    rs_intrinsics: Any = None    # pyrealsense2 intrinsics 객체 (왜곡 계수 포함)
    timestamp_ms: float = 0.0


class RealSenseCamera:
    """Intel RealSense D435i RGB-D 스트림 래퍼."""

    def __init__(self, cfg: VisionConfig | None = None) -> None:
        self.cfg = cfg or VisionConfig()
        self._pipeline: Any = None
        self._align: Any = None
        self._spatial_filter: Any = None
        self._hole_filling_filter: Any = None
        self._depth_scale: float = 0.001
        self._rs_intrinsics: Any = None
        self._intrinsics: CameraIntrinsics | None = None
        self._device_info: dict[str, str] = {}
        self._started: bool = False

    @property
    def is_started(self) -> bool:
        return self._started

    @property
    def device_info(self) -> dict[str, str]:
        return dict(self._device_info)

    @property
    def intrinsics(self) -> CameraIntrinsics:
        if self._intrinsics is None:
            raise RuntimeError("카메라가 시작되지 않았습니다. 먼저 start()를 호출하세요.")
        return self._intrinsics

    @staticmethod
    def list_connected_devices() -> list[dict[str, str]]:
        """현재 USB로 연결된 RealSense 장치 목록을 조회합니다."""
        if not REALSENSE_AVAILABLE:
            return []
        ctx = rs.context()
        devices = []
        for dev in ctx.query_devices():
            info: dict[str, str] = {}
            for key, info_enum in (
                ("name", rs.camera_info.name),
                ("serial_number", rs.camera_info.serial_number),
                ("firmware_version", rs.camera_info.firmware_version),
                ("usb_type", rs.camera_info.usb_type_descriptor),
            ):
                if dev.supports(info_enum):
                    info[key] = dev.get_info(info_enum)
            devices.append(info)
        return devices

    def start(self) -> None:
        if self._started:
            return
        if not REALSENSE_AVAILABLE:
            raise RuntimeError(
                "pyrealsense2가 설치되어 있지 않습니다. `pip install pyrealsense2`로 설치하세요."
            )

        devices = self.list_connected_devices()
        if not devices:
            raise RuntimeError(
                "연결된 RealSense 카메라를 찾을 수 없습니다.\n"
                "  1) USB 3.0 포트/케이블 연결 상태를 확인하세요.\n"
                "  2) 터미널에서 `rs-enumerate-devices --compact`로 장치 인식을 확인하세요."
            )
        self._device_info = devices[0]

        pipeline = rs.pipeline()
        rs_cfg = rs.config()
        rs_cfg.enable_stream(
            rs.stream.color,
            self.cfg.width,
            self.cfg.height,
            rs.format.bgr8,
            self.cfg.fps,
        )
        rs_cfg.enable_stream(
            rs.stream.depth,
            self.cfg.width,
            self.cfg.height,
            rs.format.z16,
            self.cfg.fps,
        )

        profile = pipeline.start(rs_cfg)
        depth_sensor = profile.get_device().first_depth_sensor()
        if self.cfg.visual_preset is not None and depth_sensor.supports(rs.option.visual_preset):
            try:
                depth_sensor.set_option(rs.option.visual_preset, float(self.cfg.visual_preset))
            except Exception:
                pass
        self._depth_scale = float(depth_sensor.get_depth_scale())

        color_stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
        rs_intr = color_stream.get_intrinsics()
        self._rs_intrinsics = rs_intr
        self._intrinsics = CameraIntrinsics(
            width=int(rs_intr.width),
            height=int(rs_intr.height),
            fx=float(rs_intr.fx),
            fy=float(rs_intr.fy),
            ppx=float(rs_intr.ppx),
            ppy=float(rs_intr.ppy),
        )

        self._pipeline = pipeline
        self._align = rs.align(rs.stream.color)
        if self.cfg.enable_depth_filters:
            self._spatial_filter = rs.spatial_filter()
            self._spatial_filter.set_option(rs.option.holes_fill, 0)  # 배경 깊이 침범(Z 편향) 방지
        self._started = True

        # 자동 노출/화이트밸런스 안정화를 위한 초기 워밍업 프레임 폐기
        for _ in range(max(0, self.cfg.warmup_frames)):
            self._pipeline.wait_for_frames(self.cfg.frame_timeout_ms)

    def stop(self) -> None:
        if self._pipeline is not None and self._started:
            try:
                self._pipeline.stop()
            except Exception:
                pass
        self._started = False
        self._pipeline = None
        self._align = None

    def __enter__(self) -> RealSenseCamera:
        self.start()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.stop()

    def get_aligned_frame(self) -> RGBDFrame:
        """Color 좌표계에 정렬된 RGB + Depth 프레임을 반환합니다."""
        if not self._started or self._pipeline is None or self._align is None:
            raise RuntimeError("카메라가 시작되지 않았습니다. 먼저 start()를 호출하세요.")

        frames = self._pipeline.wait_for_frames(self.cfg.frame_timeout_ms)
        aligned = self._align.process(frames)
        color_frame = aligned.get_color_frame()
        depth_frame = aligned.get_depth_frame()
        if not color_frame or not depth_frame:
            raise RuntimeError("정렬된 Color/Depth 프레임을 가져오지 못했습니다.")

        if self.cfg.enable_depth_filters and self._spatial_filter is not None:
            depth_frame = self._spatial_filter.process(depth_frame)

        color_bgr = np.asanyarray(color_frame.get_data()).copy()
        depth_raw = np.asanyarray(depth_frame.get_data()).copy()
        return RGBDFrame(
            color_bgr=color_bgr,
            depth_raw=depth_raw,
            depth_scale=self._depth_scale,
            intrinsics=self.intrinsics,
            rs_intrinsics=self._rs_intrinsics,
            timestamp_ms=float(color_frame.get_timestamp()),
        )

    def pixel_to_3d(
        self,
        frame: RGBDFrame,
        u: int,
        v: int,
        *,
        bbox_xyxy: tuple[int, int, int, int] | None = None,
    ) -> tuple[tuple[float, float, float] | None, int]:
        """
        픽셀 (u, v) 위치의 중앙값 Depth를 추출하고 3D 좌표 (x, y, z) m를 반환합니다.
        pyrealsense2 intrinsics가 있으면 왜곡 보정이 포함된 SDK 함수를 우선 사용합니다.
        """
        depth_m, valid_px = extract_robust_depth_m(
            frame.depth_raw,
            u,
            v,
            depth_scale=frame.depth_scale,
            patch_radius_px=self.cfg.depth_patch_radius_px,
            min_depth_m=self.cfg.min_depth_m,
            max_depth_m=self.cfg.max_depth_m,
            min_valid_pixels=self.cfg.min_valid_depth_pixels,
            bbox_xyxy=bbox_xyxy,
        )
        if depth_m is None:
            return None, valid_px

        if REALSENSE_AVAILABLE and frame.rs_intrinsics is not None:
            pt = rs.rs2_deproject_pixel_to_point(frame.rs_intrinsics, [float(u), float(v)], float(depth_m))
            return (float(pt[0]), float(pt[1]), float(pt[2])), valid_px

        return deproject_pixel_to_point(frame.intrinsics, u, v, depth_m), valid_px
