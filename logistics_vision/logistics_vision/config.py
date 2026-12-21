"""비전 노드 및 카메라 검증 도구 설정."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class VisionConfig:
    # RealSense D435i 스트림 설정
    width: int = 640
    height: int = 480
    fps: int = 30
    warmup_frames: int = 15
    frame_timeout_ms: int = 3000
    frame_id: str = "camera_color_optical_frame"

    # Depth 유효 범위 및 필터링 설정 (단위: meter)
    min_depth_m: float = 0.15
    max_depth_m: float = 1.20
    depth_patch_radius_px: int = 5
    min_valid_depth_pixels: int = 5
    visual_preset: int | None = 3       # RealSense D435i HighAccuracy(3): 반사/고스트 Depth 제거
    enable_depth_filters: bool = False  # True 시 RealSense spatial_filter 적용 (홀 채움 미사용 — Z 편향 방지)

    # 다중 프레임 중앙값 안정화 설정 (DetectObject 서비스 호출 시)
    stable_frames: int = 5
    min_stable_hits: int = 2

    # 작업 영역 ROI (x1, y1, x2, y2 픽셀, None이면 전체 프레임)
    roi_xyxy: tuple[int, int, int, int] | None = None

    # 검출 모드: "hybrid" (YOLO 우선 + RED/BLUE 미검출 시 HSV 보조), "yolo", "hsv"
    detector_mode: str = "hybrid"

    # YOLO 검출 설정
    model_path: str = "yolov8n.pt"
    conf_threshold: float = 0.35
    iou_threshold: float = 0.45
    device: str | None = "cpu"  # 웹 서버 멀티스레드 환경의 CUDA 컨텍스트 충돌(cudaErrorLaunchFailure) 방지
    allowed_classes: list[str] = field(default_factory=list)

    # 색상 라벨 판별 방식: "auto" (클래스명 우선 -> HSV 보조), "class", "hsv"
    color_mode: str = "auto"

    # 커스텀 학습 전(COCO 기본 가중치 등) 단색 블록을 놓칠 때 HSV 블록 검출 보조 여부
    enable_hsv_fallback: bool = True
    hsv_min_area_px: int = 200

    # HSV 색상 임계값 (OpenCV 기준: H 0~179, S 0~255, V 0~255)
    # 실측 블록 기준 튜닝: 빨강(H≈2~5, S≈104~174), 파랑(H≈95~97, S≈134~255)
    red_hsv_low_1: tuple[int, int, int] = (0, 100, 60)
    red_hsv_high_1: tuple[int, int, int] = (12, 255, 255)
    red_hsv_low_2: tuple[int, int, int] = (165, 100, 60)
    red_hsv_high_2: tuple[int, int, int] = (179, 255, 255)
    blue_hsv_low: tuple[int, int, int] = (88, 120, 60)
    blue_hsv_high: tuple[int, int, int] = (135, 255, 255)
    hsv_color_ratio_threshold: float = 0.18
