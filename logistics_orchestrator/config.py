"""
중앙 관제 서버 전역 설정 파일.

Mock 모드와 ROS 2 실제 장비 모드를 설정값만으로 전환할 수 있습니다.
환경 변수 또는 이 파일의 기본값을 수정하여 제어합니다.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, field


def _env_bool(name: str, default: bool) -> bool:
    raw = os.getenv(name)
    if raw is None:
        return default
    return raw.strip().lower() in {"1", "true", "yes", "on"}


def _env_float(name: str, default: float) -> float:
    raw = os.getenv(name)
    if raw is None:
        return default
    try:
        return float(raw)
    except ValueError:
        return default


def _env_roi(name: str, default: tuple[int, int, int, int] | None = None) -> tuple[int, int, int, int] | None:
    raw = os.getenv(name)
    if not raw:
        return default
    parts = [p.strip() for p in raw.split(",")]
    if len(parts) != 4:
        return default
    try:
        x1, y1, x2, y2 = (int(p) for p in parts)
        if x2 > x1 and y2 > y1:
            return (x1, y1, x2, y2)
    except ValueError:
        pass
    return default


@dataclass
class ServerConfig:
    # =========================================================================
    # 1. 장비 통신 모드 설정 (Mock <-> RealSense 직접 <-> ROS 2 전환 스위치)
    #    - "mock"      : 실제 기기 없이 가상 시뮬레이션으로 테스트
    #    - "realsense" : (vision 전용) 로컬 RealSense D435i + YOLO/HSV 직접 연결
    #    - "ros2"      : 실제 ROS 2 Humble (rclpy) Service/Action 노드로 통신
    #    장비별 모드를 개별 지정할 수 있어, Vision/Dobot만 먼저 붙이고 나머지는 Mock으로
    #    두는 등 단계별 통합 테스트가 가능합니다.
    # =========================================================================
    default_adapter_mode: str = field(
        default_factory=lambda: os.getenv("ADAPTER_MODE", "auto").lower()
    )
    vision_mode: str | None = field(default_factory=lambda: os.getenv("VISION_MODE"))
    dobot_mode: str | None = field(default_factory=lambda: os.getenv("DOBOT_MODE"))
    rail_mode: str | None = field(default_factory=lambda: os.getenv("RAIL_MODE"))
    soarm_mode: str | None = field(default_factory=lambda: os.getenv("SOARM_MODE"))
    turtlebot_mode: str | None = field(default_factory=lambda: os.getenv("TURTLEBOT_MODE"))

    # 로컬 RealSense 비전 어댑터 설정 (`VISION_MODE=realsense`일 때 사용)
    vision_detector_mode: str = field(
        default_factory=lambda: os.getenv("VISION_DETECTOR_MODE", "hybrid").lower()
    )
    vision_model_path: str = field(
        default_factory=lambda: os.getenv("VISION_MODEL_PATH", "../logistics_vision/yolov8n.pt")
    )
    vision_roi_xyxy: tuple[int, int, int, int] | None = field(
        default_factory=lambda: _env_roi("VISION_ROI", None)
    )
    vision_stable_frames: int = field(
        default_factory=lambda: int(os.getenv("VISION_STABLE_FRAMES", "5"))
    )
    vision_device: str = field(
        default_factory=lambda: os.getenv("VISION_DEVICE", "cpu")
    )

    # 로컬 Dobot Magician USB Serial 설정 (`DOBOT_MODE=magician`일 때 사용)
    dobot_port: str | None = field(default_factory=lambda: os.getenv("DOBOT_PORT"))
    dobot_velocity_ratio: float = field(
        default_factory=lambda: _env_float("DOBOT_VELOCITY_RATIO", 45.0)
    )
    dobot_tool: str = field(
        default_factory=lambda: os.getenv("DOBOT_TOOL", "suction").lower()
    )
    dobot_tool_radial_offset_mm: float = field(
        default_factory=lambda: _env_float("DOBOT_SUCTION_OFFSET_MM", 59.7)
    )
    dobot_movec_fallback_policy: str = field(
        default_factory=lambda: os.getenv("DOBOT_MOVEC_FALLBACK_POLICY", "movej").strip().lower()
    )

    # Raspberry Pi 5 컨베이어 벨트 TCP 직접 제어 설정 (`RAIL_MODE=tcp`일 때 사용)
    rail_tcp_host: str = field(
        default_factory=lambda: os.getenv("RAIL_TCP_HOST", "192.168.110.137").strip()
    )
    rail_tcp_port: int = field(
        default_factory=lambda: int(os.getenv("RAIL_TCP_PORT", "5005"))
    )
    rail_transfer_duration_sec: float = field(
        default_factory=lambda: _env_float("RAIL_TRANSFER_SEC", 4.0)
    )
    rail_direction: str = field(
        default_factory=lambda: os.getenv("RAIL_DIRECTION", "CCW").strip().upper()
    )

    # RoboDK 디지털 트윈 (`BlockFactory.rdk`) 실시간 연동 설정
    robodk_enabled: str = field(
        default_factory=lambda: os.getenv("ROBODK_ENABLED", "auto").strip().lower()
    )
    robodk_sync_mode: str = field(
        default_factory=lambda: os.getenv("ROBODK_SYNC_MODE", "scripted").strip().lower()
    )
    robodk_waffle_odom_topic: str = field(
        default_factory=lambda: os.getenv("ROBODK_WAFFLE_ODOM_TOPIC", "/odom").strip()
    )
    robodk_host: str = field(
        default_factory=lambda: os.getenv("ROBODK_HOST", "127.0.0.1").strip()
    )
    robodk_port: int = field(
        default_factory=lambda: int(os.getenv("ROBODK_PORT", "0"))
    )
    robodk_station_path: str = field(
        default_factory=lambda: os.getenv(
            "ROBODK_STATION_PATH",
            "/home/ssafy/Downloads/BlockFactory/BlockFactory.rdk",
        ).strip()
    )
    robodk_python_path: str = field(
        default_factory=lambda: os.getenv("ROBODK_PYTHON_PATH", "/RoboDK/Python").strip()
    )
    robodk_tick_sec: float = field(
        default_factory=lambda: _env_float("ROBODK_TICK_SEC", 0.035)
    )

    # =========================================================================
    # 2. 공정 옵션 설정
    # =========================================================================
    # TurtleBot 운반 단계(STEP 06) 활성화 여부 (False면 SO-ARM 분류 완료 시 COMPLETED)
    enable_turtlebot_step: bool = field(
        default_factory=lambda: _env_bool("ENABLE_TURTLEBOT_STEP", True)
    )

    # =========================================================================
    # 3. 단계별 타임아웃 (초) — 장애 발생 시 무한 대기 방지
    # =========================================================================
    timeout_detect_sec: float = field(default_factory=lambda: _env_float("TIMEOUT_DETECT_SEC", 10.0))
    timeout_dobot_sec: float = field(default_factory=lambda: _env_float("TIMEOUT_DOBOT_SEC", 45.0))
    timeout_rail_sec: float = field(default_factory=lambda: _env_float("TIMEOUT_RAIL_SEC", 25.0))
    timeout_soarm_sec: float = field(default_factory=lambda: _env_float("TIMEOUT_SOARM_SEC", 45.0))
    timeout_turtlebot_sec: float = field(default_factory=lambda: _env_float("TIMEOUT_TURTLEBOT_SEC", 180.0))

    # =========================================================================
    # 4. 고정 목표 좌표 (단위: m / rad, PDF 10페이지 공통 좌표 계약 준수)
    #    [TODO: USER_FILL] 실제 하드웨어 배치 후 실측 좌표로 교체하세요.
    # =========================================================================
    # Dobot이 물체를 내려놓을 컨베이어 레일 시작점 좌표 (dobot_base_frame 기준, 단위: m)
    rail_drop_pose_m: dict[str, float] = field(
        default_factory=lambda: {
            "x": 0.2755,   # 실측 Dobot -> 레일 시작점 X (m, 275.47mm)
            "y": -0.0236,  # 실측 Dobot -> 레일 시작점 Y (m, -23.60mm)
            "z": 0.0213,   # 실측 Dobot -> 레일 시작점 Z (m, 21.34mm)
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": 0.0,
        }
    )

    # TurtleBot 실측 출발점(start) 및 SO-ARM 도착점(goal) 좌표 (`Odom_AMCL_Kit/routes.yaml`, map 프레임, m/rad)
    turtlebot_home_pose_m: dict[str, float] = field(
        default_factory=lambda: {
            "x": -0.0477,
            "y": 0.0480,
            "z": 0.000,
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": -0.0099,
        }
    )
    turtlebot_dock_b_pose_m: dict[str, float] = field(
        default_factory=lambda: {
            "x": -0.1731,
            "y": -0.5693,
            "z": 0.000,
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": 0.5607,
        }
    )

    # 음성 / LLM (`factory_voice`) 설정
    voice_llm_mode: str = field(
        default_factory=lambda: os.getenv("VOICE_LLM_MODE", "auto").strip().lower()
    )
    voice_llm_model: str = field(
        default_factory=lambda: (
            os.getenv("VOICE_LLM_MODEL") or os.getenv("FACTORY_QWEN_MODEL") or "qwen3.5:35b"
        ).strip()
    )

    # =========================================================================
    # 5. ROS 2 인터페이스 이름 (PDF 9~10페이지 설계안 기준)
    #    [TODO: TEAM_INTEGRATION] 팀 합의에 따라 토픽/서비스/액션명이 바뀌면 여기서 일괄 수정
    # =========================================================================
    ros2_node_name: str = "factory_coordinator_web_bridge"
    ros2_voice_submit_service: str = "/mock/factory/submit_sort_job"
    ros2_vision_service: str = "/vision/detect_object"
    ros2_vision_image_topic: str = "/vision/annotated/compressed"
    ros2_dobot_action: str = "/dobot/pick_place"
    ros2_dobot_pose_topic: str = "/dobot/pose"
    ros2_dobot_home_service: str = "/dobot/home"
    ros2_dobot_suction_service: str = "/dobot/suction"
    ros2_dobot_estop_service: str = "/dobot/emergency_stop"
    ros2_rail_action: str = "/rail/transfer"
    ros2_rail_start_service: str = "/rail/start"
    ros2_rail_stop_service: str = "/rail/stop"
    ros2_rail_status_service: str = "/rail/status"
    ros2_rail_servo_topic: str = "/rail/servo_angle"
    ros2_soarm_action: str = "/soarm/sort"
    ros2_turtlebot_action: str = "/turtlebot/deliver"
    ros2_turtlebot_status_service: str = "/turtlebot/status"
    ros2_turtlebot_check_service: str = "/turtlebot/check"
    ros2_turtlebot_align_service: str = "/turtlebot/align_a"
    ros2_turtlebot_stop_service: str = "/turtlebot/stop"

    # =========================================================================
    # 6. 웹 서버 호스트/포트
    # =========================================================================
    host: str = field(default_factory=lambda: os.getenv("SERVER_HOST", "0.0.0.0"))
    port: int = field(default_factory=lambda: int(os.getenv("SERVER_PORT", "8000")))

    def mode_for(self, device: str) -> str:
        specific = getattr(self, f"{device}_mode", None)
        return (specific or self.default_adapter_mode).lower()


settings = ServerConfig()
