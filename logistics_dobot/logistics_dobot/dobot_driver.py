"""
Dobot Magician USB Serial 통신 드라이버 (공식 Communication Protocol V1.1.5).

외부 비공식 SDK(pydobot 등) 의존 없이 `pyserial`만으로 안정적으로 동작합니다:
- `GetPose` (ID=10): 현재 (X, Y, Z, R, J1~J4) mm/deg 실시간 읽기 (캘리브레이션 티칭 자동화)
- `SetPTPCmd` (ID=84): `MOVJ_XYZ(1)` / `MOVL_XYZ(2)` / `JUMP_XYZ(0)` 정밀 제어
- `SetARCParams` (ID=100) / `SetARCCmd` (ID=101): `MoveC` 원호 보간 이동 제어
- `SetEndEffectorSuctionCup` (ID=62) / `SetEndEffectorGripper` (ID=63): 흡착컵·그리퍼 제어
- `SetWAITCmd` (ID=110) / `GetQueuedCmdCurrentIndex` (ID=246): 큐 완료 동기 대기
- `SetQueuedCmdForceStopExec` (ID=242) + `SetQueuedCmdClear` (ID=245): 하드웨어 즉시 비상 정지
"""

from __future__ import annotations

import math
import struct
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from enum import IntEnum
from typing import Any

import serial
import serial.tools.list_ports

HEADER = b"\xaa\xaa"

# Dobot Magician 공식 흡착컵 반경 오프셋 (손목 플랜지 -> 흡착컵 중심, mm)
DOBOT_SUCTION_CUP_OFFSET_MM = 59.7

# Dobot Magician Protocol V1.1.5 Message IDs
MSG_GET_DEVICE_SN = 0
MSG_GET_DEVICE_NAME = 1
MSG_GET_POSE = 10
MSG_GET_ALARMS_STATE = 20
MSG_CLEAR_ALL_ALARMS = 20
MSG_SET_HOME_CMD = 31
MSG_GET_END_EFFECTOR_PARAMS = 60
MSG_SET_END_EFFECTOR_SUCTION = 62
MSG_SET_END_EFFECTOR_GRIPPER = 63
MSG_SET_PTP_JOINT_PARAMS = 80
MSG_SET_PTP_COORD_PARAMS = 81
MSG_SET_PTP_JUMP_PARAMS = 82
MSG_SET_PTP_COMMON_PARAMS = 83
MSG_SET_PTP_CMD = 84
MSG_SET_ARC_PARAMS = 100
MSG_SET_ARC_CMD = 101
MSG_SET_WAIT_CMD = 110
MSG_SET_QUEUED_CMD_START_EXEC = 240
MSG_SET_QUEUED_CMD_STOP_EXEC = 241
MSG_SET_QUEUED_CMD_FORCE_STOP_EXEC = 242
MSG_SET_QUEUED_CMD_CLEAR = 245
MSG_GET_QUEUED_CMD_CURRENT_INDEX = 246

# Ctrl bit flags: bit0=rw (0=read, 1=write), bit1=isQueued (0=immediate, 1=queued)
CTRL_READ = 0x00
CTRL_WRITE = 0x01
CTRL_WRITE_QUEUED = 0x03

# 흔한 Dobot Magician / Magician Lite USB-Serial VID:PID
KNOWN_DOBOT_VID_PIDS: set[tuple[int, int]] = {
    (0x1A86, 0x55D4),  # WCH CH9102 / CH343 (Dobot Magician 신형)
    (0x1A86, 0x7523),  # WCH CH340
    (0x10C4, 0xEA60),  # Silicon Labs CP210x (Dobot Magician 구형)
    (0x0403, 0x6001),  # FTDI FT232
}

VALID_MOVEC_FALLBACK_POLICIES: tuple[str, ...] = ("movej", "stop")


class DobotAlarmError(RuntimeError):
    """Dobot Magician 하드웨어 알람 상태 감지 시 발생하는 예외."""

    def __init__(self, message: str, alarm_codes: list[int] | None = None) -> None:
        super().__init__(message)
        self.alarm_codes: list[int] = list(alarm_codes or [])


def parse_alarm_codes(alarms_bytes: bytes) -> list[int]:
    """`GetAlarmsState` 16바이트 비트마스크를 활성 알람 코드 정수 리스트로 변환합니다."""
    codes: list[int] = []
    for byte_idx, val in enumerate(alarms_bytes):
        if val == 0:
            continue
        for bit in range(8):
            if val & (1 << bit):
                codes.append(byte_idx * 8 + bit)
    return codes


class PTPMode(IntEnum):
    JUMP_XYZ = 0
    MOVJ_XYZ = 1
    MOVL_XYZ = 2
    JUMP_ANGLE = 3
    MOVJ_ANGLE = 4
    MOVL_ANGLE = 5
    MOVJ_INC = 6
    MOVL_INC = 7


@dataclass(frozen=True)
class DobotPose:
    x_mm: float
    y_mm: float
    z_mm: float
    r_deg: float
    j1_deg: float
    j2_deg: float
    j3_deg: float
    j4_deg: float

    def to_dict(self) -> dict[str, float]:
        return {
            "x_mm": round(self.x_mm, 2),
            "y_mm": round(self.y_mm, 2),
            "z_mm": round(self.z_mm, 2),
            "r_deg": round(self.r_deg, 2),
            "j1_deg": round(self.j1_deg, 2),
            "j2_deg": round(self.j2_deg, 2),
            "j3_deg": round(self.j3_deg, 2),
            "j4_deg": round(self.j4_deg, 2),
        }


def compute_checksum(payload: bytes) -> int:
    """Dobot V1.1.5 2의 보수 체크섬 계산 (payload = [id, ctrl, params...])."""
    return (256 - (sum(payload) % 256)) % 256


def build_packet(msg_id: int, ctrl: int = CTRL_READ, params: bytes = b"") -> bytes:
    """Dobot Magician 직렬 통신 패킷 생성: [0xAA, 0xAA, len, id, ctrl, params..., checksum]."""
    payload = bytes([msg_id & 0xFF, ctrl & 0xFF]) + params
    cksum = compute_checksum(payload)
    return HEADER + bytes([len(payload)]) + payload + bytes([cksum])


def parse_packet_bytes(raw: bytes) -> tuple[int, int, bytes]:
    """전체 패킷 바이트 검증 및 (msg_id, ctrl, params) 파싱."""
    if len(raw) < 6 or raw[:2] != HEADER:
        raise ValueError("유효하지 않은 Dobot 패킷 헤더입니다.")
    length = raw[2]
    if len(raw) != length + 4:
        raise ValueError(f"패킷 길이 불일치: expected={length + 4}, got={len(raw)}")
    payload = raw[3 : 3 + length]
    cksum = raw[3 + length]
    expected = compute_checksum(payload)
    if cksum != expected:
        raise ValueError(f"체크섬 불일치: got={cksum}, expected={expected}")
    return payload[0], payload[1], payload[2:]


def find_dobot_serial_port(preferred_port: str | None = None) -> str | None:
    """연결된 Dobot Magician 시리얼 포트를 자동 탐색합니다."""
    if preferred_port and preferred_port.strip() and preferred_port.strip().lower() != "auto":
        return preferred_port.strip()

    ports = list(serial.tools.list_ports.comports())
    # 1순위: 알려진 USB-Serial VID:PID 일치 포트
    for p in ports:
        if p.vid is not None and p.pid is not None and (p.vid, p.pid) in KNOWN_DOBOT_VID_PIDS:
            return p.device
    # 2순위: /dev/ttyACM* 또는 /dev/ttyUSB*
    for p in ports:
        if "ttyACM" in p.device or "ttyUSB" in p.device:
            return p.device
    return None


def flange_to_tip_xy(x_mm: float, y_mm: float, radial_offset_mm: float) -> tuple[float, float]:
    """Dobot 손목 플랜지 (x, y) -> 흡착컵 끝단 (x_tip, y_tip) 변환 (J1 방위각 유지)."""
    if abs(radial_offset_mm) < 1e-6 or (abs(x_mm) < 1e-6 and abs(y_mm) < 1e-6):
        return x_mm, y_mm
    j1 = math.atan2(y_mm, x_mm)
    return x_mm + radial_offset_mm * math.cos(j1), y_mm + radial_offset_mm * math.sin(j1)


def tip_to_flange_xy(x_tip_mm: float, y_tip_mm: float, radial_offset_mm: float) -> tuple[float, float]:
    """흡착컵 끝단 목표 (x_tip, y_tip) -> Dobot 펌웨어 명령용 손목 플랜지 (x, y) 역변환."""
    if abs(radial_offset_mm) < 1e-6 or (abs(x_tip_mm) < 1e-6 and abs(y_tip_mm) < 1e-6):
        return x_tip_mm, y_tip_mm
    r_tip = math.hypot(x_tip_mm, y_tip_mm)
    if r_tip <= radial_offset_mm + 20.0:
        raise ValueError(
            f"목표 흡착컵 반경({r_tip:.1f}mm)이 Dobot 최소 도달 반경보다 작습니다."
        )
    j1 = math.atan2(y_tip_mm, x_tip_mm)
    return x_tip_mm - radial_offset_mm * math.cos(j1), y_tip_mm - radial_offset_mm * math.sin(j1)


def compute_arc_cir_point(
    start_x_mm: float,
    start_y_mm: float,
    end_x_mm: float,
    end_y_mm: float,
    z_mm: float,
    start_r_deg: float = 0.0,
    end_r_deg: float = 0.0,
    *,
    min_chord_mm: float = 5.0,
    min_sagitta_mm: float = 3.0,
) -> tuple[float, float, float, float] | None:
    """
    Dobot `MoveC` (`SetARCCmd`)용 중간 경유점(`cirPoint`)을 계산합니다.

    베이스(0,0) 기준 극좌표(반경·방위각) 중간점을 사용해 내부 데드존을 회피하며,
    거의 직선(반경 방향) 이동인 경우에도 3점이 공선이 되지 않도록 수직 방향 보정량을 부여합니다.
    현 길이가 `min_chord_mm` 미만이면 `None`을 반환합니다 (`MoveL` 폴백용).
    """
    vx = float(end_x_mm) - float(start_x_mm)
    vy = float(end_y_mm) - float(start_y_mm)
    chord = math.hypot(vx, vy)
    if chord < min_chord_mm:
        return None

    r1 = math.hypot(float(start_x_mm), float(start_y_mm))
    r2 = math.hypot(float(end_x_mm), float(end_y_mm))
    a1 = math.atan2(float(start_y_mm), float(start_x_mm))
    a2 = math.atan2(float(end_y_mm), float(end_x_mm))
    da = math.atan2(math.sin(a2 - a1), math.cos(a2 - a1))

    r_mid = 0.5 * (r1 + r2)
    a_mid = a1 + 0.5 * da
    mid_x = r_mid * math.cos(a_mid)
    mid_y = r_mid * math.sin(a_mid)

    # 공선성(직선) 가드: 거의 반경 방향 이동일 때 수직 오프셋으로 완만한 원호 형성
    sagitta = abs((mid_x - float(start_x_mm)) * vy - (mid_y - float(start_y_mm)) * vx) / chord
    if sagitta < min_sagitta_mm:
        nx, ny = -vy / chord, vx / chord
        bulge = min(max(0.08 * chord, 6.0), 18.0)
        mx0 = 0.5 * (float(start_x_mm) + float(end_x_mm))
        my0 = 0.5 * (float(start_y_mm) + float(end_y_mm))
        c_pos = (mx0 + bulge * nx, my0 + bulge * ny)
        c_neg = (mx0 - bulge * nx, my0 - bulge * ny)
        r_pos = math.hypot(c_pos[0], c_pos[1])
        r_neg = math.hypot(c_neg[0], c_neg[1])
        diff_pos = abs(r_pos - r_mid)
        diff_neg = abs(r_neg - r_mid)
        if diff_pos < diff_neg - 1e-6:
            mid_x, mid_y = c_pos
        elif diff_neg < diff_pos - 1e-6:
            mid_x, mid_y = c_neg
        else:
            mid_x, mid_y = c_pos if r_pos >= r_neg else c_neg

    return (
        round(mid_x, 2),
        round(mid_y, 2),
        round(float(z_mm), 2),
        round(0.5 * (float(start_r_deg) + float(end_r_deg)), 2),
    )


def min_segment_distance_to_origin(x1: float, y1: float, x2: float, y2: float) -> float:
    """2D 유한 선분 (x1, y1) -> (x2, y2) 와 원점 (0, 0) 사이의 최단 유클리드 거리를 반환합니다."""
    dx = float(x2) - float(x1)
    dy = float(y2) - float(y1)
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq <= 1e-12:
        return math.hypot(float(x1), float(y1))
    t = -(float(x1) * dx + float(y1) * dy) / seg_len_sq
    t = max(0.0, min(1.0, t))
    px = float(x1) + t * dx
    py = float(y1) + t * dy
    return math.hypot(px, py)


def should_use_movej_for_horizontal_transit(
    start_x_mm: float,
    start_y_mm: float,
    end_x_mm: float,
    end_y_mm: float,
    *,
    min_safe_tip_radius_mm: float = 215.0,
    max_linear_azimuth_deg: float = 35.0,
) -> tuple[bool, str]:
    """
    수평 상공 이동 시 직선(`MoveL`) 경로가 Dobot 내부 데드존(특이점)을 관통하거나
    큰 방위각을 가로지르는지 판정하여 `MoveJ` 전환 여부와 사유를 반환합니다.
    """
    chord = math.hypot(float(end_x_mm) - float(start_x_mm), float(end_y_mm) - float(start_y_mm))
    if chord < 5.0:
        return False, ""

    r1 = math.hypot(float(start_x_mm), float(start_y_mm))
    r2 = math.hypot(float(end_x_mm), float(end_y_mm))
    min_r = min_segment_distance_to_origin(start_x_mm, start_y_mm, end_x_mm, end_y_mm)

    a1 = math.atan2(float(start_y_mm), float(start_x_mm))
    a2 = math.atan2(float(end_y_mm), float(end_x_mm))
    abs_da_deg = abs(math.degrees(math.atan2(math.sin(a2 - a1), math.cos(a2 - a1))))

    if min_r < min_safe_tip_radius_mm and min_r < min(r1, r2) - 1.0:
        return True, f"직선 경로 최소 반경({min_r:.1f}mm) < 안전 반경({min_safe_tip_radius_mm:.0f}mm)"
    if abs_da_deg > max_linear_azimuth_deg:
        return True, f"방위각 회전량({abs_da_deg:.1f}°) > 직선 허용({max_linear_azimuth_deg:.0f}°)"
    return False, ""


def _dobot_ik_within_limits(
    r_flange_mm: float,
    z_mm: float,
    *,
    l1_mm: float = 135.0,
    l2_mm: float = 147.0,
    z_shoulder_mm: float = 0.0,
    j2_min_deg: float = -3.0,
    j2_max_deg: float = 84.0,
    j3_min_deg: float = -8.0,
    j3_max_deg: float = 88.0,
) -> bool:
    """Dobot Magician 2-link 역기구학이 물리 관절 한계(J2/J3) 및 팔 길이 이내인지 검사합니다."""
    dz = float(z_mm) - float(z_shoulder_mm)
    d = math.hypot(float(r_flange_mm), dz)
    if d >= (l1_mm + l2_mm - 2.0) or d <= (abs(l1_mm - l2_mm) + 2.0):
        return False
    cos_a = (l1_mm * l1_mm + d * d - l2_mm * l2_mm) / (2.0 * l1_mm * d)
    if abs(cos_a) > 1.0:
        return False
    phi = math.degrees(math.atan2(float(r_flange_mm), dz))
    alpha = math.degrees(math.acos(cos_a))
    j2 = phi - alpha
    if not (j2_min_deg <= j2 <= j2_max_deg):
        return False
    r_el = l1_mm * math.sin(math.radians(j2))
    z_el = l1_mm * math.cos(math.radians(j2))
    j3 = math.degrees(math.atan2(z_el - dz, float(r_flange_mm) - r_el))
    return j3_min_deg <= j3 <= j3_max_deg


def compute_reachable_safe_z_mm(
    x_tip_mm: float,
    y_tip_mm: float,
    desired_z_mm: float,
    *,
    min_z_mm: float,
    radial_offset_mm: float = DOBOT_SUCTION_CUP_OFFSET_MM,
    arm_reach_mm: float = 280.0,
    z_shoulder_mm: float = 0.0,
) -> tuple[float, bool]:
    """
    Dobot Magician 실제 팔 길이(L1=135, L2=147)와 J2/J3 관절 각도 한계(0x11/0x12/0x22 방지)를
    모두 고려해 목표 XY에서 도달 가능한 안전 상공 Z를 계산합니다.
    반환값: `(safe_z_mm, was_capped)`
    """
    desired = float(desired_z_mm)
    min_z = float(min_z_mm)
    r_flange = max(0.0, math.hypot(float(x_tip_mm), float(y_tip_mm)) - float(radial_offset_mm))

    # desired_z 자체가 이미 관절 한계 이내라면 그대로 유지
    if r_flange < arm_reach_mm and _dobot_ik_within_limits(r_flange, desired, z_shoulder_mm=z_shoulder_mm):
        return round(desired, 2), False

    # desired_z 아래로 0.5mm 단위 탐색하여 J2/J3 한계 이내 최대 도달 가능 Z 탐색
    best_z: float | None = None
    hi_step = int(math.floor(desired * 2.0))
    lo_step = int(math.floor(min(min_z, -50.0) * 2.0))
    for step in range(hi_step, lo_step - 1, -1):
        cand = step * 0.5
        if _dobot_ik_within_limits(r_flange, cand, z_shoulder_mm=z_shoulder_mm):
            best_z = cand
            break

    if best_z is None:
        safe_z = round(min(desired, min_z), 2)
        return safe_z, safe_z < desired - 0.5

    safe_z = round(min(desired, max(min_z, best_z)), 2)
    return safe_z, safe_z < desired - 0.5


class DobotMagicianDriver:
    """Thread-safe Dobot Magician USB Serial 드라이버."""

    def __init__(
        self,
        port: str | None = None,
        *,
        baudrate: int = 115200,
        timeout_sec: float = 1.0,
        velocity_ratio: float = 45.0,
        acceleration_ratio: float = 45.0,
        tool_radial_offset_mm: float = DOBOT_SUCTION_CUP_OFFSET_MM,
        movec_fallback_policy: str = "movej",
    ) -> None:
        policy = movec_fallback_policy.strip().lower()
        if policy not in VALID_MOVEC_FALLBACK_POLICIES:
            raise ValueError(
                f"지원하지 않는 movec_fallback_policy입니다: {movec_fallback_policy} "
                f"(허용값: {VALID_MOVEC_FALLBACK_POLICIES})"
            )
        self._preferred_port = port
        self.port: str | None = None
        self.baudrate = baudrate
        self.timeout_sec = timeout_sec
        self.velocity_ratio = velocity_ratio
        self.acceleration_ratio = acceleration_ratio
        self.tool_radial_offset_mm = float(tool_radial_offset_mm)
        self.movec_fallback_policy = policy
        self._firmware_x_bias_mm: float = 0.0

        self._ser: serial.Serial | None = None
        self._lock = threading.RLock()
        self._cancel_event = threading.Event()
        self._initialized = False

    @property
    def effective_radial_offset_mm(self) -> float:
        """펌웨어 EndEffectorParams.xBias가 이미 설정된 경우 중복 보정을 방지합니다."""
        return self.tool_radial_offset_mm - self._firmware_x_bias_mm

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def connect(self) -> str:
        with self._lock:
            if self.is_connected and self.port:
                return self.port

            target_port = find_dobot_serial_port(self._preferred_port)
            if not target_port:
                raise RuntimeError(
                    "연결된 Dobot Magician USB 포트를 찾지 못했습니다. "
                    "USB 케이블 연결 상태 및 `DOBOT_PORT`(/dev/ttyACM0 등)를 확인하세요."
                )

            self._ser = serial.Serial(
                port=target_port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=self.timeout_sec,
                write_timeout=self.timeout_sec,
            )
            self.port = target_port
            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()

            # 연결 직후 펌웨어 EndEffectorParams 확인 및 GetPose로 통신 응답 검증 (움직임 없음)
            try:
                rid, _, eep = self._send_and_recv_locked(MSG_GET_END_EFFECTOR_PARAMS, CTRL_READ)
                if rid == MSG_GET_END_EFFECTOR_PARAMS and len(eep) == 12:
                    self._firmware_x_bias_mm = float(struct.unpack("<3f", eep)[0])
            except Exception:
                self._firmware_x_bias_mm = 0.0
            self.get_pose()
            self._initialized = False
            return target_port

    def close(self) -> None:
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
            self._initialized = False

    def _ensure_connected_locked(self) -> serial.Serial:
        if not self.is_connected:
            self.connect()
        assert self._ser is not None
        return self._ser

    def _ensure_motion_ready_locked(self) -> None:
        """최초 모션 실행 전 알람 해제, 보수적 속도 설정, 큐 시작을 보장합니다."""
        if self._initialized:
            return
        self._send_and_recv_locked(MSG_CLEAR_ALL_ALARMS, CTRL_WRITE)
        self._send_and_recv_locked(MSG_SET_QUEUED_CMD_STOP_EXEC, CTRL_WRITE)
        self._send_and_recv_locked(MSG_SET_QUEUED_CMD_CLEAR, CTRL_WRITE)
        self._send_and_recv_locked(
            MSG_SET_PTP_COMMON_PARAMS,
            CTRL_WRITE,
            struct.pack("<ff", float(self.velocity_ratio), float(self.acceleration_ratio)),
        )
        arc_vel = max(20.0, min(200.0, 2.0 * float(self.velocity_ratio)))
        arc_acc = max(20.0, min(200.0, 2.0 * float(self.acceleration_ratio)))
        self._send_and_recv_locked(
            MSG_SET_ARC_PARAMS,
            CTRL_WRITE,
            struct.pack("<4f", arc_vel, arc_vel, arc_acc, arc_acc),
        )
        self._send_and_recv_locked(MSG_SET_QUEUED_CMD_START_EXEC, CTRL_WRITE)
        self._initialized = True

    def _read_packet_locked(self, ser: serial.Serial) -> tuple[int, int, bytes]:
        prev = b""
        deadline = time.monotonic() + self.timeout_sec
        synced = False
        while time.monotonic() < deadline:
            b = ser.read(1)
            if not b:
                break
            if prev == b"\xaa" and b == b"\xaa":
                synced = True
                break
            prev = b
        if not synced:
            raise TimeoutError("Dobot 응답 헤더(0xAA 0xAA) 수신 타임아웃")

        len_b = ser.read(1)
        if not len_b:
            raise TimeoutError("Dobot 응답 길이 수신 타임아웃")
        length = len_b[0]
        body = ser.read(length + 1)
        if len(body) != length + 1:
            raise TimeoutError(f"Dobot 응답 본문 불완전 수신 ({len(body)}/{length + 1})")
        return parse_packet_bytes(HEADER + len_b + body)

    def _send_and_recv_locked(
        self,
        msg_id: int,
        ctrl: int = CTRL_READ,
        params: bytes = b"",
    ) -> tuple[int, int, bytes]:
        ser = self._ensure_connected_locked()
        ser.reset_input_buffer()
        pkt = build_packet(msg_id, ctrl, params)
        ser.write(pkt)
        ser.flush()
        return self._read_packet_locked(ser)

    def get_pose(self, *, as_tip: bool = True) -> DobotPose:
        """현재 Dobot Magician 좌표(mm, deg)와 관절각(deg)을 읽습니다 (기본: 흡착컵 끝단 기준)."""
        with self._lock:
            rid, _, params = self._send_and_recv_locked(MSG_GET_POSE, CTRL_READ)
            if rid != MSG_GET_POSE or len(params) != 32:
                raise RuntimeError(f"GetPose 응답 형식 오류: id={rid}, len={len(params)}")
            vals = struct.unpack("<8f", params)
            x_mm, y_mm = float(vals[0]), float(vals[1])
            if as_tip:
                x_mm, y_mm = flange_to_tip_xy(x_mm, y_mm, self.effective_radial_offset_mm)
            return DobotPose(
                x_mm=x_mm,
                y_mm=y_mm,
                z_mm=float(vals[2]),
                r_deg=float(vals[3]),
                j1_deg=float(vals[4]),
                j2_deg=float(vals[5]),
                j3_deg=float(vals[6]),
                j4_deg=float(vals[7]),
            )

    def clear_alarms(self) -> None:
        """Dobot Magician 알람 상태(빨간 LED)를 해제합니다 (무응답 펌웨어 호환)."""
        with self._lock:
            try:
                self._send_and_recv_locked(MSG_CLEAR_ALL_ALARMS, CTRL_WRITE)
            except TimeoutError:
                # 일부 펌웨어(magician_ros2 주석 #BUG 참고)는 ClearAllAlarms(ID=20)에 ACK를 반환하지 않음
                pass

    def get_alarms_state(self) -> list[int]:
        """Dobot Magician 활성 하드웨어 알람 코드 목록을 읽습니다 (`GetAlarmsState`, ID=20)."""
        with self._lock:
            rid, _, params = self._send_and_recv_locked(MSG_GET_ALARMS_STATE, CTRL_READ)
            if rid == MSG_GET_ALARMS_STATE and len(params) == 16:
                return parse_alarm_codes(params)
            return []

    def _recover_after_movec_failure_locked(self, *, restart_queue: bool) -> None:
        """MoveC 실패/알람 시 큐 정지·비우기·알람 해제를 수행합니다 (흡착 상태는 유지)."""
        self._send_and_recv_locked(MSG_SET_QUEUED_CMD_FORCE_STOP_EXEC, CTRL_WRITE)
        self._send_and_recv_locked(MSG_SET_QUEUED_CMD_CLEAR, CTRL_WRITE)
        self._send_and_recv_locked(MSG_CLEAR_ALL_ALARMS, CTRL_WRITE)
        if restart_queue:
            self._send_and_recv_locked(MSG_SET_QUEUED_CMD_START_EXEC, CTRL_WRITE)
            self._initialized = True
        else:
            self._initialized = False

    def get_queued_cmd_current_index(self) -> int:
        with self._lock:
            _, _, params = self._send_and_recv_locked(MSG_GET_QUEUED_CMD_CURRENT_INDEX, CTRL_READ)
            if len(params) != 8:
                raise RuntimeError(f"GetQueuedCmdCurrentIndex 응답 오류: len={len(params)}")
            return int(struct.unpack("<Q", params)[0])

    def _extract_queued_index(self, params: bytes) -> int:
        if len(params) != 8:
            raise RuntimeError(f"QueuedCmdIndex 응답 길이 오류: len={len(params)}")
        return int(struct.unpack("<Q", params)[0])

    def wait_for_cmd(
        self,
        target_index: int,
        timeout_sec: float = 30.0,
        *,
        check_alarms: bool = False,
        stall_timeout_sec: float | None = None,
    ) -> None:
        """지정한 큐 인덱스가 실행 완료될 때까지 폴링 대기합니다 (비상정지/알람/스톨 감지 지원)."""
        start_time = time.monotonic()
        deadline = start_time + timeout_sec
        poll_count = 0
        last_pose_xyz: tuple[float, float, float] | None = None
        last_move_time = start_time
        while time.monotonic() < deadline:
            if self._cancel_event.is_set():
                raise InterruptedError("Dobot 비상 정지 요청으로 모션이 중단되었습니다.")
            cur = self.get_queued_cmd_current_index()
            if cur >= target_index:
                if check_alarms:
                    alarms = self.get_alarms_state()
                    if alarms:
                        raise DobotAlarmError(
                            f"Dobot 하드웨어 알람 감지: {[hex(c) for c in alarms]}",
                            alarm_codes=alarms,
                        )
                return
            poll_count += 1
            if check_alarms and poll_count % 4 == 0:
                alarms = self.get_alarms_state()
                if alarms:
                    raise DobotAlarmError(
                        f"Dobot 하드웨어 알람 감지: {[hex(c) for c in alarms]}",
                        alarm_codes=alarms,
                    )
            if (
                check_alarms
                and stall_timeout_sec is not None
                and stall_timeout_sec > 0
                and poll_count % 10 == 0
                and (time.monotonic() - start_time) >= 1.5
            ):
                p = self.get_pose(as_tip=False)
                xyz = (p.x_mm, p.y_mm, p.z_mm)
                now = time.monotonic()
                if last_pose_xyz is None:
                    last_pose_xyz = xyz
                    last_move_time = now
                elif any(abs(a - b) > 0.3 for a, b in zip(xyz, last_pose_xyz)):
                    last_pose_xyz = xyz
                    last_move_time = now
                elif (now - last_move_time) >= stall_timeout_sec:
                    raise RuntimeError(
                        "Dobot 모션 정지(스톨) 감지 — 가동 범위/특이점 한계 도달 가능성"
                    )
            time.sleep(0.05)
        raise TimeoutError(f"Dobot 명령 완료 대기 타임아웃 (target_index={target_index})")

    def clear_cancel(self) -> None:
        self._cancel_event.clear()

    def _enqueue_wait_sentinel_locked(self, wait_ms: int = 10) -> int:
        """
        Dobot Magician의 `GetQueuedCmdCurrentIndex`는 큐 명령의 '완료'가 아닌 '시작' 시점에 증가하므로,
        모션 완료를 정확히 동기화하기 위해 직후에 짧은 `SetWAITCmd` 센티넬을 삽입합니다.
        """
        _, _, w_resp = self._send_and_recv_locked(
            MSG_SET_WAIT_CMD,
            CTRL_WRITE_QUEUED,
            struct.pack("<I", int(wait_ms)),
        )
        return self._extract_queued_index(w_resp)

    def move_ptp(
        self,
        mode: PTPMode,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        r_deg: float = 0.0,
        *,
        as_tip: bool = True,
        wait: bool = True,
        timeout_sec: float = 20.0,
        check_alarms: bool = False,
    ) -> int:
        """`MoveJ` (`PTPMode.MOVJ_XYZ`) 또는 `MoveL` (`PTPMode.MOVL_XYZ`) 명령 전송 (기본: 흡착컵 끝단 기준)."""
        with self._lock:
            self._cancel_event.clear()
            self._ensure_motion_ready_locked()
            cmd_x, cmd_y = (
                tip_to_flange_xy(float(x_mm), float(y_mm), self.effective_radial_offset_mm)
                if as_tip
                else (float(x_mm), float(y_mm))
            )
            params = struct.pack(
                "<Bffff",
                int(mode),
                float(cmd_x),
                float(cmd_y),
                float(z_mm),
                float(r_deg),
            )
            _, _, resp = self._send_and_recv_locked(MSG_SET_PTP_CMD, CTRL_WRITE_QUEUED, params)
            idx = self._extract_queued_index(resp)
            if wait:
                idx = self._enqueue_wait_sentinel_locked(10)

        if wait:
            self.wait_for_cmd(idx, timeout_sec=timeout_sec, check_alarms=check_alarms)
        return idx

    def move_j(
        self,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        r_deg: float = 0.0,
        *,
        wait: bool = True,
        timeout_sec: float = 20.0,
    ) -> int:
        return self.move_ptp(PTPMode.MOVJ_XYZ, x_mm, y_mm, z_mm, r_deg, wait=wait, timeout_sec=timeout_sec)

    def move_l(
        self,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        r_deg: float = 0.0,
        *,
        wait: bool = True,
        timeout_sec: float = 20.0,
    ) -> int:
        return self.move_ptp(PTPMode.MOVL_XYZ, x_mm, y_mm, z_mm, r_deg, wait=wait, timeout_sec=timeout_sec)

    def move_l_safe(
        self,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        r_deg: float = 0.0,
        *,
        start_pose: DobotPose | None = None,
        avoid_singularity: bool = True,
        as_tip: bool = True,
        wait: bool = True,
        timeout_sec: float = 25.0,
        fallback_policy: str | None = None,
        on_fallback: Callable[[str], None] | None = None,
    ) -> int:
        """
        특이점/내부 데드존 사전 회피 + 알람/미도달 감지 + 폴백 정책이 포함된 안전 직선(`MoveL`) 이동.
        - `start_pose`가 주어지면 수평 이동이 내부 데드존 또는 큰 방위각을 지나는지 사전 판별해 `MoveJ`로 우회
        - `fallback_policy == "movej"`: 알람 해제(흡착 유지) 후 안전 고도 복원(`MoveL`) 및 `MoveJ` 전환
        - `fallback_policy == "stop"`: 큐 정지/알람 해제 후 예외 발생(즉시 정지)
        - 비상 정지(`InterruptedError`)는 절대 폴백하지 않고 즉시 전파합니다.
        """
        policy = (fallback_policy or self.movec_fallback_policy).strip().lower()
        if policy not in VALID_MOVEC_FALLBACK_POLICIES:
            raise ValueError(
                f"지원하지 않는 fallback_policy입니다: {policy} "
                f"(허용값: {VALID_MOVEC_FALLBACK_POLICIES})"
            )

        if (
            avoid_singularity
            and as_tip
            and start_pose is not None
            and abs(start_pose.z_mm - float(z_mm)) <= 10.0
        ):
            use_movej, reason = should_use_movej_for_horizontal_transit(
                start_pose.x_mm,
                start_pose.y_mm,
                float(x_mm),
                float(y_mm),
            )
            if use_movej:
                if on_fallback is not None:
                    on_fallback(
                        f"내부 데드존/특이점 사전 회피({reason}) -> 안전 고도({float(z_mm):.1f}mm) MoveJ 이동"
                    )
                return self.move_ptp(
                    PTPMode.MOVJ_XYZ,
                    x_mm,
                    y_mm,
                    z_mm,
                    r_deg,
                    as_tip=as_tip,
                    wait=wait,
                    timeout_sec=timeout_sec,
                    check_alarms=True,
                )

        try:
            with self._lock:
                self._cancel_event.clear()
                self._ensure_motion_ready_locked()
                cmd_x, cmd_y = (
                    tip_to_flange_xy(float(x_mm), float(y_mm), self.effective_radial_offset_mm)
                    if as_tip
                    else (float(x_mm), float(y_mm))
                )
                params = struct.pack(
                    "<Bffff",
                    int(PTPMode.MOVL_XYZ),
                    float(cmd_x),
                    float(cmd_y),
                    float(z_mm),
                    float(r_deg),
                )
                _, _, resp = self._send_and_recv_locked(MSG_SET_PTP_CMD, CTRL_WRITE_QUEUED, params)
                idx = self._extract_queued_index(resp)
                if wait:
                    idx = self._enqueue_wait_sentinel_locked(10)

            if wait:
                self.wait_for_cmd(idx, timeout_sec=timeout_sec, check_alarms=True)
                post = self.get_pose(as_tip=as_tip)
                xy_err = math.hypot(post.x_mm - float(x_mm), post.y_mm - float(y_mm))
                z_err = abs(post.z_mm - float(z_mm))
                if xy_err > 15.0 or z_err > 10.0:
                    raise RuntimeError(
                        f"MoveL 목표 미도달 감지: target=({x_mm:.1f},{y_mm:.1f},{z_mm:.1f})mm, "
                        f"actual=({post.x_mm:.1f},{post.y_mm:.1f},{post.z_mm:.1f})mm "
                        f"(xy_err={xy_err:.1f}mm, z_err={z_err:.1f}mm)"
                    )
            return idx
        except InterruptedError:
            raise
        except Exception as exc:
            if policy == "stop":
                try:
                    with self._lock:
                        self._recover_after_movec_failure_locked(restart_queue=False)
                except Exception:
                    pass
                raise RuntimeError(f"MoveL 실패 (정책=stop, 즉시 정지): {exc}") from exc

            with self._lock:
                self._recover_after_movec_failure_locked(restart_queue=True)

            if on_fallback is not None:
                on_fallback(
                    f"MoveL 실패({exc}) -> 알람 해제 후 안전 고도({float(z_mm):.1f}mm) 유지하며 MoveJ로 자동 전환"
                )

            cur = self.get_pose(as_tip=as_tip)
            if cur.z_mm < float(z_mm) - 2.0:
                self.move_ptp(
                    PTPMode.MOVL_XYZ,
                    cur.x_mm,
                    cur.y_mm,
                    float(z_mm),
                    cur.r_deg,
                    as_tip=as_tip,
                    wait=True,
                    timeout_sec=timeout_sec,
                )
            return self.move_ptp(
                PTPMode.MOVJ_XYZ,
                x_mm,
                y_mm,
                z_mm,
                r_deg,
                as_tip=as_tip,
                wait=wait,
                timeout_sec=timeout_sec,
            )

    def move_arc(
        self,
        cir_x_mm: float,
        cir_y_mm: float,
        cir_z_mm: float,
        cir_r_deg: float,
        to_x_mm: float,
        to_y_mm: float,
        to_z_mm: float,
        to_r_deg: float = 0.0,
        *,
        as_tip: bool = True,
        wait: bool = True,
        timeout_sec: float = 25.0,
    ) -> int:
        """`MoveC` (`SetARCCmd`, ID=101) 원호 이동 명령 전송 (기본: 흡착컵 끝단 기준)."""
        with self._lock:
            self._cancel_event.clear()
            self._ensure_motion_ready_locked()
            if as_tip:
                cmd_cir_x, cmd_cir_y = tip_to_flange_xy(
                    float(cir_x_mm), float(cir_y_mm), self.effective_radial_offset_mm
                )
                cmd_to_x, cmd_to_y = tip_to_flange_xy(
                    float(to_x_mm), float(to_y_mm), self.effective_radial_offset_mm
                )
            else:
                cmd_cir_x, cmd_cir_y = float(cir_x_mm), float(cir_y_mm)
                cmd_to_x, cmd_to_y = float(to_x_mm), float(to_y_mm)

            params = struct.pack(
                "<8f",
                float(cmd_cir_x),
                float(cmd_cir_y),
                float(cir_z_mm),
                float(cir_r_deg),
                float(cmd_to_x),
                float(cmd_to_y),
                float(to_z_mm),
                float(to_r_deg),
            )
            _, _, resp = self._send_and_recv_locked(MSG_SET_ARC_CMD, CTRL_WRITE_QUEUED, params)
            idx = self._extract_queued_index(resp)
            if wait:
                idx = self._enqueue_wait_sentinel_locked(10)

        if wait:
            self.wait_for_cmd(idx, timeout_sec=timeout_sec, check_alarms=True)
            post = self.get_pose(as_tip=as_tip)
            xy_err = math.hypot(post.x_mm - float(to_x_mm), post.y_mm - float(to_y_mm))
            z_err = abs(post.z_mm - float(to_z_mm))
            if xy_err > 15.0 or z_err > 10.0:
                raise RuntimeError(
                    f"MoveC 목표 미도달 감지: target=({to_x_mm:.1f},{to_y_mm:.1f},{to_z_mm:.1f})mm, "
                    f"actual=({post.x_mm:.1f},{post.y_mm:.1f},{post.z_mm:.1f})mm "
                    f"(xy_err={xy_err:.1f}mm, z_err={z_err:.1f}mm)"
                )
        return idx

    def move_c(
        self,
        to_x_mm: float,
        to_y_mm: float,
        to_z_mm: float,
        to_r_deg: float = 0.0,
        *,
        cir_point: tuple[float, float, float, float] | None = None,
        start_pose: DobotPose | None = None,
        as_tip: bool = True,
        wait: bool = True,
        timeout_sec: float = 25.0,
        fallback_policy: str | None = None,
        on_fallback: Callable[[str], None] | None = None,
    ) -> int:
        """
        현재 위치(또는 `start_pose`)에서 목표 좌표까지 안전 원호(`MoveC`) 이동.
        - 초근거리(`<5mm`)는 `MoveL` 폴백
        - 하드웨어 알람/타임아웃/미도달 실패 시 `fallback_policy`에 따라 처리:
          - `"movej"`: 큐 정지/초기화 + 알람 해제(흡착 유지) + 안전 고도 복원(`MoveL`) 후 `MoveJ` 전환
          - `"stop"`: 큐 정지/초기화 + 알람 해제 후 예외 발생(즉시 정지)
        - 비상 정지(`InterruptedError`)는 절대 폴백하지 않고 즉시 전파합니다.
        """
        policy = (fallback_policy or self.movec_fallback_policy).strip().lower()
        if policy not in VALID_MOVEC_FALLBACK_POLICIES:
            raise ValueError(
                f"지원하지 않는 fallback_policy입니다: {policy} "
                f"(허용값: {VALID_MOVEC_FALLBACK_POLICIES})"
            )

        try:
            if cir_point is None:
                sp = start_pose or self.get_pose(as_tip=as_tip)
                cir_point = compute_arc_cir_point(
                    sp.x_mm,
                    sp.y_mm,
                    float(to_x_mm),
                    float(to_y_mm),
                    float(to_z_mm),
                    sp.r_deg,
                    float(to_r_deg),
                )
            if cir_point is None:
                return self.move_ptp(
                    PTPMode.MOVL_XYZ,
                    to_x_mm,
                    to_y_mm,
                    to_z_mm,
                    to_r_deg,
                    as_tip=as_tip,
                    wait=wait,
                    timeout_sec=timeout_sec,
                )
            return self.move_arc(
                cir_point[0],
                cir_point[1],
                cir_point[2],
                cir_point[3],
                to_x_mm,
                to_y_mm,
                to_z_mm,
                to_r_deg,
                as_tip=as_tip,
                wait=wait,
                timeout_sec=timeout_sec,
            )
        except InterruptedError:
            raise
        except Exception as exc:
            if policy == "stop":
                try:
                    with self._lock:
                        self._recover_after_movec_failure_locked(restart_queue=False)
                except Exception:
                    pass
                raise RuntimeError(f"MoveC 실패 (정책=stop, 즉시 정지): {exc}") from exc

            with self._lock:
                self._recover_after_movec_failure_locked(restart_queue=True)

            if on_fallback is not None:
                on_fallback(
                    f"MoveC 실패({exc}) -> 알람 해제 후 안전 고도({float(to_z_mm):.1f}mm) 유지하며 MoveJ로 자동 전환"
                )

            cur = self.get_pose(as_tip=as_tip)
            if cur.z_mm < float(to_z_mm) - 2.0:
                self.move_ptp(
                    PTPMode.MOVL_XYZ,
                    cur.x_mm,
                    cur.y_mm,
                    float(to_z_mm),
                    cur.r_deg,
                    as_tip=as_tip,
                    wait=True,
                    timeout_sec=timeout_sec,
                )
            return self.move_ptp(
                PTPMode.MOVJ_XYZ,
                to_x_mm,
                to_y_mm,
                to_z_mm,
                to_r_deg,
                as_tip=as_tip,
                wait=wait,
                timeout_sec=timeout_sec,
            )

    def get_suction_cup_state(self) -> tuple[bool, bool]:
        """펌웨어 `GetEndEffectorSuctionCup` (ID=62, read) 상태를 읽어 `(enable, suck)`으로 반환합니다."""
        with self._lock:
            rid, _, params = self._send_and_recv_locked(MSG_SET_END_EFFECTOR_SUCTION, CTRL_READ)
            if rid != MSG_SET_END_EFFECTOR_SUCTION or len(params) != 2:
                raise RuntimeError(
                    f"GetEndEffectorSuctionCup 응답 형식 오류: id={rid}, len={len(params)}"
                )
            return bool(params[0]), bool(params[1])

    def set_suction_cup(
        self,
        enable: bool,
        suck: bool,
        *,
        queued: bool = True,
        wait_ms: int = 0,
        wait: bool = True,
    ) -> int | None:
        """흡착컵 에어 펌프 제어 (enable=True, suck=True: 흡착 / enable=False, suck=False: 해제)."""
        with self._lock:
            if queued:
                self._ensure_motion_ready_locked()
            ctrl = CTRL_WRITE_QUEUED if queued else CTRL_WRITE
            params = struct.pack("<BB", 1 if enable else 0, 1 if suck else 0)
            if queued:
                _, _, resp = self._send_and_recv_locked(MSG_SET_END_EFFECTOR_SUCTION, ctrl, params)
                idx = self._extract_queued_index(resp)
            else:
                try:
                    self._send_and_recv_locked(MSG_SET_END_EFFECTOR_SUCTION, ctrl, params)
                except TimeoutError:
                    # magician_ros2와 동일하게 즉시 실행(ctrl=0x01)의 무응답(ACK 미반환) 펌웨어를 허용
                    pass
                idx = None

            if queued and wait_ms > 0:
                _, _, w_resp = self._send_and_recv_locked(
                    MSG_SET_WAIT_CMD,
                    CTRL_WRITE_QUEUED,
                    struct.pack("<I", int(wait_ms)),
                )
                idx = self._extract_queued_index(w_resp)
                if wait:
                    idx = self._enqueue_wait_sentinel_locked(10)

        if queued and wait and idx is not None:
            self.wait_for_cmd(idx, timeout_sec=max(5.0, wait_ms / 1000.0 + 3.0))
        elif not queued and wait_ms > 0:
            time.sleep(wait_ms / 1000.0)
        return idx

    def set_gripper(
        self,
        enable: bool,
        grip: bool,
        *,
        queued: bool = True,
        wait_ms: int = 0,
        wait: bool = True,
    ) -> int | None:
        with self._lock:
            if queued:
                self._ensure_motion_ready_locked()
            ctrl = CTRL_WRITE_QUEUED if queued else CTRL_WRITE
            params = struct.pack("<BB", 1 if enable else 0, 1 if grip else 0)
            if queued:
                _, _, resp = self._send_and_recv_locked(MSG_SET_END_EFFECTOR_GRIPPER, ctrl, params)
                idx = self._extract_queued_index(resp)
            else:
                try:
                    self._send_and_recv_locked(MSG_SET_END_EFFECTOR_GRIPPER, ctrl, params)
                except TimeoutError:
                    pass
                idx = None

            if queued and wait_ms > 0:
                _, _, w_resp = self._send_and_recv_locked(
                    MSG_SET_WAIT_CMD,
                    CTRL_WRITE_QUEUED,
                    struct.pack("<I", int(wait_ms)),
                )
                idx = self._extract_queued_index(w_resp)
                if wait:
                    idx = self._enqueue_wait_sentinel_locked(10)

        if queued and wait and idx is not None:
            self.wait_for_cmd(idx, timeout_sec=max(5.0, wait_ms / 1000.0 + 3.0))
        elif not queued and wait_ms > 0:
            time.sleep(wait_ms / 1000.0)
        return idx

    def home(self, *, wait: bool = True, timeout_sec: float = 35.0) -> int:
        """Dobot Magician 홈(원점 복귀) 실행."""
        with self._lock:
            self._cancel_event.clear()
            self._ensure_motion_ready_locked()
            _, _, resp = self._send_and_recv_locked(MSG_SET_HOME_CMD, CTRL_WRITE_QUEUED, struct.pack("<I", 0))
            idx = self._extract_queued_index(resp)
        if wait:
            self.wait_for_cmd(idx, timeout_sec=timeout_sec)
        return idx

    def emergency_stop(self) -> None:
        """진행 중인 모든 모션을 즉시 강제 중단하고 큐를 비우며 흡착 펌프를 끕니다."""
        self._cancel_event.set()
        with self._lock:
            if not self.is_connected:
                return
            try:
                self._send_and_recv_locked(MSG_SET_QUEUED_CMD_FORCE_STOP_EXEC, CTRL_WRITE)
                self._send_and_recv_locked(MSG_SET_QUEUED_CMD_CLEAR, CTRL_WRITE)
                self._send_and_recv_locked(
                    MSG_SET_END_EFFECTOR_SUCTION,
                    CTRL_WRITE,
                    struct.pack("<BB", 0, 0),
                )
                self._initialized = False
            except Exception:
                pass
