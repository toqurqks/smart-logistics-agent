"""
Dobot Magician USB Serial 통신 드라이버 (공식 Communication Protocol V1.1.5).

외부 비공식 SDK(pydobot 등) 의존 없이 `pyserial`만으로 안정적으로 동작합니다:
- `GetPose` (ID=10): 현재 (X, Y, Z, R, J1~J4) mm/deg 실시간 읽기 (캘리브레이션 티칭 자동화)
- `SetPTPCmd` (ID=84): `MOVJ_XYZ(1)` / `MOVL_XYZ(2)` / `JUMP_XYZ(0)` 정밀 제어
- `SetEndEffectorSuctionCup` (ID=62) / `SetEndEffectorGripper` (ID=63): 흡착컵·그리퍼 제어
- `SetWAITCmd` (ID=110) / `GetQueuedCmdCurrentIndex` (ID=246): 큐 완료 동기 대기
- `SetQueuedCmdForceStopExec` (ID=242) + `SetQueuedCmdClear` (ID=245): 하드웨어 즉시 비상 정지
"""

from __future__ import annotations

import math
import struct
import threading
import time
from dataclasses import dataclass
from enum import IntEnum
from typing import Any

try:
    import serial
    import serial.tools.list_ports

    PYSERIAL_AVAILABLE = True
except ImportError:
    serial = None  # type: ignore[assignment]
    PYSERIAL_AVAILABLE = False

HEADER = b"\xaa\xaa"

# Dobot Magician 공식 흡착컵 반경 오프셋 (손목 플랜지 -> 흡착컵 중심, mm)
DOBOT_SUCTION_CUP_OFFSET_MM = 59.7

# Dobot Magician Protocol V1.1.5 Message IDs
MSG_GET_DEVICE_SN = 0
MSG_GET_DEVICE_NAME = 1
MSG_GET_POSE = 10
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
    if not PYSERIAL_AVAILABLE:
        return None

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
    ) -> None:
        self._preferred_port = port
        self.port: str | None = None
        self.baudrate = baudrate
        self.timeout_sec = timeout_sec
        self.velocity_ratio = velocity_ratio
        self.acceleration_ratio = acceleration_ratio
        self.tool_radial_offset_mm = float(tool_radial_offset_mm)
        self._firmware_x_bias_mm: float = 0.0

        self._ser: Any = None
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
        if not PYSERIAL_AVAILABLE:
            raise RuntimeError("pyserial이 설치되어 있지 않습니다. `pip install pyserial`로 설치하세요.")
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

    def _ensure_connected_locked(self) -> Any:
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
        self._send_and_recv_locked(MSG_SET_QUEUED_CMD_START_EXEC, CTRL_WRITE)
        self._initialized = True

    def _read_packet_locked(self, ser: Any) -> tuple[int, int, bytes]:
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
        """Dobot Magician 알람 상태(빨간 LED)를 해제합니다."""
        with self._lock:
            self._send_and_recv_locked(MSG_CLEAR_ALL_ALARMS, CTRL_WRITE)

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

    def wait_for_cmd(self, target_index: int, timeout_sec: float = 30.0) -> None:
        """지정한 큐 인덱스가 실행 완료될 때까지 폴링 대기합니다 (비상정지 시 즉시 중단)."""
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if self._cancel_event.is_set():
                raise InterruptedError("Dobot 비상 정지 요청으로 모션이 중단되었습니다.")
            cur = self.get_queued_cmd_current_index()
            if cur >= target_index:
                return
            time.sleep(0.05)
        raise TimeoutError(f"Dobot 명령 완료 대기 타임아웃 (target_index={target_index})")

    def clear_cancel(self) -> None:
        self._cancel_event.clear()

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
            self.wait_for_cmd(idx, timeout_sec=timeout_sec)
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
            self._cancel_event.clear()
            if queued:
                self._ensure_motion_ready_locked()
            ctrl = CTRL_WRITE_QUEUED if queued else CTRL_WRITE
            params = struct.pack("<BB", 1 if enable else 0, 1 if suck else 0)
            _, _, resp = self._send_and_recv_locked(MSG_SET_END_EFFECTOR_SUCTION, ctrl, params)
            idx = self._extract_queued_index(resp) if queued else None

            if queued and wait_ms > 0:
                _, _, w_resp = self._send_and_recv_locked(
                    MSG_SET_WAIT_CMD,
                    CTRL_WRITE_QUEUED,
                    struct.pack("<I", int(wait_ms)),
                )
                idx = self._extract_queued_index(w_resp)

        if queued and wait and idx is not None:
            self.wait_for_cmd(idx, timeout_sec=max(5.0, wait_ms / 1000.0 + 3.0))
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
            self._cancel_event.clear()
            if queued:
                self._ensure_motion_ready_locked()
            ctrl = CTRL_WRITE_QUEUED if queued else CTRL_WRITE
            params = struct.pack("<BB", 1 if enable else 0, 1 if grip else 0)
            _, _, resp = self._send_and_recv_locked(MSG_SET_END_EFFECTOR_GRIPPER, ctrl, params)
            idx = self._extract_queued_index(resp) if queued else None

            if queued and wait_ms > 0:
                _, _, w_resp = self._send_and_recv_locked(
                    MSG_SET_WAIT_CMD,
                    CTRL_WRITE_QUEUED,
                    struct.pack("<I", int(wait_ms)),
                )
                idx = self._extract_queued_index(w_resp)

        if queued and wait and idx is not None:
            self.wait_for_cmd(idx, timeout_sec=max(5.0, wait_ms / 1000.0 + 3.0))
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
