#!/usr/bin/env python3
"""
Dobot Magician 흡착컵(Air Pump Box) 단독 하드웨어 진단 스크립트.

목적:
  1. `GetPose` / `GetAlarmsState`로 직렬 통신과 알람 상태를 확인합니다.
  2. `magician_ros2`와 동일한 즉시 실행 패킷(`AA AA 04 3E 01 01 01 BF`, 무응답 허용)으로
     흡착 ON -> readback -> 대기 -> OFF(`AA AA 04 3E 01 00 00 C1`)를 시험합니다.
  3. 이어서 큐 실행 패킷(`AA AA 04 3E 03 01 01 BD`, `queued=True`)으로 동일하게 시험해
     펌웨어/배선 중 어느 쪽이 원인인지 즉시 판별합니다.

실행 예시:
  python3 scripts/test_dobot_suction.py --port /dev/ttyACM0 --hold-sec 2.5
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parent.parent
_DOBOT_PKG = _REPO_ROOT / "logistics_dobot"
if str(_DOBOT_PKG) not in sys.path:
    sys.path.insert(0, str(_DOBOT_PKG))

from logistics_dobot.dobot_driver import (  # noqa: E402
    CTRL_READ,
    CTRL_WRITE,
    CTRL_WRITE_QUEUED,
    MSG_CLEAR_ALL_ALARMS,
    MSG_GET_POSE,
    MSG_SET_END_EFFECTOR_SUCTION,
    DobotMagicianDriver,
    build_packet,
)


def _fmt_hex(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


def _try_raw_tx_rx(drv: DobotMagicianDriver, msg_id: int, ctrl: int, params: bytes = b"") -> bytes | None:
    pkt = build_packet(msg_id, ctrl, params)
    print(f"  TX: {_fmt_hex(pkt)}")
    with drv._lock:
        try:
            rid, rctrl, rparams = drv._send_and_recv_locked(msg_id, ctrl, params)
            resp_pkt = build_packet(rid, rctrl, rparams)
            print(f"  RX: {_fmt_hex(resp_pkt)} (id={rid}, ctrl=0x{rctrl:02X}, params={_fmt_hex(rparams)})")
            return rparams
        except TimeoutError:
            print("  RX: <응답 없음 / TimeoutError — 무응답 펌웨어 정상 가능>")
            return None
        except Exception as exc:
            print(f"  RX: <오류: {exc}>")
            return None


def main() -> None:
    parser = argparse.ArgumentParser(description="Dobot Magician 흡착컵 단독 진단 도구")
    parser.add_argument("--port", default="/dev/ttyACM0", help="시리얼 포트 (기본: /dev/ttyACM0)")
    parser.add_argument("--hold-sec", type=float, default=2.5, help="각 시험 흡착 유지 시간(초)")
    args = parser.parse_args()

    drv = DobotMagicianDriver(port=args.port, timeout_sec=0.8)
    try:
        port = drv.connect()
        print(f"[1/4] Dobot 연결 성공: {port}")
        pose = drv.get_pose(as_tip=True)
        alarms = drv.get_alarms_state()
        print(f"  현재 좌표(tip): X={pose.x_mm:.1f}, Y={pose.y_mm:.1f}, Z={pose.z_mm:.1f} mm, R={pose.r_deg:.1f}°")
        print(f"  활성 알람 코드: {[hex(c) for c in alarms] if alarms else '없음'}")

        if alarms:
            print("  -> 알람 해제 전송 중 (ClearAllAlarms)...")
            _try_raw_tx_rx(drv, MSG_CLEAR_ALL_ALARMS, CTRL_WRITE)
            time.sleep(0.2)

        print("\n[2/4] 테스트 A: magician_ros2 동일 즉시 실행 (ctrl=0x01, 무응답 허용)")
        print("  -> 흡착 ON 전송 (enable=1, suck=1)")
        _try_raw_tx_rx(drv, MSG_SET_END_EFFECTOR_SUCTION, CTRL_WRITE, struct.pack("<BB", 1, 1))
        print("  -> 상태 Readback (ID=62, read)")
        _try_raw_tx_rx(drv, MSG_SET_END_EFFECTOR_SUCTION, CTRL_READ)
        print(f"  -> {args.hold_sec:.1f}초 대기 중... (에어 펌프 소리가 나는지 확인하세요)")
        time.sleep(args.hold_sec)
        print("  -> 흡착 OFF 전송 (enable=0, suck=0)")
        _try_raw_tx_rx(drv, MSG_SET_END_EFFECTOR_SUCTION, CTRL_WRITE, struct.pack("<BB", 0, 0))
        _try_raw_tx_rx(drv, MSG_SET_END_EFFECTOR_SUCTION, CTRL_READ)
        time.sleep(0.8)

        print("\n[3/4] 테스트 B: 큐 실행 (ctrl=0x03)")
        with drv._lock:
            drv._ensure_motion_ready_locked()
        print("  -> 흡착 ON 전송 (queued=True, enable=1, suck=1)")
        _try_raw_tx_rx(drv, MSG_SET_END_EFFECTOR_SUCTION, CTRL_WRITE_QUEUED, struct.pack("<BB", 1, 1))
        print("  -> 상태 Readback (ID=62, read)")
        _try_raw_tx_rx(drv, MSG_SET_END_EFFECTOR_SUCTION, CTRL_READ)
        print(f"  -> {args.hold_sec:.1f}초 대기 중... (에어 펌프 소리가 나는지 확인하세요)")
        time.sleep(args.hold_sec)
        print("  -> 흡착 OFF 전송 (queued=True, enable=0, suck=0)")
        _try_raw_tx_rx(drv, MSG_SET_END_EFFECTOR_SUCTION, CTRL_WRITE_QUEUED, struct.pack("<BB", 0, 0))
        _try_raw_tx_rx(drv, MSG_SET_END_EFFECTOR_SUCTION, CTRL_READ)

        print("\n[4/4] 진단 안내")
        print("  - 테스트 A에서만 소리/흡착 작동 -> 즉시 실행(ctrl=0x01) + 무응답 처리 정상 (수정 코드와 동일)")
        print("  - 테스트 B에서만 소리/흡착 작동 -> queued=True 모드 사용 필요 (로그 공유 부탁)")
        print("  - A, B 모두 무음이지만 Readback이 01 01로 응답 -> Dobot 본체 후면 SW1(전원)·GP1(신호) 케이블 및 에어 펌프 박스 전원 확인 필요")
        print(f"  - 참고 GetPose 패킷: {_fmt_hex(build_packet(MSG_GET_POSE, CTRL_READ))}")
    finally:
        drv.close()


if __name__ == "__main__":
    main()
