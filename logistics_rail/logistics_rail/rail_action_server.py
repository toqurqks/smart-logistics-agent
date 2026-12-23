"""
ROS 2 Humble 컨베이어 벨트 Action/Service/Topic 서버 노드 (`logistics_rail / rail_action_server`).

제공 인터페이스:
  - Action  : `/rail/transfer` (`logistics_interfaces/action/RailTransfer`)
      * `goal.distance_m > 0.0`이면 이송 시간(초)으로 사용, `0.0`이면 `transfer_duration_sec` 사용
      * `goal.target_zone`에 `:CW` 또는 `:CCW` 접미사가 있으면 방향 오버라이드
  - Services (`std_srvs/srv/Trigger`):
      * `/rail/start`  : 연속 가동 시작
      * `/rail/stop`   : 진행 중인 이송 취소 + 즉시 정지(최대 3회 확인)
      * `/rail/status` : JSON 문자열로 연결/운전/방향/서보각/설정 반환
  - Topic   : `/rail/servo_angle` (`std_msgs/msg/Int32`, 90~180° 클램핑)

백엔드(`backend` 파라미터):
  - `tcp`  (기본): Ubuntu PC에서 실행하며 라즈베리파이 5 `conveyor_server.py` (TCP :5005)와 브리지
  - `mock`       : 하드웨어 미연결 테스트용 가상 컨베이어
"""

from __future__ import annotations

import json
import socket
import threading
import time
from typing import Any

import rclpy
from logistics_interfaces.action import RailTransfer
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Int32
from std_srvs.srv import Trigger


def parse_zone_and_direction(target_zone: str, default_direction: str) -> tuple[str, str]:
    """`target_zone` 접미사(`:CW` / `:CCW`)가 있으면 방향 오버라이드로 분리합니다."""
    raw = (target_zone or "SOARM_SORT_ZONE").strip()
    eff_default = "CW" if (default_direction or "").strip().upper() == "CW" else "CCW"
    upper = raw.upper()
    if upper.endswith(":CW"):
        return raw[:-3] or "SOARM_SORT_ZONE", "CW"
    if upper.endswith(":CCW"):
        return raw[:-4] or "SOARM_SORT_ZONE", "CCW"
    return raw, eff_default


def clamp_servo_angle(angle: int) -> int:
    return max(90, min(180, int(angle)))


class TcpConveyorBackend:
    """Raspberry Pi 5 `/home/rp5/conveyor_server.py` TCP JSON-line 백엔드."""

    name = "tcp"

    def __init__(self, host: str, port: int, default_direction: str = "CCW") -> None:
        self.host = host
        self.port = int(port)
        self.default_direction = "CW" if default_direction.strip().upper() == "CW" else "CCW"

    def _start_cmd_name(self, direction: str | None = None) -> str:
        eff = (direction or self.default_direction).strip().upper()
        return "START_CW" if eff == "CW" else "START_CCW"

    def _send_cmd(self, payload: dict[str, Any], timeout_sec: float = 2.0) -> dict[str, Any]:
        raw = (json.dumps(payload) + "\n").encode("utf-8")
        with socket.create_connection((self.host, self.port), timeout=timeout_sec) as sock:
            sock.settimeout(timeout_sec)
            sock.sendall(raw)
            with sock.makefile("rb") as stream:
                line = stream.readline(1024)
        if not line:
            raise RuntimeError(f"컨베이어 서버({self.host}:{self.port})가 빈 응답을 반환했습니다.")
        reply = json.loads(line.decode("utf-8").strip())
        if not isinstance(reply, dict) or reply.get("ok") is not True:
            raise RuntimeError(f"컨베이어 명령 실패 ({payload.get('cmd')}): {reply}")
        return reply

    def get_status(self, transfer_sec: float) -> dict[str, Any]:
        try:
            reply = self._send_cmd({"cmd": "STATUS"}, timeout_sec=1.5)
            return {
                "connected": True,
                "running": bool(reply.get("running", False)),
                "direction": str(reply.get("direction", self.default_direction)),
                "angle": int(reply.get("angle", 135)),
                "transfer_sec": float(transfer_sec),
                "backend": self.name,
                "host": self.host,
                "port": self.port,
            }
        except Exception as exc:
            return {
                "connected": False,
                "running": False,
                "direction": self.default_direction,
                "angle": 135,
                "transfer_sec": float(transfer_sec),
                "backend": self.name,
                "host": self.host,
                "port": self.port,
                "error": str(exc),
            }

    def start(self, direction: str | None = None) -> dict[str, Any]:
        cmd = self._start_cmd_name(direction)
        eff_dir = "CW" if cmd == "START_CW" else "CCW"
        reply = self._send_cmd({"cmd": cmd}, timeout_sec=2.0)
        return {"ok": True, "running": bool(reply.get("running", True)), "direction": eff_dir}

    def stop_with_retry(self) -> dict[str, Any]:
        last_err: Exception | None = None
        for _ in range(3):
            try:
                reply = self._send_cmd({"cmd": "STOP"}, timeout_sec=1.5)
                return {"ok": True, "running": bool(reply.get("running", False))}
            except Exception as exc:
                last_err = exc
                time.sleep(0.15)
        raise RuntimeError(f"컨베이어 STOP 응답 확인 실패 ({self.host}:{self.port}): {last_err}")

    def set_servo(self, angle: int) -> dict[str, Any]:
        clamped = clamp_servo_angle(angle)
        reply = self._send_cmd({"cmd": "SERVO", "angle": clamped}, timeout_sec=3.0)
        return {"ok": True, "angle": int(reply.get("angle", clamped))}


class MockConveyorBackend:
    """하드웨어 미연결 테스트용 가상 컨베이어 백엔드."""

    name = "mock"

    def __init__(self, default_direction: str = "CCW") -> None:
        self.host = "mock://conveyor"
        self.port = 0
        self.default_direction = "CW" if default_direction.strip().upper() == "CW" else "CCW"
        self._running = False
        self._angle = 135
        self._direction = self.default_direction

    def get_status(self, transfer_sec: float) -> dict[str, Any]:
        return {
            "connected": True,
            "running": self._running,
            "direction": self._direction,
            "angle": self._angle,
            "transfer_sec": float(transfer_sec),
            "backend": self.name,
            "host": self.host,
            "port": self.port,
        }

    def start(self, direction: str | None = None) -> dict[str, Any]:
        eff = (direction or self.default_direction).strip().upper()
        self._direction = "CW" if eff == "CW" else "CCW"
        self._running = True
        return {"ok": True, "running": True, "direction": self._direction}

    def stop_with_retry(self) -> dict[str, Any]:
        self._running = False
        return {"ok": True, "running": False}

    def set_servo(self, angle: int) -> dict[str, Any]:
        self._angle = clamp_servo_angle(angle)
        return {"ok": True, "angle": self._angle}


class LogisticsRailActionServer(Node):
    def __init__(self) -> None:
        super().__init__("logistics_rail_node")

        self.declare_parameter("action_name", "/rail/transfer")
        self.declare_parameter("start_service", "/rail/start")
        self.declare_parameter("stop_service", "/rail/stop")
        self.declare_parameter("status_service", "/rail/status")
        self.declare_parameter("servo_topic", "/rail/servo_angle")
        self.declare_parameter("backend", "tcp")
        self.declare_parameter("tcp_host", "192.168.110.137")
        self.declare_parameter("tcp_port", 5005)
        self.declare_parameter("direction", "CCW")
        self.declare_parameter("transfer_duration_sec", 4.0)

        self.action_name = str(self.get_parameter("action_name").value)
        self.start_service_name = str(self.get_parameter("start_service").value)
        self.stop_service_name = str(self.get_parameter("stop_service").value)
        self.status_service_name = str(self.get_parameter("status_service").value)
        self.servo_topic_name = str(self.get_parameter("servo_topic").value)
        backend_name = str(self.get_parameter("backend").value).strip().lower()
        tcp_host = str(self.get_parameter("tcp_host").value).strip()
        tcp_port = int(self.get_parameter("tcp_port").value)
        self.default_direction = str(self.get_parameter("direction").value).strip().upper()
        self.transfer_duration_sec = float(self.get_parameter("transfer_duration_sec").value)

        if backend_name == "mock":
            self.backend: TcpConveyorBackend | MockConveyorBackend = MockConveyorBackend(
                default_direction=self.default_direction
            )
        else:
            self.backend = TcpConveyorBackend(
                host=tcp_host,
                port=tcp_port,
                default_direction=self.default_direction,
            )

        self._lock = threading.Lock()
        self._cancel_event = threading.Event()
        self._cb_group = ReentrantCallbackGroup()

        self._action_server = ActionServer(
            self,
            RailTransfer,
            self.action_name,
            execute_callback=self._execute_transfer,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self._cb_group,
        )
        self._start_srv = self.create_service(
            Trigger,
            self.start_service_name,
            self._handle_start,
            callback_group=self._cb_group,
        )
        self._stop_srv = self.create_service(
            Trigger,
            self.stop_service_name,
            self._handle_stop,
            callback_group=self._cb_group,
        )
        self._status_srv = self.create_service(
            Trigger,
            self.status_service_name,
            self._handle_status,
            callback_group=self._cb_group,
        )
        self._servo_sub = self.create_subscription(
            Int32,
            self.servo_topic_name,
            self._on_servo_angle,
            10,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f"Rail ROS 2 서버 준비 완료: backend={self.backend.name} ({self.backend.host}:{self.backend.port}), "
            f"dir={self.default_direction}, dur={self.transfer_duration_sec:.1f}s, "
            f"action={self.action_name}, services=[{self.start_service_name}, {self.stop_service_name}, "
            f"{self.status_service_name}], topic={self.servo_topic_name}"
        )

    def _on_goal(self, _goal_request: Any) -> Any:
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle: Any) -> Any:
        self._cancel_event.set()
        return CancelResponse.ACCEPT

    def _execute_transfer(self, goal_handle: Any) -> Any:
        goal = goal_handle.request
        result = RailTransfer.Result()
        fb = RailTransfer.Feedback()

        raw_dur = float(getattr(goal, "distance_m", 0.0) or 0.0)
        duration_sec = max(0.1, raw_dur if raw_dur > 0.0 else self.transfer_duration_sec)
        zone, eff_dir = parse_zone_and_direction(
            str(getattr(goal, "target_zone", "SOARM_SORT_ZONE")),
            self.default_direction,
        )

        def _pub_fb(phase: str, progress: float) -> None:
            fb.phase = phase
            fb.progress = float(max(0.0, min(1.0, progress)))
            goal_handle.publish_feedback(fb)

        self._cancel_event.clear()
        started = False
        with self._lock:
            try:
                _pub_fb("STARTING", 0.10)
                self.backend.start(eff_dir)
                started = True

                deadline = time.monotonic() + duration_sec
                while time.monotonic() < deadline:
                    if self._cancel_event.is_set() or getattr(goal_handle, "is_cancel_requested", False):
                        _pub_fb("STOPPING", 0.95)
                        goal_handle.canceled()
                        result.success = False
                        result.arrived_at_end = False
                        result.message = f"[ROS2 Rail] 취소/정지 요청으로 이송 중단 ({zone})"
                        return result
                    elapsed = duration_sec - (deadline - time.monotonic())
                    prog = 0.20 + 0.70 * min(1.0, max(0.0, elapsed / duration_sec))
                    _pub_fb("TRANSFERRING", prog)
                    time.sleep(min(0.15, max(0.02, deadline - time.monotonic())))

                _pub_fb("STOPPING", 0.95)
                goal_handle.succeed()
                result.success = True
                result.arrived_at_end = True
                result.message = (
                    f"[ROS2 Rail ({self.backend.name})] 정량 이송 완료 "
                    f"({eff_dir}, {duration_sec:.1f}초 구동 후 자동 정지, {zone})"
                )
                return result
            except Exception as exc:
                goal_handle.abort()
                result.success = False
                result.arrived_at_end = False
                result.message = f"[ROS2 Rail] 이송 오류: {exc}"
                self.get_logger().error(result.message)
                return result
            finally:
                if started:
                    try:
                        self.backend.stop_with_retry()
                    except Exception as exc:
                        self.get_logger().warn(f"이송 종료 STOP 확인 실패: {exc}")

    def _handle_start(self, _req: Any, res: Any) -> Any:
        try:
            self._cancel_event.clear()
            reply = self.backend.start(self.default_direction)
            res.success = True
            res.message = f"컨베이어 연속 가동 시작 ({reply.get('direction', self.default_direction)})"
        except Exception as exc:
            res.success = False
            res.message = f"컨베이어 시작 실패: {exc}"
        return res

    def _handle_stop(self, _req: Any, res: Any) -> Any:
        self._cancel_event.set()
        try:
            self.backend.stop_with_retry()
            res.success = True
            res.message = "컨베이어 정지 확인 완료"
        except Exception as exc:
            res.success = False
            res.message = f"컨베이어 정지 실패: {exc}"
        return res

    def _handle_status(self, _req: Any, res: Any) -> Any:
        st = self.backend.get_status(self.transfer_duration_sec)
        res.success = bool(st.get("connected", False))
        res.message = json.dumps(st, ensure_ascii=False)
        return res

    def _on_servo_angle(self, msg: Any) -> None:
        angle = clamp_servo_angle(int(msg.data))
        try:
            self.backend.set_servo(angle)
            self.get_logger().info(f"[Rail Servo] 각도 이동 완료: {angle}°")
        except Exception as exc:
            self.get_logger().warn(f"[Rail Servo] 이동 실패 ({angle}°): {exc}")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LogisticsRailActionServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
