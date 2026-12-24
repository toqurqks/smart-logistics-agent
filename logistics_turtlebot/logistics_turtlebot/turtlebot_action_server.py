"""
ROS 2 Humble TurtleBot3 Waffle Pi 6호기 자율주행 Action/Service 서버 노드
(`logistics_turtlebot / turtlebot_action_server`).

조원의 SLAM/Nav2 경로 자료(`routes36/`)를 그대로 보존·래핑하여 중앙 관제 서버와 연동합니다.

제공 인터페이스:
  - Action  : `/turtlebot/deliver` (`logistics_interfaces/action/TurtleBotDeliver`)
      * `job_id` 프리픽스 규칙:
          - `check:outbound:...` / `check:return:...` / `check:align_a:...` -> 이동 없는 점검 전용
          - `route:outbound[:phase]:...` -> `A -> wp_1 -> wp_2 -> B` (phase: start|left|1|2|B|candidate)
          - `route:return[:from_phase]:...` -> `B -> wp_2 -> wp_1 -> stage -> A` (from_phase: B|wp_1|stage)
          - 프리픽스 없음 -> `target_pose`와 `A`/`B` 거리를 비교해 `return` vs `outbound` 자동 판별
  - Services (`std_srvs/srv/Trigger`):
      * `/turtlebot/status`  : JSON 문자열로 연결/백엔드/dry_run/지도/A·B 좌표/경유점 반환
      * `/turtlebot/check`   : 이동 없는 사전 점검 (`outbound_trace/repeat.py` read-only)
      * `/turtlebot/align_a` : A 지점 정지 LiDAR 정렬 점검 (`align_A36.py` read-only)
      * `/turtlebot/stop`    : 실행 중인 주행 서브프로세스 즉시 취소

안전 기본값:
  - `dry_run:=true` (기본): 명시적으로 `-p dry_run:=false`를 지정하기 전까지 `--execute`/`--execute-from`/`--apply`를 절대 전달하지 않습니다.
"""

from __future__ import annotations

import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

import yaml

try:
    import rclpy
    from logistics_interfaces.action import TurtleBotDeliver
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from std_srvs.srv import Trigger

    ROS2_AVAILABLE = True
except ImportError:
    rclpy = None  # type: ignore[assignment]
    TurtleBotDeliver = None  # type: ignore[assignment]
    ActionServer = object  # type: ignore[assignment, misc]
    CancelResponse = object  # type: ignore[assignment, misc]
    GoalResponse = object  # type: ignore[assignment, misc]
    ReentrantCallbackGroup = object  # type: ignore[assignment, misc]
    MultiThreadedExecutor = object  # type: ignore[assignment, misc]
    Node = object  # type: ignore[assignment, misc]
    Trigger = object  # type: ignore[assignment, misc]
    ROS2_AVAILABLE = False

DEFAULT_ROUTES_DIR = Path(__file__).resolve().parent / "routes36"
BUNDLED_ODOM_AMCL_DIR = Path(__file__).resolve().parent / "odom_amcl_kit"
DEFAULT_ODOM_AMCL_DIR = (
    Path("/home/ssafy/Downloads/turtle/Odom_AMCL_Kit")
    if Path("/home/ssafy/Downloads/turtle/Odom_AMCL_Kit").exists()
    else BUNDLED_ODOM_AMCL_DIR
)
VALID_OUTBOUND_PHASES = {"start", "left", "1", "2", "B", "candidate"}
VALID_RETURN_PHASES = {"B", "wp_1", "stage"}
_DIST_RE = re.compile(r"\bd=([0-9]+(?:\.[0-9]+)?)m\b")


# =============================================================================
# 순수 유틸 함수 (ROS 2 미설치 환경에서도 단위 테스트 가능)
# =============================================================================
def load_routes36_summary(routes_dir: Path | str = DEFAULT_ROUTES_DIR) -> dict[str, Any]:
    """병합된 `routes36/` YAML 파일들에서 지도 및 `A`, `wp_1`, `wp_2`, `B` 좌표를 읽어옵니다."""
    base = Path(routes_dir)
    out_data = yaml.safe_load((base / "soarm_outbound.yaml").read_text(encoding="utf-8"))
    ret_data = yaml.safe_load((base / "soarm_return.yaml").read_text(encoding="utf-8"))
    dock_data = yaml.safe_load((base / "return_dock.yaml").read_text(encoding="utf-8"))

    pose_a = dict(out_data["start"])
    out_wps = [dict(p) for p in out_data.get("waypoints", [])]
    pose_b = dict(ret_data["start"])
    return {
        "routes_dir": str(base),
        "frame_id": str(out_data.get("frame_id", "map")),
        "map_file": str(out_data.get("map_file", "soarm_map.yaml")),
        "pose_a": pose_a,
        "pose_b": pose_b,
        "outbound_waypoints": out_wps,
        "return_waypoints": [dict(p) for p in ret_data.get("waypoints", [])],
        "stage_distance_m": float(dock_data.get("stage_distance_m", 0.70)),
        "position_tolerance_m": float(dock_data.get("position_tolerance_m", 0.02)),
        "yaw_tolerance_deg": float(dock_data.get("yaw_tolerance_deg", 3.0)),
    }


def _normalize_outbound_phase(raw: str | None) -> str:
    if not raw:
        return "candidate"
    val = raw.strip()
    if val.upper() == "B":
        return "B"
    low = val.lower()
    if low in {"start", "left", "1", "2", "candidate"}:
        return low
    return "candidate"


def _normalize_return_phase(raw: str | None) -> str:
    if not raw:
        return "B"
    val = raw.strip()
    if val.upper() == "B":
        return "B"
    low = val.lower()
    if low in {"wp_1", "stage"}:
        return low
    return "B"


def parse_turtlebot_request(
    job_id: str,
    target_x: float,
    target_y: float,
    routes: dict[str, Any],
) -> dict[str, Any]:
    """`job_id` 프리픽스 또는 목표 좌표로 실행 방향·단계·실행 여부를 결정합니다."""
    raw = (job_id or "").strip()
    parts = raw.split(":")
    head = parts[0].lower() if parts else ""

    if head == "check":
        sub = parts[1].lower() if len(parts) > 1 else "outbound"
        if sub == "align_a":
            return {"direction": "align_a", "phase": "align_a", "execute": False}
        if sub == "return":
            phase = _normalize_return_phase(parts[2] if len(parts) > 2 else None)
            return {"direction": "return", "phase": phase, "execute": False}
        phase = _normalize_outbound_phase(parts[2] if len(parts) > 2 else None)
        return {"direction": "outbound", "phase": phase, "execute": False}

    if head == "route":
        sub = parts[1].lower() if len(parts) > 1 else "return"
        if sub == "align_a":
            return {"direction": "align_a", "phase": "align_a", "execute": True}
        if sub == "outbound":
            phase = _normalize_outbound_phase(parts[2] if len(parts) > 2 else None)
            return {"direction": "outbound", "phase": phase, "execute": True}
        phase = _normalize_return_phase(parts[2] if len(parts) > 2 else None)
        return {"direction": "return", "phase": phase, "execute": True}

    # 프리픽스 없는 일반 job_id (state_machine STEP 06 등): A/B 중 가까운 쪽으로 판별
    pa = routes["pose_a"]
    pb = routes["pose_b"]
    dist_a = math.hypot(float(target_x) - float(pa["x"]), float(target_y) - float(pa["y"]))
    dist_b = math.hypot(float(target_x) - float(pb["x"]), float(target_y) - float(pb["y"]))
    if dist_a <= dist_b:
        return {"direction": "return", "phase": "B", "execute": True}
    return {"direction": "outbound", "phase": "candidate", "execute": True}


def build_route_command(
    req_spec: dict[str, Any],
    routes_dir: Path | str = DEFAULT_ROUTES_DIR,
    *,
    allow_execute: bool = False,
) -> tuple[list[str], Path]:
    """요청 스펙과 `allow_execute` 안전 플래그에 따라 조원 Nav2 스크립트 명령과 `cwd`를 생성합니다."""
    base = Path(routes_dir)
    direction = str(req_spec.get("direction", "outbound")).strip().lower()
    phase = str(req_spec.get("phase", "candidate"))
    do_exec = bool(allow_execute and req_spec.get("execute", False))

    if direction == "align_a":
        cmd = [sys.executable, str(base / "align_A36.py")]
        if do_exec:
            cmd.append("--apply")
        return cmd, base

    if direction == "return":
        ret_phase = _normalize_return_phase(phase)
        cmd = [sys.executable, str(base / "return_nav36.py")]
        if do_exec:
            cmd.extend(["--execute-from", ret_phase])
        return cmd, base

    out_phase = _normalize_outbound_phase(phase)
    if out_phase in {"start", "left", "1", "2", "B"}:
        cmd = [sys.executable, str(base / "outbound_nav36.py"), out_phase]
        if do_exec:
            cmd.append("--execute")
        return cmd, base

    cmd = [sys.executable, str(base / "outbound_trace" / "repeat.py")]
    if do_exec:
        cmd.append("--execute")
    return cmd, base


def load_odom_amcl_summary(
    odom_amcl_dir: Path | str = DEFAULT_ODOM_AMCL_DIR,
) -> dict[str, Any]:
    """`Odom_AMCL_Kit`의 `settings.yaml` 및 `routes.yaml`에서 왕복 경로 요약을 읽어옵니다."""
    base = Path(odom_amcl_dir)
    cfg = yaml.safe_load((base / "settings.yaml").read_text(encoding="utf-8"))
    routes = yaml.safe_load((base / "routes.yaml").read_text(encoding="utf-8"))
    missions = routes["missions"]
    outbound = [dict(p) for p in missions.get("outbound", [])]
    ret = [dict(p) for p in missions.get("return", [])]

    def _pose_dict(wp: dict[str, Any]) -> dict[str, Any]:
        p = wp["pose"]
        return {
            "name": str(wp["name"]),
            "x": float(p[0]),
            "y": float(p[1]),
            "yaw_rad": float(p[2]),
        }

    return {
        "routes_dir": str(base),
        "frame_id": "map",
        "map_file": str(cfg.get("map", "maps/soarm_map_v2.yaml")),
        "pose_a": _pose_dict(outbound[0]),
        "pose_b": _pose_dict(outbound[-1]),
        "outbound_waypoints": outbound,
        "return_waypoints": ret,
        "stage_distance_m": 0.0,
        "position_tolerance_m": 0.035,
        "yaw_tolerance_deg": 3.5,
    }


def build_odom_amcl_command(
    req_spec: dict[str, Any],
    odom_amcl_dir: Path | str = DEFAULT_ODOM_AMCL_DIR,
    *,
    allow_execute: bool = False,
) -> tuple[list[str], Path]:
    """요청 스펙과 안전 플래그(`allow_execute`)에 따라 `Odom_AMCL_Kit/run.sh` 명령을 생성합니다."""
    base = Path(odom_amcl_dir)
    direction = str(req_spec.get("direction", "outbound")).strip().lower()
    do_exec = bool(allow_execute and req_spec.get("execute", False))

    if direction == "align_a":
        return ["bash", str(base / "run.sh"), "check"], base

    mission_name = "return" if direction == "return" else "outbound"
    if do_exec:
        return ["bash", str(base / "run.sh"), "run", mission_name, "--execute", "--align-yaw"], base
    return ["bash", str(base / "run.sh"), "plan", mission_name], base


def parse_odom_amcl_result(
    rc: int,
    lines: list[str],
    *,
    do_exec: bool,
) -> tuple[bool, float, str]:
    """`Odom_AMCL_Kit/run.sh` stdout JSON 결과로 성공 여부를 엄격하게 판정합니다."""
    payload: dict[str, Any] | None = None
    for raw in reversed(lines):
        s = raw.strip()
        if not (s.startswith("{") and s.endswith("}")):
            continue
        try:
            obj = json.loads(s)
        except Exception:
            continue
        if isinstance(obj, dict):
            payload = obj
            break

    tail = lines[-1] if lines else f"exit={rc}"
    if rc != 0 or payload is None:
        return False, 1.0, tail

    status = str(payload.get("status", ""))
    if do_exec:
        if status == "mission_finished":
            return True, 0.0, f"mission_finished ({payload.get('mission')})"
        detail = payload.get("reason") or payload.get("stopped_at")
        return False, 1.0, f"{status}: {detail}"

    if status in {"preview", "stationary", "no_motion"}:
        return True, 0.0, f"{status} ({payload.get('mission', 'check')})"
    return False, 1.0, f"{status}: {payload.get('reason', '')}"


# =============================================================================
# ROS 2 Action / Service 노드
# =============================================================================
class LogisticsTurtleBotActionServer(Node):
    def __init__(self) -> None:
        super().__init__("logistics_turtlebot_node")

        self.declare_parameter("action_name", "/turtlebot/deliver")
        self.declare_parameter("status_service", "/turtlebot/status")
        self.declare_parameter("check_service", "/turtlebot/check")
        self.declare_parameter("align_service", "/turtlebot/align_a")
        self.declare_parameter("stop_service", "/turtlebot/stop")
        self.declare_parameter("backend", "nav2")
        self.declare_parameter("dry_run", True)
        self.declare_parameter("ros_domain_id", 36)
        self.declare_parameter("routes_dir", str(DEFAULT_ROUTES_DIR))
        self.declare_parameter("odom_amcl_dir", str(DEFAULT_ODOM_AMCL_DIR))

        self.action_name = str(self.get_parameter("action_name").value)
        self.status_service_name = str(self.get_parameter("status_service").value)
        self.check_service_name = str(self.get_parameter("check_service").value)
        self.align_service_name = str(self.get_parameter("align_service").value)
        self.stop_service_name = str(self.get_parameter("stop_service").value)
        self.backend = str(self.get_parameter("backend").value).strip().lower()
        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.ros_domain_id = int(self.get_parameter("ros_domain_id").value)
        self.routes_dir = Path(str(self.get_parameter("routes_dir").value))
        self.odom_amcl_dir = Path(str(self.get_parameter("odom_amcl_dir").value))
        self.routes = (
            load_odom_amcl_summary(self.odom_amcl_dir)
            if self.backend == "odom_amcl"
            else load_routes36_summary(self.routes_dir)
        )

        self._lock = threading.Lock()
        self._cancel_event = threading.Event()
        self._active_proc: subprocess.Popen[str] | None = None
        self._busy = False
        self._cb_group = ReentrantCallbackGroup()

        self._action_server = ActionServer(
            self,
            TurtleBotDeliver,
            self.action_name,
            execute_callback=self._execute_deliver,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self._cb_group,
        )
        self._status_srv = self.create_service(
            Trigger,
            self.status_service_name,
            self._handle_status,
            callback_group=self._cb_group,
        )
        self._check_srv = self.create_service(
            Trigger,
            self.check_service_name,
            self._handle_check,
            callback_group=self._cb_group,
        )
        self._align_srv = self.create_service(
            Trigger,
            self.align_service_name,
            self._handle_align_a,
            callback_group=self._cb_group,
        )
        self._stop_srv = self.create_service(
            Trigger,
            self.stop_service_name,
            self._handle_stop,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f"TurtleBot36 ROS 2 서버 준비 완료: backend={self.backend}, dry_run={self.dry_run}, "
            f"domain={self.ros_domain_id}, map={self.routes['map_file']}, action={self.action_name}"
        )

    def _status_dict(self) -> dict[str, Any]:
        return {
            "connected": True,
            "backend": self.backend,
            "dry_run": self.dry_run,
            "busy": self._busy,
            "ros_domain_id": self.ros_domain_id,
            "map_file": self.routes["map_file"],
            "routes_dir": str(self.routes_dir),
            "pose_a": self.routes["pose_a"],
            "pose_b": self.routes["pose_b"],
            "waypoints": self.routes["outbound_waypoints"],
            "stage_distance_m": self.routes["stage_distance_m"],
        }

    def _terminate_active_proc(self) -> None:
        proc = self._active_proc
        if proc is None or proc.poll() is not None:
            return
        try:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=2.0)
        except Exception:
            try:
                proc.terminate()
                proc.wait(timeout=2.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def _run_script(
        self,
        cmd: list[str],
        cwd: Path,
        *,
        on_line: Any | None = None,
        timeout_sec: float = 180.0,
    ) -> tuple[int, list[str]]:
        env = dict(os.environ)
        env["ROS_DOMAIN_ID"] = str(self.ros_domain_id)
        env["PYTHONUNBUFFERED"] = "1"
        lines: list[str] = []
        deadline = time.monotonic() + timeout_sec
        proc = subprocess.Popen(
            cmd,
            cwd=str(cwd),
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        self._active_proc = proc
        try:
            assert proc.stdout is not None
            for raw_line in proc.stdout:
                line = raw_line.strip()
                if line:
                    lines.append(line)
                    if on_line is not None:
                        on_line(line)
                if self._cancel_event.is_set() or time.monotonic() > deadline:
                    self._terminate_active_proc()
                    break
            rc = proc.wait(timeout=5.0)
            return rc, lines
        finally:
            self._terminate_active_proc()
            self._active_proc = None

    def _on_goal(self, _goal_request: Any) -> Any:
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle: Any) -> Any:
        self._cancel_event.set()
        self._terminate_active_proc()
        return CancelResponse.ACCEPT

    def _execute_mock_route(
        self,
        req_spec: dict[str, Any],
        pub_fb: Any,
        *,
        allow_execute: bool,
    ) -> tuple[bool, float, str]:
        direction = req_spec["direction"]
        phase = req_spec["phase"]
        do_exec = bool(allow_execute and req_spec["execute"])
        if direction == "align_a":
            pub_fb("CHECKING_LOAD", 0.0)
            time.sleep(0.05)
            return True, 0.0, "[TurtleBot MOCK] A 지점 정지 LiDAR 정렬 점검 통과 (이동 없음)"

        steps = (
            [("CHECKING_LOAD", 2.2), ("NAVIGATING", 1.2), ("NAVIGATING", 0.5), ("DOCKING", 0.0)]
            if direction == "outbound"
            else [("CHECKING_LOAD", 2.2), ("NAVIGATING", 1.4), ("NAVIGATING", 0.7), ("DOCKING", 0.0)]
        )
        if not do_exec:
            pub_fb("CHECKING_LOAD", 0.0)
            return (
                True,
                0.0,
                f"[TurtleBot MOCK] {direction}({phase}) 무이동 사전 점검 통과 (dry_run/check)",
            )
        for ph, rem in steps:
            if self._cancel_event.is_set():
                return False, rem, "[TurtleBot MOCK] 취소 요청으로 중단됨"
            pub_fb(ph, rem)
            time.sleep(0.05)
        route_text = "A→wp_1→wp_2→B" if direction == "outbound" else "B→wp_2→wp_1→stage→A"
        return True, 0.0, f"[TurtleBot MOCK] {route_text} 자율주행 완료"

    def _execute_deliver(self, goal_handle: Any) -> Any:
        goal = goal_handle.request
        result = TurtleBotDeliver.Result()
        fb = TurtleBotDeliver.Feedback()
        tx = float(goal.target_pose.pose.position.x)
        ty = float(goal.target_pose.pose.position.y)
        req_spec = parse_turtlebot_request(getattr(goal, "job_id", ""), tx, ty, self.routes)
        allow_execute = not self.dry_run

        def _pub_fb(phase: str, remaining_m: float) -> None:
            fb.phase = phase
            fb.distance_remaining_m = float(remaining_m)
            goal_handle.publish_feedback(fb)

        self._cancel_event.clear()
        with self._lock:
            self._busy = True
            try:
                if self.backend == "mock":
                    ok, rem, msg = self._execute_mock_route(
                        req_spec, _pub_fb, allow_execute=allow_execute
                    )
                    if ok:
                        goal_handle.succeed()
                    elif self._cancel_event.is_set():
                        goal_handle.canceled()
                    else:
                        goal_handle.abort()
                    result.success = ok
                    result.distance_remaining_m = float(rem)
                    result.message = msg
                    return result

                if self.backend == "odom_amcl":
                    do_exec = bool(allow_execute and req_spec["execute"])
                    cmd, cwd = build_odom_amcl_command(
                        req_spec, self.odom_amcl_dir, allow_execute=allow_execute
                    )
                    _pub_fb("CHECKING_LOAD", 0.0)
                    self.get_logger().info(
                        f"[TurtleBot OdomAMCL] 실행 명령 (dry_run={self.dry_run}): {' '.join(cmd)}"
                    )

                    last_phase = ["NAVIGATING"]
                    last_rem = [0.0]

                    def _on_amcl_line(line: str) -> None:
                        m = _DIST_RE.search(line)
                        if m:
                            last_rem[0] = float(m.group(1))
                        if "[replan" in line:
                            last_phase[0] = "REPLANNING"
                        elif "final_yaw_align" in line:
                            last_phase[0] = "DOCKING"
                        elif "[goto" in line:
                            last_phase[0] = "NAVIGATING"
                        _pub_fb(last_phase[0], last_rem[0])
                        self.get_logger().info(f"[TurtleBot OdomAMCL] {line}")

                    rc, lines = self._run_script(
                        cmd, cwd, on_line=_on_amcl_line, timeout_sec=300.0
                    )
                    if self._cancel_event.is_set():
                        tail = lines[-1] if lines else f"exit={rc}"
                        goal_handle.canceled()
                        result.success = False
                        result.distance_remaining_m = float(last_rem[0] or 1.0)
                        result.message = f"[TurtleBot OdomAMCL] 취소 요청으로 중단됨 ({tail})"
                        return result
                    ok, rem, summary = parse_odom_amcl_result(rc, lines, do_exec=do_exec)
                    mode_tag = "실이동" if do_exec else "무이동 점검"
                    if ok:
                        goal_handle.succeed()
                        result.success = True
                        result.distance_remaining_m = float(rem)
                        result.message = (
                            f"[TurtleBot OdomAMCL] {req_spec['direction']} {mode_tag} 완료: {summary}"
                        )
                        return result
                    goal_handle.abort()
                    result.success = False
                    result.distance_remaining_m = float(rem)
                    result.message = (
                        f"[TurtleBot OdomAMCL] {req_spec['direction']} {mode_tag} 실패(code={rc}): {summary}"
                    )
                    return result

                cmd, cwd = build_route_command(req_spec, self.routes_dir, allow_execute=allow_execute)
                _pub_fb("CHECKING_LOAD", 0.0)
                self.get_logger().info(f"[TurtleBot36] 실행 명령 (dry_run={self.dry_run}): {' '.join(cmd)}")

                last_phase = ["NAVIGATING"]

                def _on_line(line: str) -> None:
                    if "도착" in line or "AT_A" in line or "완료" in line:
                        last_phase[0] = "DOCKING"
                    _pub_fb(last_phase[0], 0.0)
                    self.get_logger().info(f"[TurtleBot36] {line}")

                rc, lines = self._run_script(cmd, cwd, on_line=_on_line)
                tail = lines[-1] if lines else f"exit={rc}"
                if self._cancel_event.is_set():
                    goal_handle.canceled()
                    result.success = False
                    result.distance_remaining_m = 1.0
                    result.message = f"[TurtleBot36] 취소 요청으로 중단됨 ({tail})"
                    return result
                if rc == 0:
                    goal_handle.succeed()
                    result.success = True
                    result.distance_remaining_m = 0.0
                    mode_tag = "무이동 점검" if not (allow_execute and req_spec["execute"]) else "실이동"
                    result.message = f"[TurtleBot36] {req_spec['direction']}({req_spec['phase']}) {mode_tag} 완료: {tail}"
                    return result
                goal_handle.abort()
                result.success = False
                result.distance_remaining_m = 1.0
                result.message = f"[TurtleBot36] 실행 실패(code={rc}): {tail}"
                return result
            except Exception as exc:
                goal_handle.abort()
                result.success = False
                result.distance_remaining_m = 1.0
                result.message = f"[TurtleBot36] 오류: {exc}"
                self.get_logger().error(result.message)
                return result
            finally:
                self._busy = False

    def _handle_status(self, _req: Any, res: Any) -> Any:
        res.success = True
        res.message = json.dumps(self._status_dict(), ensure_ascii=False)
        return res

    def _handle_check(self, _req: Any, res: Any) -> Any:
        if self.backend == "mock":
            res.success = True
            res.message = "[TurtleBot MOCK] A 출발지 및 outbound 3구간 무이동 점검 통과"
            return res
        if self.backend == "odom_amcl":
            cmd = ["bash", str(self.odom_amcl_dir / "run.sh"), "check"]
            self._cancel_event.clear()
            with self._lock:
                self._busy = True
                try:
                    rc, lines = self._run_script(cmd, self.odom_amcl_dir, timeout_sec=20.0)
                    ok, _rem, summary = parse_odom_amcl_result(rc, lines, do_exec=False)
                    res.success = ok
                    res.message = f"[TurtleBot OdomAMCL] {summary}"
                except Exception as exc:
                    res.success = False
                    res.message = f"사전 점검 오류: {exc}"
                finally:
                    self._busy = False
            return res
        cmd, cwd = build_route_command(
            {"direction": "outbound", "phase": "candidate", "execute": False},
            self.routes_dir,
            allow_execute=False,
        )
        self._cancel_event.clear()
        with self._lock:
            self._busy = True
            try:
                rc, lines = self._run_script(cmd, cwd, timeout_sec=45.0)
                tail = " | ".join(lines[-3:]) if lines else f"exit={rc}"
                res.success = rc == 0
                res.message = tail
            except Exception as exc:
                res.success = False
                res.message = f"사전 점검 오류: {exc}"
            finally:
                self._busy = False
        return res

    def _handle_align_a(self, _req: Any, res: Any) -> Any:
        if self.backend == "mock":
            res.success = True
            res.message = "[TurtleBot MOCK] A 지점 정지 LiDAR 정렬 점검 통과"
            return res
        if self.backend == "odom_amcl":
            cmd = ["bash", str(self.odom_amcl_dir / "run.sh"), "check"]
            self._cancel_event.clear()
            with self._lock:
                self._busy = True
                try:
                    rc, lines = self._run_script(cmd, self.odom_amcl_dir, timeout_sec=20.0)
                    ok, _rem, summary = parse_odom_amcl_result(rc, lines, do_exec=False)
                    res.success = ok
                    res.message = f"[TurtleBot OdomAMCL] {summary}"
                except Exception as exc:
                    res.success = False
                    res.message = f"정렬 점검 오류: {exc}"
                finally:
                    self._busy = False
            return res
        cmd, cwd = build_route_command(
            {"direction": "align_a", "phase": "align_a", "execute": False},
            self.routes_dir,
            allow_execute=False,
        )
        self._cancel_event.clear()
        with self._lock:
            self._busy = True
            try:
                rc, lines = self._run_script(cmd, cwd, timeout_sec=35.0)
                tail = " | ".join(lines[-3:]) if lines else f"exit={rc}"
                res.success = rc == 0
                res.message = tail
            except Exception as exc:
                res.success = False
                res.message = f"A 정렬 점검 오류: {exc}"
            finally:
                self._busy = False
        return res

    def _handle_stop(self, _req: Any, res: Any) -> Any:
        self._cancel_event.set()
        self._terminate_active_proc()
        res.success = True
        res.message = "TurtleBot36 주행/점검 취소 및 정지 요청 완료"
        return res


def main(args: list[str] | None = None) -> None:
    if not ROS2_AVAILABLE:
        raise RuntimeError("ROS 2 (rclpy) 환경을 먼저 소싱하세요.")
    rclpy.init(args=args)
    node = LogisticsTurtleBotActionServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._terminate_active_proc()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
