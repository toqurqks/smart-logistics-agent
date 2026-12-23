"""ROS 2 컨베이어 벨트 패키지(`logistics_rail`) 및 `ROS2RailAdapter` 단위 테스트."""

from __future__ import annotations

import asyncio
import importlib
import json
import socketserver
import sys
import threading
import types
from pathlib import Path

from config import ServerConfig


def _load_rail_server_module(monkeypatch):
    rail_pkg_root = Path(__file__).resolve().parents[2] / "logistics_rail"
    if str(rail_pkg_root) not in sys.path:
        sys.path.insert(0, str(rail_pkg_root))

    class _FakeResult:
        success = False
        arrived_at_end = False
        message = ""

    class _FakeFeedback:
        phase = ""
        progress = 0.0

    class _FakeAction:
        Result = _FakeResult
        Feedback = _FakeFeedback

    for mod_name, attrs in (
        ("rclpy", {}),
        ("rclpy.action", {"ActionServer": object, "CancelResponse": object, "GoalResponse": object}),
        ("rclpy.callback_groups", {"ReentrantCallbackGroup": object}),
        ("rclpy.executors", {"MultiThreadedExecutor": object}),
        ("rclpy.node", {"Node": object}),
        ("std_msgs", {}),
        ("std_msgs.msg", {"Int32": object}),
        ("std_srvs", {}),
        ("std_srvs.srv", {"Trigger": object}),
        ("logistics_interfaces", {}),
        ("logistics_interfaces.action", {"RailTransfer": _FakeAction}),
    ):
        if mod_name not in sys.modules:
            stub = types.ModuleType(mod_name)
            for k, v in attrs.items():
                setattr(stub, k, v)
            monkeypatch.setitem(sys.modules, mod_name, stub)

    return importlib.import_module("logistics_rail.rail_action_server")


def test_rail_action_server_tcp_backend_and_cancel_stop(monkeypatch) -> None:
    mod = _load_rail_server_module(monkeypatch)

    assert mod.parse_zone_and_direction("SOARM_SORT_ZONE", "CCW") == ("SOARM_SORT_ZONE", "CCW")
    assert mod.parse_zone_and_direction("SOARM_SORT_ZONE:CW", "CCW") == ("SOARM_SORT_ZONE", "CW")
    assert mod.parse_zone_and_direction("ZONE_A:ccw", "CW") == ("ZONE_A", "CCW")
    assert mod.clamp_servo_angle(50) == 90
    assert mod.clamp_servo_angle(220) == 180

    state = {"running": False, "direction": "CCW", "angle": 135, "cmds": []}

    class _Handler(socketserver.StreamRequestHandler):
        def handle(self) -> None:
            raw = self.rfile.readline(1024).decode("utf-8").strip()
            if not raw:
                return
            req = json.loads(raw)
            cmd = req.get("cmd")
            state["cmds"].append(cmd)
            if cmd == "START_CW":
                state["running"] = True
                state["direction"] = "CW"
            elif cmd == "START_CCW":
                state["running"] = True
                state["direction"] = "CCW"
            elif cmd == "STOP":
                state["running"] = False
            elif cmd == "SERVO":
                state["angle"] = int(req.get("angle", 135))
            reply = {
                "ok": True,
                "running": state["running"],
                "direction": state["direction"],
                "angle": state["angle"],
            }
            self.wfile.write((json.dumps(reply) + "\n").encode("utf-8"))

    class _Server(socketserver.ThreadingTCPServer):
        allow_reuse_address = True

    with _Server(("127.0.0.1", 0), _Handler) as tcp_srv:
        port = tcp_srv.server_address[1]
        t = threading.Thread(target=tcp_srv.serve_forever, daemon=True)
        t.start()
        try:
            node = mod.LogisticsRailActionServer.__new__(mod.LogisticsRailActionServer)
            node.backend = mod.TcpConveyorBackend("127.0.0.1", port, default_direction="CCW")
            node.default_direction = "CCW"
            node.transfer_duration_sec = 0.2
            node._lock = threading.Lock()
            node._cancel_event = threading.Event()
            node.get_logger = lambda: types.SimpleNamespace(
                info=lambda *_a, **_k: None,
                warn=lambda *_a, **_k: None,
                error=lambda *_a, **_k: None,
            )

            # 1. Status / Start / Stop / Servo
            res_st = types.SimpleNamespace(success=False, message="")
            node._handle_status(None, res_st)
            st_json = json.loads(res_st.message)
            assert res_st.success is True
            assert st_json["connected"] is True
            assert st_json["direction"] == "CCW"

            res_start = types.SimpleNamespace(success=False, message="")
            node._handle_start(None, res_start)
            assert res_start.success is True and state["running"] is True

            node._on_servo_angle(types.SimpleNamespace(data=210))
            assert state["angle"] == 180

            res_stop = types.SimpleNamespace(success=False, message="")
            node._handle_stop(None, res_stop)
            assert res_stop.success is True and state["running"] is False

            # 2. 정량 이송 Action (`:CW` 오버라이드 + 0.15초)
            phases: list[str] = []
            flags = {"succeeded": False, "canceled": False}
            gh = types.SimpleNamespace(
                request=types.SimpleNamespace(
                    job_id="rail_test_1",
                    target_zone="SOARM_SORT_ZONE:CW",
                    distance_m=0.15,
                ),
                is_cancel_requested=False,
                publish_feedback=lambda fb: phases.append(fb.phase),
                succeed=lambda: flags.__setitem__("succeeded", True),
                canceled=lambda: flags.__setitem__("canceled", True),
                abort=lambda: None,
            )
            tr_res = node._execute_transfer(gh)
            assert flags["succeeded"] is True
            assert tr_res.success is True and tr_res.arrived_at_end is True
            assert state["direction"] == "CW"
            assert state["running"] is False  # finally에서 STOP 보장
            assert phases[0] == "STARTING" and phases[-1] == "STOPPING"

            # 3. 취소 시 즉시 STOP 보장
            gh_cancel = types.SimpleNamespace(
                request=types.SimpleNamespace(
                    job_id="rail_test_cancel",
                    target_zone="SOARM_SORT_ZONE",
                    distance_m=2.0,
                ),
                is_cancel_requested=True,
                publish_feedback=lambda _fb: None,
                succeed=lambda: flags.__setitem__("succeeded", True),
                canceled=lambda: flags.__setitem__("canceled", True),
                abort=lambda: None,
            )
            c_res = node._execute_transfer(gh_cancel)
            assert flags["canceled"] is True
            assert c_res.success is False and c_res.arrived_at_end is False
            assert state["running"] is False
        finally:
            tcp_srv.shutdown()


def test_ros2_rail_adapter_extended_methods(monkeypatch) -> None:
    import adapters.ros2_adapters as ra

    class _FakeGoal:
        job_id = ""
        target_zone = ""
        distance_m = 0.0

    class _FakeRailAction:
        Goal = _FakeGoal

    class _FakeInt32:
        def __init__(self) -> None:
            self.data = 0

    monkeypatch.setattr(ra, "RailTransfer", _FakeRailAction, raising=False)
    monkeypatch.setattr(ra, "Int32", _FakeInt32, raising=False)
    monkeypatch.setattr(ra, "Trigger", types.SimpleNamespace(Request=lambda: object()), raising=False)

    published: list[int] = []
    sent_goals: list[_FakeGoal] = []
    stop_calls = {"n": 0}
    start_calls = {"n": 0}

    class _FakeClient:
        def __init__(self, kind: str) -> None:
            self.kind = kind

        def wait_for_service(self, timeout_sec: float = 1.0) -> bool:
            return True

        def call_async(self, _req):
            if self.kind == "status":
                return types.SimpleNamespace(
                    success=True,
                    message=json.dumps(
                        {
                            "connected": True,
                            "running": False,
                            "direction": "CCW",
                            "angle": 140,
                            "transfer_sec": 4.0,
                            "backend": "tcp",
                            "host": "192.168.110.137",
                            "port": 5005,
                        }
                    ),
                )
            if self.kind == "start":
                start_calls["n"] += 1
                return types.SimpleNamespace(success=True, message="started")
            stop_calls["n"] += 1
            return types.SimpleNamespace(success=True, message="stopped")

    class _FakeBridge:
        async def await_ros_future(self, val):
            return val

    class _FakeActionClient:
        def wait_for_server(self, timeout_sec: float = 1.0) -> bool:
            return True

        def send_goal_async(self, goal, feedback_callback=None):
            sent_goals.append(goal)
            return types.SimpleNamespace(
                accepted=True,
                get_result_async=lambda: types.SimpleNamespace(
                    result=types.SimpleNamespace(success=True, arrived_at_end=True, message="done")
                ),
            )

    adapter = ra.ROS2RailAdapter.__new__(ra.ROS2RailAdapter)
    adapter.bridge = _FakeBridge()
    adapter.cfg = ServerConfig(rail_mode="ros2")
    adapter.action_name = "/rail/transfer"
    adapter._active_goal_handle = None
    adapter.action_client = _FakeActionClient()
    adapter.start_client = _FakeClient("start")
    adapter.stop_client = _FakeClient("stop")
    adapter.status_client = _FakeClient("status")
    adapter.servo_pub = types.SimpleNamespace(publish=lambda msg: published.append(msg.data))

    st = asyncio.run(adapter.get_status())
    assert st["connected"] is True and st["angle"] == 140 and st["direction"] == "CCW"
    assert asyncio.run(adapter.start())["running"] is True
    assert start_calls["n"] == 1
    assert asyncio.run(adapter.stop())["running"] is False
    assert stop_calls["n"] == 1
    assert asyncio.run(adapter.set_servo(250))["angle"] == 180
    assert published == [180]

    tr = asyncio.run(adapter.transfer("job_r", "SOARM_SORT_ZONE", duration_sec=3.5, direction="CW"))
    assert tr.success is True
    assert sent_goals[0].distance_m == 3.5
    assert sent_goals[0].target_zone == "SOARM_SORT_ZONE:CW"

    asyncio.run(adapter.emergency_stop())
    assert stop_calls["n"] == 2
