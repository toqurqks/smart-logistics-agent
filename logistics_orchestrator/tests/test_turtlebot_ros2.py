"""TurtleBot3 SLAM/Nav2 (`logistics_turtlebot` · `routes36`) 병합 및 통합 테스트."""

from __future__ import annotations

import asyncio
import json
import sys
import threading
import types
from pathlib import Path

from fastapi.testclient import TestClient

from config import ServerConfig
from main import create_app


def _import_turtlebot_server():
    tb_pkg_root = Path(__file__).resolve().parents[2] / "logistics_turtlebot"
    if str(tb_pkg_root) not in sys.path:
        sys.path.insert(0, str(tb_pkg_root))
    import logistics_turtlebot.turtlebot_action_server as mod

    return mod


def test_routes36_assets_and_command_safety() -> None:
    mod = _import_turtlebot_server()
    routes_dir = Path(mod.DEFAULT_ROUTES_DIR)
    assert (routes_dir / "soarm_map.pgm").exists()
    assert (routes_dir / "soarm_map.yaml").exists()
    assert (routes_dir / "outbound_nav36.py").exists()
    assert (routes_dir / "return_nav36.py").exists()
    assert (routes_dir / "align_A36.py").exists()
    assert (routes_dir / "outbound_trace" / "repeat.py").exists()

    summary = mod.load_routes36_summary(routes_dir)
    assert abs(summary["pose_a"]["x"] - 0.47097) < 1e-4
    assert abs(summary["pose_a"]["y"] - 1.13346) < 1e-4
    assert abs(summary["pose_b"]["x"] - 0.00952) < 1e-4
    assert abs(summary["pose_b"]["y"] - 0.18742) < 1e-4
    assert summary["stage_distance_m"] == 0.70

    # 프리픽스 없는 일반 job_id: A/B 가까운 쪽으로 자동 판별
    assert mod.parse_turtlebot_request("job_1", 0.47, 1.13, summary)["direction"] == "return"
    assert mod.parse_turtlebot_request("job_2", 0.01, 0.19, summary)["direction"] == "outbound"

    # check 프리픽스는 항상 execute=False
    chk = mod.parse_turtlebot_request("check:outbound:1", 0.0, 0.0, summary)
    assert chk == {"direction": "outbound", "phase": "1", "execute": False}

    # dry_run(allow_execute=False)일 때 --execute / --execute-from / --apply 절대 미포함
    out_req = mod.parse_turtlebot_request("route:outbound:candidate", 0.0, 0.0, summary)
    cmd_dry, cwd = mod.build_route_command(out_req, routes_dir, allow_execute=False)
    assert cwd == routes_dir
    assert "--execute" not in cmd_dry
    assert cmd_dry[1].endswith("outbound_trace/repeat.py")

    cmd_live, _ = mod.build_route_command(out_req, routes_dir, allow_execute=True)
    assert "--execute" in cmd_live

    ret_req = mod.parse_turtlebot_request("route:return:wp_1", 0.0, 0.0, summary)
    cmd_ret_dry, _ = mod.build_route_command(ret_req, routes_dir, allow_execute=False)
    assert "--execute-from" not in cmd_ret_dry
    cmd_ret_live, _ = mod.build_route_command(ret_req, routes_dir, allow_execute=True)
    assert cmd_ret_live[-2:] == ["--execute-from", "wp_1"]

    align_req = mod.parse_turtlebot_request("route:align_a", 0.0, 0.0, summary)
    cmd_al_dry, _ = mod.build_route_command(align_req, routes_dir, allow_execute=False)
    assert "--apply" not in cmd_al_dry
    cmd_al_live, _ = mod.build_route_command(align_req, routes_dir, allow_execute=True)
    assert "--apply" in cmd_al_live


def test_turtlebot_action_server_mock_and_ros2_adapter(monkeypatch) -> None:
    mod = _import_turtlebot_server()

    class _FakeResult:
        success = False
        distance_remaining_m = 0.0
        message = ""

    class _FakeFeedback:
        phase = ""
        distance_remaining_m = 0.0

    class _FakeAction:
        Result = _FakeResult
        Feedback = _FakeFeedback

    monkeypatch.setattr(mod, "TurtleBotDeliver", _FakeAction, raising=False)

    srv = mod.LogisticsTurtleBotActionServer.__new__(mod.LogisticsTurtleBotActionServer)
    srv.backend = "mock"
    srv.dry_run = True
    srv.ros_domain_id = 36
    srv.routes_dir = Path(mod.DEFAULT_ROUTES_DIR)
    srv.routes = mod.load_routes36_summary(srv.routes_dir)
    srv._lock = threading.Lock()
    srv._cancel_event = threading.Event()
    srv._active_proc = None
    srv._busy = False
    srv.get_logger = lambda: types.SimpleNamespace(
        info=lambda *_a, **_k: None,
        warn=lambda *_a, **_k: None,
        error=lambda *_a, **_k: None,
    )

    st_res = types.SimpleNamespace(success=False, message="")
    srv._handle_status(None, st_res)
    st_json = json.loads(st_res.message)
    assert st_res.success is True
    assert st_json["dry_run"] is True
    assert st_json["map_file"] == "soarm_map.yaml"

    def _run_goal(job_id: str, x: float, y: float):
        flags = {"succeeded": False}
        phases: list[str] = []
        gh = types.SimpleNamespace(
            request=types.SimpleNamespace(
                job_id=job_id,
                target_pose=types.SimpleNamespace(
                    pose=types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y, z=0.0))
                ),
            ),
            publish_feedback=lambda fb: phases.append(fb.phase),
            succeed=lambda: flags.__setitem__("succeeded", True),
            canceled=lambda: None,
            abort=lambda: None,
        )
        res = srv._execute_deliver(gh)
        return flags["succeeded"], res, phases

    ok, res, phases = _run_goal("check:outbound:candidate", 0.01, 0.19)
    assert ok and res.success and "무이동" in res.message
    assert phases == ["CHECKING_LOAD"]

    # dry_run=True일 때는 route: 요청도 무이동 점검으로 안전 실행
    ok, res, _ = _run_goal("route:return:B", 0.47, 1.13)
    assert ok and res.success and "dry_run/check" in res.message

    # dry_run=False일 때만 mock 실이동 시퀀스 실행
    srv.dry_run = False
    ok, res, phases = _run_goal("route:return:B", 0.47, 1.13)
    assert ok and res.success and "완료" in res.message
    assert "NAVIGATING" in phases and phases[-1] == "DOCKING"

    # ROS2TurtleBotAdapter 단위 테스트
    import adapters.ros2_adapters as ra

    class _FakeGoal:
        job_id = ""
        target_pose = None

    class _FakeDeliverAction:
        Goal = _FakeGoal

    monkeypatch.setattr(ra, "TurtleBotDeliver", _FakeDeliverAction, raising=False)
    monkeypatch.setattr(ra, "Trigger", types.SimpleNamespace(Request=lambda: object()), raising=False)
    monkeypatch.setattr(ra, "_pose3d_to_ros_pose_stamped", lambda p, _c: p)

    stop_calls = {"n": 0}
    sent_jobs: list[str] = []

    class _FakeClient:
        def __init__(self, kind: str) -> None:
            self.kind = kind

        def wait_for_service(self, timeout_sec: float = 1.0) -> bool:
            return True

        def call_async(self, _req):
            if self.kind == "status":
                return types.SimpleNamespace(success=True, message=json.dumps(st_json))
            if self.kind == "stop":
                stop_calls["n"] += 1
            return types.SimpleNamespace(success=True, message=f"{self.kind}_ok")

    class _FakeBridge:
        node = types.SimpleNamespace(get_clock=lambda: None)

        async def await_ros_future(self, val):
            return val

    class _FakeActionClient:
        def wait_for_server(self, timeout_sec: float = 1.0) -> bool:
            return True

        def send_goal_async(self, goal, feedback_callback=None):
            sent_jobs.append(goal.job_id)
            return types.SimpleNamespace(
                accepted=True,
                get_result_async=lambda: types.SimpleNamespace(
                    result=types.SimpleNamespace(success=True, distance_remaining_m=0.0, message="ok")
                ),
            )

    adapter = ra.ROS2TurtleBotAdapter.__new__(ra.ROS2TurtleBotAdapter)
    adapter.bridge = _FakeBridge()
    adapter.cfg = ServerConfig(turtlebot_mode="ros2")
    adapter.action_name = "/turtlebot/deliver"
    adapter._active_goal_handle = None
    adapter.action_client = _FakeActionClient()
    adapter.status_client = _FakeClient("status")
    adapter.check_client = _FakeClient("check")
    adapter.align_client = _FakeClient("align")
    adapter.stop_client = _FakeClient("stop")

    assert asyncio.run(adapter.get_status())["connected"] is True
    assert asyncio.run(adapter.check_route("outbound"))["ok"] is True
    assert asyncio.run(adapter.align_at_a())["ok"] is True
    assert asyncio.run(adapter.run_route("outbound", execute=False, phase="1")).success is True
    assert asyncio.run(adapter.run_route("return", execute=True, phase="B")).success is True
    assert sent_jobs == ["check:outbound:1", "route:return:B"]
    asyncio.run(adapter.emergency_stop())
    assert stop_calls["n"] == 1


def test_turtlebot_rest_endpoints() -> None:
    app = create_app(ServerConfig(default_adapter_mode="mock", robodk_enabled="false"))
    with TestClient(app) as client:
        st = client.get("/api/v1/turtlebot/status")
        assert st.status_code == 200
        assert st.json()["connected"] is True
        assert st.json()["map_file"] == "soarm_map.yaml"

        chk = client.post("/api/v1/turtlebot/check", json={"route": "outbound"})
        assert chk.status_code == 200 and chk.json()["ok"] is True

        al = client.post("/api/v1/turtlebot/check", json={"route": "align_a"})
        assert al.status_code == 200 and al.json()["ok"] is True

        bad = client.post("/api/v1/turtlebot/check", json={"route": "invalid"})
        assert bad.status_code == 422

        nav_dry = client.post("/api/v1/turtlebot/navigate", json={"route": "outbound", "execute": False})
        assert nav_dry.status_code == 200 and nav_dry.json()["success"] is True

        nav_bad = client.post("/api/v1/turtlebot/navigate", json={"route": "align_a"})
        assert nav_bad.status_code == 422

        stop = client.post("/api/v1/turtlebot/stop")
        assert stop.status_code == 200 and stop.json()["ok"] is True


def test_odom_amcl_backend_summary_commands_and_parser() -> None:
    mod = _import_turtlebot_server()
    kit_dir = Path(mod.BUNDLED_ODOM_AMCL_DIR)
    assert (kit_dir / "preview.py").exists()
    assert (kit_dir / "fastdds_unicast.xml").exists()
    summary = mod.load_odom_amcl_summary(kit_dir)
    assert summary["pose_a"]["name"] == "start"
    assert summary["pose_b"]["name"] == "goal"
    assert abs(summary["pose_a"]["x"] - 0.170378) < 1e-5
    assert abs(summary["pose_b"]["x"] - 0.384182) < 1e-5
    assert len(summary["outbound_waypoints"]) == 4
    assert len(summary["return_waypoints"]) == 4

    # allow_execute=False 일 때는 항상 plan 명령 (무이동), --execute 절대 미포함
    out_req = mod.parse_turtlebot_request("route:outbound:candidate", 0.0, 0.0, summary)
    cmd_dry, cwd = mod.build_odom_amcl_command(out_req, kit_dir, allow_execute=False)
    assert cwd == kit_dir
    assert cmd_dry[-2:] == ["plan", "outbound"]
    assert "--execute" not in cmd_dry

    cmd_live, _ = mod.build_odom_amcl_command(out_req, kit_dir, allow_execute=True)
    assert cmd_live[-4:] == ["run", "outbound", "--execute", "--align-yaw"]

    ret_req = mod.parse_turtlebot_request("route:return:B", 0.0, 0.0, summary)
    cmd_ret_live, _ = mod.build_odom_amcl_command(ret_req, kit_dir, allow_execute=True)
    assert cmd_ret_live[-4:] == ["run", "return", "--execute", "--align-yaw"]

    # align_a는 항상 check (무이동)
    align_req = mod.parse_turtlebot_request("check:align_a", 0.0, 0.0, summary)
    cmd_chk, _ = mod.build_odom_amcl_command(align_req, kit_dir, allow_execute=True)
    assert cmd_chk[-1] == "check"

    # 결과 JSON 파서 검증: rc=0 이어도 mission_finished가 아니면 실패 판정
    ok, rem, msg = mod.parse_odom_amcl_result(
        0,
        ["[goto outbound:1->point1] step=1 d=0.45m", '{"status": "mission_finished", "mission": "outbound"}'],
        do_exec=True,
    )
    assert ok is True and rem == 0.0 and "mission_finished" in msg

    ok_stop, rem_stop, msg_stop = mod.parse_odom_amcl_result(
        0,
        ['{"status": "mission_stopped", "stopped_at": 2, "reason": "outside segment"}'],
        do_exec=True,
    )
    assert ok_stop is False and rem_stop == 1.0 and "mission_stopped" in msg_stop

    ok_err, _rem_err, msg_err = mod.parse_odom_amcl_result(
        0,
        ['{"status": "error", "reason": "no scan"}'],
        do_exec=True,
    )
    assert ok_err is False and "error" in msg_err

    ok_prev, rem_prev, _ = mod.parse_odom_amcl_result(
        0,
        ['{"status": "preview", "mission": "outbound", "example": false}'],
        do_exec=False,
    )
    assert ok_prev is True and rem_prev == 0.0
