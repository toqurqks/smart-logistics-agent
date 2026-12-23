"""RoboDK 디지털 트윈 (`BlockFactory.rdk`) 기구학, 상태 연동, API 및 DOM ID 자동 검증 테스트."""

from __future__ import annotations

import asyncio
import math
import re
import time
from pathlib import Path
from typing import Any

from fastapi.testclient import TestClient

from config import ServerConfig
from core.robodk_twin import (
    BELT_START_POS,
    BLOCK_SLOTS,
    CART_FRAME_NAME,
    DOCK_POS,
    DOCK_YAW_RAD,
    HOME_POSES,
    LEFT_YAW_RAD,
    LINK_PREFIXES,
    LINK_SUFFIXES,
    OUTER_BOTTOM_POS,
    OUTER_TOP_POS,
    START_POS,
    TURN_POS,
    WORLD_FRAME_NAME,
    RoboDKDigitalTwin,
    compute_arm_ik_angles,
    dobot_base_mm_to_workcell_mm,
    waffle_odom_to_workcell_pose,
    waffle_outbound_poses,
    waffle_return_poses,
)
from main import create_app


class _FakeMat:
    def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0, yaw: float = 0.0) -> None:
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)
        self.yaw = float(yaw)

    def __mul__(self, other: _FakeMat) -> _FakeMat:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return _FakeMat(
            self.x + c * other.x - s * other.y,
            self.y + s * other.x + c * other.y,
            self.z + other.z,
            self.yaw + other.yaw,
        )

    def Pos(self) -> list[float]:
        return [self.x, self.y, self.z]


class _FakeItem:
    def __init__(self, name: str, item_id: int, parent: _FakeItem | None = None) -> None:
        self._name = name
        self.item = item_id
        self._parent = parent
        self._pose = _FakeMat()
        self.pose_history: list[_FakeMat] = []

    def Name(self) -> str:
        return self._name

    def Parent(self) -> _FakeItem | None:
        return self._parent

    def setParent(self, parent: _FakeItem) -> None:
        self._parent = parent

    def setParentStatic(self, parent: _FakeItem) -> None:
        self._parent = parent

    def setPose(self, pose: _FakeMat) -> None:
        self._pose = pose
        self.pose_history.append(pose)

    def PoseAbs(self) -> _FakeMat:
        if self._parent is not None:
            return self._parent.PoseAbs() * self._pose
        return self._pose


class _FakeRobolink:
    def __init__(self, _host: str, _port: int) -> None:
        world = _FakeItem(WORLD_FRAME_NAME, 1)
        cart = _FakeItem(CART_FRAME_NAME, 2, parent=world)
        cart.setPose(_FakeMat(*START_POS))
        self.frames = {
            WORLD_FRAME_NAME: world,
            CART_FRAME_NAME: cart,
        }
        self.objects: dict[str, _FakeItem] = {}
        next_id = 10
        for name in BLOCK_SLOTS:
            obj = _FakeItem(name, next_id, parent=cart)
            obj.setPose(_FakeMat(*BLOCK_SLOTS[name]))
            self.objects[name] = obj
            next_id += 1
        for prefix in LINK_PREFIXES:
            for suffix in LINK_SUFFIXES:
                lname = f"{prefix} {suffix}"
                self.objects[lname] = _FakeItem(lname, next_id, parent=world)
                next_id += 1
        self.commands: list[tuple[str, str]] = []
        self.render_calls = 0
        self.set_poses_calls = 0

    def Command(self, cmd: str, val: str) -> str:
        self.commands.append((cmd, val))
        return "OK"

    def ActiveStation(self) -> _FakeItem:
        return _FakeItem("BlockFactory", 99)

    def ItemList(self, item_type: int) -> list[_FakeItem]:
        if item_type == 3:
            return list(self.frames.values())
        return list(self.objects.values())

    def setPoses(self, items: list[_FakeItem], poses: list[_FakeMat]) -> None:
        self.set_poses_calls += 1
        for item, pose in zip(items, poses):
            item.setPose(pose)

    def Render(self, _always: bool | None = None) -> None:
        self.render_calls += 1


def _make_fake_twin(*, tick_sec: float = 0.0) -> tuple[RoboDKDigitalTwin, _FakeRobolink]:
    holder: dict[str, _FakeRobolink] = {}

    def _factory(host: str, port: int) -> _FakeRobolink:
        r = _FakeRobolink(host, port)
        holder["rdk"] = r
        return r

    cfg = ServerConfig(
        default_adapter_mode="mock",
        robodk_enabled="true",
        robodk_port=20501,
        robodk_tick_sec=tick_sec,
    )
    twin = RoboDKDigitalTwin(
        cfg,
        robolink_factory=_factory,
        transform_fns={
            "transl": lambda x, y, z: _FakeMat(x, y, z, 0.0),
            "roty": lambda _a: _FakeMat(0.0, 0.0, 0.0, 0.0),
            "rotz": lambda a: _FakeMat(0.0, 0.0, 0.0, a),
        },
        item_types={"frame": 3, "object": 5},
    )
    asyncio.run(twin.connect())
    return twin, holder["rdk"]


def test_arm_ik_and_waffle_route_geometry() -> None:
    # Dobot / Follower 홈 좌표 및 가동 범위 초과 좌표도 domain error 없이 계산
    for idx in (0, 1):
        theta, shoulder, elbow = compute_arm_ik_angles(idx, HOME_POSES[idx])
        assert all(math.isfinite(v) for v in (theta, shoulder, elbow))
    theta_far, shoulder_far, elbow_far = compute_arm_ik_angles(0, (500.0, 500.0, 500.0))
    assert all(math.isfinite(v) for v in (theta_far, shoulder_far, elbow_far))
    assert 0.0 <= elbow_far <= math.pi

    out = waffle_outbound_poses()
    assert len(out) == 112  # 10 + 20 + 10 + 36 + 10 + 26 (ㄷ자 경로)
    # 1. 제자리 좌회전 -> 좌측 이동 -> OUTER_BOTTOM
    assert out[9][0] == START_POS and abs(out[9][1] - LEFT_YAW_RAD) < 1e-6
    assert out[29][0] == OUTER_BOTTOM_POS and abs(out[29][1] - LEFT_YAW_RAD) < 1e-6
    # 2. 제자리 우회전 -> 전진 이동 -> OUTER_TOP (TURN_POS)
    assert out[39][0] == OUTER_BOTTOM_POS and abs(out[39][1]) < 1e-6
    assert out[75][0] == OUTER_TOP_POS == TURN_POS and abs(out[75][1]) < 1e-6
    # 3. 제자리 우회전 -> 우측 도킹 -> DOCK_POS
    assert out[-1][0] == DOCK_POS and abs(out[-1][1] - DOCK_YAW_RAD) < 1e-6

    # 좌측 블랙 케이스 장애물 영역(X in [-710, -260], Y in [-200, +160]) 미침범 확인
    for (px, py, _pz), _yaw in out:
        inside_case = (-710.0 < px < -260.0) and (-200.0 < py < 160.0)
        assert not inside_case, f"Waffle 경로가 좌측 케이스 장애물과 충돌: ({px}, {py})"

    ret = waffle_return_poses()
    assert len(ret) == 112
    assert ret[-1][0] == START_POS and abs(ret[-1][1]) < 1e-6

    # 실제 로봇 -> RoboDK Workcell 좌표 변환 검증
    wx, wy, wz = dobot_base_mm_to_workcell_mm(275.47, -23.6, 21.34)
    assert abs(wx - (-96.4)) < 0.1
    assert abs(wy - (-129.53)) < 0.1
    assert abs(wz - 84.04) < 0.1
    # 실제 컨베이어 정중앙(281, 0, 21.3) -> Workcell(-120, -124, 84.0)
    cx, cy, cz = dobot_base_mm_to_workcell_mm(281.0, 0.0, 21.3)
    assert abs(cx - (-120.0)) < 0.5
    assert abs(cy - (-124.0)) < 0.5
    assert abs(cz - 84.0) < 0.5

    # Waffle /odom 상대 변위 변환 검증 (전진 +0.5m, 좌측 +0.3m)
    wp, wyaw = waffle_odom_to_workcell_pose(0.5, 0.3, math.pi / 2.0, (0.0, 0.0, 0.0))
    assert abs(wp[0] - (START_POS[0] - 300.0)) < 1e-4
    assert abs(wp[1] - (START_POS[1] + 500.0)) < 1e-4
    assert abs(wyaw - math.pi / 2.0) < 1e-6


def test_robodk_twin_full_demo_and_estop_and_disconnected_failsafe() -> None:
    twin, rdk = _make_fake_twin(tick_sec=0.0)
    assert twin.connected is True
    assert twin.station_name == "BlockFactory"
    assert ("API_NODELAY", "1") in rdk.commands

    res = asyncio.run(twin.run_full_demo("BLUE"))
    assert res["ok"] is True
    assert res["color"] == "BLUE"
    assert twin.waffle_location == "START"
    assert rdk.set_poses_calls > 100
    assert rdk.objects["BLUE 01"].Parent().Name() == CART_FRAME_NAME
    assert rdk.objects["RED 01"].Parent().Name() == CART_FRAME_NAME

    # 비상 정지 후 애니메이션은 즉시 False로 중단되어야 함
    twin.emergency_stop()
    assert twin._stop_event.is_set() is True

    # RoboDK 미연결 시에도 예외 없이 False 반환 (fail-safe)
    disconnected_twin = RoboDKDigitalTwin(
        ServerConfig(default_adapter_mode="mock", robodk_enabled="true", robodk_port=59999),
    )
    assert asyncio.run(disconnected_twin.prepare_cycle("RED")) is False
    assert asyncio.run(disconnected_twin.run_dobot_pick_place("RED")) is False
    st = asyncio.run(disconnected_twin.get_status())
    assert st["connected"] is False
    assert st["phase"] == "DISCONNECTED"


def test_twin_endpoints_and_coordinator_integration() -> None:
    twin, rdk = _make_fake_twin(tick_sec=0.0)
    app = create_app(
        ServerConfig(
            default_adapter_mode="mock",
            enable_turtlebot_step=True,
            robodk_enabled="false",  # lifespan 기본 생성 후 아래에서 fake twin 주입
        )
    )
    with TestClient(app) as client:
        app.state.robodk_twin = twin
        app.state.coordinator.robodk_twin = twin

        # 1. REST status / config / reset / demo
        st = client.get("/api/v1/twin/status")
        assert st.status_code == 200
        assert st.json()["connected"] is True
        assert st.json()["station_name"] == "BlockFactory"

        rst = client.post("/api/v1/twin/reset")
        assert rst.status_code == 200
        assert rst.json()["waffle_location"] == "START"

        demo_res = client.post("/api/v1/twin/demo", json={"target_color": "RED"})
        assert demo_res.status_code == 200
        assert demo_res.json()["ok"] is True

        # 2. 전체 워크플로우 실행 시 트윈도 병렬 구동 완료
        client.patch(
            "/api/v1/mock/config",
            json={
                "step_delay_sec": 0.05,
                "fail_stage": None,
                "override_camera_x": 0.05,
                "override_camera_y": -0.03,
                "override_camera_z": 0.45,
            },
        )
        calls_before = rdk.set_poses_calls
        trig = client.post("/api/v1/workflow/manual-trigger", json={"target_color": "BLUE", "quantity": 1})
        assert trig.status_code == 200
        deadline = time.monotonic() + 5.0
        final = {}
        while time.monotonic() < deadline:
            final = client.get("/api/v1/status").json()
            if final["state"] in {"COMPLETED", "ERROR", "ABORTED"}:
                break
            time.sleep(0.05)
        assert final["state"] == "COMPLETED"
        assert rdk.set_poses_calls > calls_before
        assert twin.waffle_location == "START"

        # 3. 동기화 모드 전환 (ros_mirror) 및 잘못된 모드 차단(422)
        mirror_res = client.patch("/api/v1/twin/config", json={"sync_mode": "ros_mirror"})
        assert mirror_res.status_code == 200
        assert mirror_res.json()["sync_mode"] == "ros_mirror"
        assert mirror_res.json()["route_shape"] == "U_SHAPED"

        bad_mode = client.patch("/api/v1/twin/config", json={"sync_mode": "invalid"})
        assert bad_mode.status_code == 422

        # 4. ros_mirror 실시간 Dobot 포즈 & 흡착 ON/OFF 블록 이동 검증
        twin.on_live_dobot_pose(281.0, 0.0, 21.3)
        twin.on_live_waffle_odom(0.0, 0.0, 0.0)
        twin.on_live_waffle_odom(0.0, 0.468, 0.0)
        twin.set_live_suction(True, target_color="RED")
        with twin._lock:
            applied = twin._apply_live_mirror_step_locked()
        assert applied is True
        assert rdk.objects["RED 01"].Parent().Name() == WORLD_FRAME_NAME
        assert twin._is_live_dobot_active() is True
        assert twin._is_live_waffle_active() is True
        assert twin.waffle_location == "MOVING"
        # 라이브 Dobot 활성 상태에서는 scripted 픽킹 애니메이션이 덮어쓰지 않고 즉시 True 반환
        calls_mirror = rdk.set_poses_calls
        assert asyncio.run(twin.run_dobot_pick_place("RED", include_place=True)) is True
        assert rdk.set_poses_calls == calls_mirror

        # 흡착 OFF 시 컨베이어 벨트 영역 위 블록 높이 스냅(BELT_START_POS[2]=54mm) 확인
        twin.set_live_suction(False, target_color="RED")
        assert abs(rdk.objects["RED 01"].PoseAbs().Pos()[2] - BELT_START_POS[2]) < 1e-4

        # 5. 연동 OFF 토글 확인
        off_res = client.patch("/api/v1/twin/config", json={"enabled": False})
        assert off_res.status_code == 200
        assert off_res.json()["enabled"] is False
        twin.close()


def test_html_and_js_dom_ids_match() -> None:
    static_dir = Path(__file__).resolve().parent.parent / "static"
    html = (static_dir / "index.html").read_text(encoding="utf-8")
    js = (static_dir / "app.js").read_text(encoding="utf-8")
    html_ids = set(re.findall(r'id="([^"]+)"', html))
    js_ids = set(re.findall(r'getElementById\("([^"]+)"\)', js))
    missing = sorted(js_ids - html_ids)
    assert not missing, f"index.html에 없는 DOM ID가 app.js에서 참조됨: {missing}"
