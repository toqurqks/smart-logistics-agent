"""
RoboDK 디지털 트윈(`BlockFactory.rdk`) 실시간 연동 모듈.

특징:
- `BlockFactory/source/cycle.py`의 정확한 씬 이름, IK 기구학, Waffle 경로를 재사용
- TCP 포트 사전 프로브(`probe_robodk_port`)를 통해 RoboDK 미실행 시 새 GUI 프로세스를 띄우지 않고 즉시 건너뜀
- 모든 애니메이션/통신 오류는 non-fatal로 처리해 실제 로봇(Dobot/컨베이어/SO-ARM/TurtleBot) 동작을 절대 방해하지 않음
- `emergency_stop()` 호출 시 `_stop_event`로 진행 중인 트윈 모션을 즉시 중단
"""

from __future__ import annotations

import asyncio
import math
import socket
import sys
import threading
import time
from collections.abc import Callable, Iterator, Sequence
from pathlib import Path
from typing import Any

# =============================================================================
# BlockFactory.rdk 씬 상수 (`BlockFactory/source/cycle.py`와 동일)
# =============================================================================
DEFAULT_CANDIDATE_PORTS: tuple[int, ...] = (20501, 20500, 20576)
DEFAULT_ROBODK_PYTHON_PATH = "/RoboDK/Python"
DEFAULT_STATION_PATH = "/home/ssafy/Downloads/BlockFactory/BlockFactory.rdk"

HOME_POSES: tuple[tuple[float, float, float], tuple[float, float, float]] = (
    (-120.0, -124.0, 109.0),
    (-95.0, 173.0, 85.0),
)
# (base_x, base_y, base_z, shoulder_h, upper_len, forearm_len, tool_len)
ARM_SPECS: tuple[tuple[float, float, float, float, float, float, float], ...] = (
    (-120.0, -405.0, -16.0, 112.0, 157.0, 171.0, 79.0),
    (-213.0, 188.0, 0.0, 80.0, 125.0, 145.0, 71.0),
)

WORLD_FRAME_NAME = "01   |   Workcell"
CART_FRAME_NAME = "04   |   Waffle"
LINK_PREFIXES: tuple[str, str] = ("Dobot", "Follower")
LINK_SUFFIXES: tuple[str, str, str, str] = ("turret", "upper", "forearm", "tool")

START_POS: tuple[float, float, float] = (-452.0, -405.0, -112.0)
OUTER_BOTTOM_POS: tuple[float, float, float] = (-920.0, -405.0, -112.0)
OUTER_TOP_POS: tuple[float, float, float] = (-920.0, 482.0, -112.0)
TURN_POS: tuple[float, float, float] = OUTER_TOP_POS
DOCK_POS: tuple[float, float, float] = (-190.0, 482.0, -112.0)
LEFT_YAW_RAD: float = math.pi / 2.0
DOCK_YAW_RAD: float = -math.pi / 2.0

VALID_SYNC_MODES: tuple[str, str] = ("scripted", "ros_mirror")
ROUTE_SHAPE = "U_SHAPED"
LIVE_POSE_TIMEOUT_SEC = 2.5
MIRROR_LOOP_HZ = 12.0

BLOCK_SLOTS: dict[str, tuple[float, float, float]] = {
    "RED 01": (53.0, -46.0, 107.0),
    "BLUE 01": (53.0, 46.0, 107.0),
}
BELT_START_POS: tuple[float, float, float] = (-120.0, -124.0, 54.0)
BELT_END_POS: tuple[float, float, float] = (-120.0, 56.0, 54.0)


def _normalize_color_key(raw: str | None) -> str:
    val = (raw or "RED").strip().upper()
    if val in {"BLUE", "B", "파랑", "파란", "BLUE 01"}:
        return "BLUE"
    return "RED"


def _block_name_for_color(color: str | None) -> str:
    return "BLUE 01" if _normalize_color_key(color) == "BLUE" else "RED 01"


def ensure_robodk_python_path(python_path: str | None = None) -> bool:
    """`robodk` 모듈이 없으면 `ROBODK_PYTHON_PATH`(기본 `/RoboDK/Python`)를 `sys.path`에 추가합니다."""
    try:
        import robodk.robolink  # noqa: F401
        return True
    except ImportError:
        pass

    candidate = Path(python_path or DEFAULT_ROBODK_PYTHON_PATH)
    if candidate.exists() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))
    try:
        import robodk.robolink  # noqa: F401
        return True
    except ImportError:
        return False


def _import_robodk(python_path: str | None = None) -> dict[str, Any]:
    if not ensure_robodk_python_path(python_path):
        raise RuntimeError(
            "RoboDK Python API(`robodk`)를 찾을 수 없습니다. "
            f"`{python_path or DEFAULT_ROBODK_PYTHON_PATH}` 경로 또는 `pip install robodk`를 확인하세요."
        )
    from robodk.robolink import ITEM_TYPE_FRAME, ITEM_TYPE_OBJECT, Robolink
    from robodk.robomath import roty, rotz, transl

    return {
        "Robolink": Robolink,
        "ITEM_TYPE_FRAME": ITEM_TYPE_FRAME,
        "ITEM_TYPE_OBJECT": ITEM_TYPE_OBJECT,
        "transl": transl,
        "roty": roty,
        "rotz": rotz,
    }


# =============================================================================
# 순수 수학 IK / 궤적 유틸 (RoboDK 미설치 환경에서도 단위 테스트 가능)
# =============================================================================
def compute_arm_ik_angles(
    arm_idx: int,
    target_xyz: tuple[float, float, float],
) -> tuple[float, float, float]:
    """Dobot(0) 또는 SO-ARM Follower(1)의 해석적 IK 각도 `(theta, shoulder, elbow)` (rad) 계산."""
    x, y, z, h, a, b, tool = ARM_SPECS[arm_idx]
    u, v, w = target_xyz
    theta = math.atan2(v - y, u - x)
    radius = math.hypot(v - y, u - x)
    rise = w + tool - z - h
    cos_elbow = (radius * radius + rise * rise - a * a - b * b) / (2.0 * a * b)
    # 가동 범위 끝단 수치 오차/초과 좌표에서 math domain error 방지
    cos_elbow = max(-1.0, min(1.0, cos_elbow))
    elbow = math.acos(cos_elbow)
    shoulder = math.atan2(rise, radius) + math.atan2(b * math.sin(elbow), a + b * math.cos(elbow))
    return theta, shoulder, elbow


def compute_arm_poses(
    arm_idx: int,
    target_xyz: tuple[float, float, float],
    *,
    transl_fn: Callable[..., Any] | None = None,
    roty_fn: Callable[..., Any] | None = None,
    rotz_fn: Callable[..., Any] | None = None,
) -> list[Any]:
    """`BlockFactory/source/cycle.py` `pose()`와 동일한 `[az, upper, fore, tip]` 변환 행렬 리스트."""
    if transl_fn is None or roty_fn is None or rotz_fn is None:
        rdk = _import_robodk()
        transl_fn = rdk["transl"]
        roty_fn = rdk["roty"]
        rotz_fn = rdk["rotz"]

    x, y, z, h, a, _b, _tool = ARM_SPECS[arm_idx]
    u, v, w = target_xyz
    theta, shoulder, elbow = compute_arm_ik_angles(arm_idx, target_xyz)
    az = rotz_fn(theta)
    upper = transl_fn(0, 0, h) * az * roty_fn(-shoulder)
    fore = upper * transl_fn(a, 0, 0) * roty_fn(elbow)
    tip = transl_fn(u - x, v - y, w - z) * az
    return [az, upper, fore, tip]


def cosine_steps(
    start: Sequence[float],
    end: Sequence[float],
    count: int,
) -> Iterator[tuple[float, ...]]:
    """코사인 이징(부드러운 가감속) 보간 스텝 생성기 (`cycle.py` `steps()`)."""
    n = max(1, int(count))
    for j in range(1, n + 1):
        f = 0.5 - 0.5 * math.cos(math.pi * j / n)
        yield tuple(float(a) + (float(b) - float(a)) * f for a, b in zip(start, end))


def waffle_outbound_poses() -> list[tuple[tuple[float, float, float], float]]:
    """Waffle 출발 -> 좌측 블랙 케이스 우회 `ㄷ`자 경로 -> SO-ARM 도킹 전체 `(pos_xyz_mm, yaw_rad)` 웨이포인트."""
    path: list[tuple[tuple[float, float, float], float]] = []
    # 1. 제자리 좌회전 (0 -> +90 deg)
    for (angle,) in cosine_steps((0.0,), (LEFT_YAW_RAD,), 10):
        path.append((START_POS, angle))
    # 2. 좌측 이동 (START -> OUTER_BOTTOM, yaw=+90 deg)
    for pos in cosine_steps(START_POS, OUTER_BOTTOM_POS, 20):
        path.append(((pos[0], pos[1], pos[2]), LEFT_YAW_RAD))
    # 3. 제자리 우회전 (+90 -> 0 deg)
    for (angle,) in cosine_steps((LEFT_YAW_RAD,), (0.0,), 10):
        path.append((OUTER_BOTTOM_POS, angle))
    # 4. 전진 이동 (OUTER_BOTTOM -> OUTER_TOP, yaw=0)
    for pos in cosine_steps(OUTER_BOTTOM_POS, OUTER_TOP_POS, 36):
        path.append(((pos[0], pos[1], pos[2]), 0.0))
    # 5. 제자리 우회전 (0 -> -90 deg)
    for (angle,) in cosine_steps((0.0,), (DOCK_YAW_RAD,), 10):
        path.append((OUTER_TOP_POS, angle))
    # 6. 우측 도킹 이동 (OUTER_TOP -> DOCK, yaw=-90 deg)
    for pos in cosine_steps(OUTER_TOP_POS, DOCK_POS, 26):
        path.append(((pos[0], pos[1], pos[2]), DOCK_YAW_RAD))
    return path


def waffle_return_poses() -> list[tuple[tuple[float, float, float], float]]:
    """Waffle 도킹 -> `ㄷ`자 경로 정확 역순 -> 출발지(`START_POS`, yaw=0) 복귀."""
    path = [(START_POS, 0.0), *waffle_outbound_poses()]
    return list(reversed(path[:-1]))


def dobot_base_mm_to_workcell_mm(
    x_mm: float,
    y_mm: float,
    z_mm: float,
) -> tuple[float, float, float]:
    """실제 Dobot 베이스 좌표(mm)를 `BlockFactory.rdk` Workcell 좌표(mm)로 변환."""
    bx, by, _bz, _h, _a, _b, _tool = ARM_SPECS[0]
    u = bx - float(y_mm)
    v = by + float(x_mm)
    w = max(25.0, min(215.0, 62.7 + float(z_mm)))
    return (u, v, w)


def waffle_odom_to_workcell_pose(
    x_m: float,
    y_m: float,
    yaw_rad: float,
    origin: tuple[float, float, float],
) -> tuple[tuple[float, float, float], float]:
    """실제 TurtleBot3 `/odom`(m, rad) 상대 변위를 `START_POS` 기준 Workcell 포즈(mm, rad)로 변환."""
    x0, y0, yaw0 = origin
    dx_w = float(x_m) - float(x0)
    dy_w = float(y_m) - float(y0)
    c0, s0 = math.cos(float(yaw0)), math.sin(float(yaw0))
    # 시작 자세 기준 로컬 좌표 (+dx_local: 전진 -> +Y, +dy_local: 좌측 -> -X)
    dx_local = c0 * dx_w + s0 * dy_w
    dy_local = -s0 * dx_w + c0 * dy_w
    dyaw = math.atan2(math.sin(float(yaw_rad) - float(yaw0)), math.cos(float(yaw_rad) - float(yaw0)))
    pos = (
        START_POS[0] - dy_local * 1000.0,
        START_POS[1] + dx_local * 1000.0,
        START_POS[2],
    )
    return (pos, dyaw)


def _quat_to_yaw(q: Any) -> float:
    siny_cosp = 2.0 * (float(q.w) * float(q.z) + float(q.x) * float(q.y))
    cosy_cosp = 1.0 - 2.0 * (float(q.y) * float(q.y) + float(q.z) * float(q.z))
    return math.atan2(siny_cosp, cosy_cosp)


def probe_robodk_port(
    host: str,
    candidate_ports: Sequence[int] = DEFAULT_CANDIDATE_PORTS,
    timeout_sec: float = 0.25,
) -> int | None:
    """새 RoboDK GUI를 띄우지 않고 이미 열려 있는 API TCP 포트를 빠르게 탐색합니다."""
    for port in candidate_ports:
        if port <= 0:
            continue
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(timeout_sec)
        try:
            sock.connect((host, int(port)))
            return int(port)
        except OSError:
            continue
        finally:
            try:
                sock.close()
            except Exception:
                pass
    return None


# =============================================================================
# RoboDKDigitalTwin 제어기
# =============================================================================
class RoboDKDigitalTwin:
    """`BlockFactory.rdk` 스테이션을 실시간 공정/수동 제어와 동기화하는 디지털 트윈 컨트롤러."""

    def __init__(
        self,
        cfg: Any | None = None,
        *,
        robolink_factory: Callable[[str, int], Any] | None = None,
        transform_fns: dict[str, Callable[..., Any]] | None = None,
        item_types: dict[str, int] | None = None,
    ) -> None:
        raw_enabled = str(getattr(cfg, "robodk_enabled", "auto")).strip().lower()
        self.enabled: bool = raw_enabled not in {"0", "false", "no", "off"}
        raw_sync = str(getattr(cfg, "robodk_sync_mode", "scripted")).strip().lower()
        self.sync_mode: str = raw_sync if raw_sync in VALID_SYNC_MODES else "scripted"
        self.host: str = str(getattr(cfg, "robodk_host", "127.0.0.1")).strip() or "127.0.0.1"
        cfg_port = int(getattr(cfg, "robodk_port", 0) or 0)
        self.port: int | None = cfg_port if cfg_port > 0 else None
        self.station_path: str = str(getattr(cfg, "robodk_station_path", DEFAULT_STATION_PATH))
        self.python_path: str = str(getattr(cfg, "robodk_python_path", DEFAULT_ROBODK_PYTHON_PATH))
        self.tick_sec: float = float(getattr(cfg, "robodk_tick_sec", 0.035))

        self._robolink_factory = robolink_factory
        self._transform_fns = transform_fns
        self._item_types = item_types

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._mirror_stop = threading.Event()
        self._mirror_thread: threading.Thread | None = None
        self._ros_subs: list[Any] = []
        self._rdk: Any = None
        self._transl: Callable[..., Any] | None = None
        self._roty: Callable[..., Any] | None = None
        self._rotz: Callable[..., Any] | None = None
        self._item_type_obj: int = 5
        self._item_type_frame: int = 3

        self._frames: dict[str, Any] = {}
        self._objects: dict[str, Any] = {}
        self._links: list[list[Any]] = []
        self._arm_pos: list[tuple[float, float, float]] = [HOME_POSES[0], HOME_POSES[1]]

        # 라이브 ROS 2 미러링 상태
        self._live_dobot_xyz: tuple[float, float, float] | None = None
        self._live_dobot_ts: float = 0.0
        self._live_dobot_dirty: bool = False
        self._live_waffle_origin: tuple[float, float, float] | None = None
        self._live_waffle_pose: tuple[tuple[float, float, float], float] | None = None
        self._live_waffle_ts: float = 0.0
        self._live_waffle_dirty: bool = False
        self._live_suction_active: bool = False
        self._carried_block_name: str | None = None

        self.connected: bool = False
        self.active_port: int | None = None
        self.station_name: str = ""
        self.phase: str = "IDLE"
        self.busy: bool = False
        self.active_color: str = "RED"
        self.waffle_location: str = "START"
        self.last_error: str | None = None

    def _candidate_ports(self) -> tuple[int, ...]:
        if self.port is not None and self.port > 0:
            return (self.port,)
        return DEFAULT_CANDIDATE_PORTS

    def _is_live_dobot_active(self) -> bool:
        return self._live_dobot_ts > 0.0 and (time.monotonic() - self._live_dobot_ts) <= LIVE_POSE_TIMEOUT_SEC

    def _is_live_waffle_active(self) -> bool:
        return self._live_waffle_ts > 0.0 and (time.monotonic() - self._live_waffle_ts) <= LIVE_POSE_TIMEOUT_SEC

    def _status_snapshot(self) -> dict[str, Any]:
        return {
            "enabled": self.enabled,
            "connected": self.connected,
            "sync_mode": self.sync_mode,
            "route_shape": ROUTE_SHAPE,
            "live_dobot_active": self._is_live_dobot_active(),
            "live_waffle_active": self._is_live_waffle_active(),
            "suction_active": self._live_suction_active,
            "host": self.host,
            "port": self.active_port if self.active_port is not None else (self.port or 0),
            "station_name": self.station_name,
            "station_path": self.station_path,
            "phase": self.phase if (self.connected or not self.enabled) else "DISCONNECTED",
            "busy": self.busy,
            "active_color": self.active_color,
            "waffle_location": self.waffle_location,
            "tick_sec": self.tick_sec,
            "last_error": self.last_error,
        }

    def _reset_connection_state_locked(self, err: str | None = None) -> None:
        self._rdk = None
        self._frames = {}
        self._objects = {}
        self._links = []
        self.connected = False
        self.active_port = None
        self.station_name = ""
        if err is not None:
            self.last_error = err

    def _load_scene_items_locked(self) -> bool:
        r = self._rdk
        if r is None:
            return False
        self._frames = {o.Name(): o for o in r.ItemList(self._item_type_frame)}
        self._objects = {o.Name(): o for o in r.ItemList(self._item_type_obj)}
        if WORLD_FRAME_NAME in self._frames and CART_FRAME_NAME in self._frames:
            try:
                self._links = [
                    [self._objects[f"{prefix} {suffix}"] for suffix in LINK_SUFFIXES]
                    for prefix in LINK_PREFIXES
                ]
                active = r.ActiveStation()
                self.station_name = active.Name() if active is not None else "BlockFactory"
                return True
            except KeyError as exc:
                self.last_error = f"필수 씬 오브젝트 누락: {exc}"
                return False
        return False

    def _ensure_connected_locked(self, *, force_probe: bool = False) -> bool:
        if not self.enabled:
            self._reset_connection_state_locked()
            return False

        if self._rdk is not None and self.connected and not force_probe:
            try:
                _ = self._rdk.ActiveStation()
                return True
            except Exception as exc:
                self._reset_connection_state_locked(f"RoboDK 연결 끊김: {exc}")

        if self._robolink_factory is not None:
            port = self.port or DEFAULT_CANDIDATE_PORTS[0]
            try:
                r = self._robolink_factory(self.host, port)
                if self._transform_fns is None:
                    raise RuntimeError("테스트용 transform_fns가 필요합니다.")
                self._transl = self._transform_fns["transl"]
                self._roty = self._transform_fns["roty"]
                self._rotz = self._transform_fns["rotz"]
                if self._item_types is not None:
                    self._item_type_obj = self._item_types["object"]
                    self._item_type_frame = self._item_types["frame"]
            except Exception as exc:
                self._reset_connection_state_locked(str(exc))
                return False
        else:
            port = probe_robodk_port(self.host, self._candidate_ports())
            if port is None:
                self._reset_connection_state_locked(
                    f"RoboDK API 포트({self.host}:{list(self._candidate_ports())}) 미응답"
                )
                return False
            try:
                rdk_mod = _import_robodk(self.python_path)
                self._transl = rdk_mod["transl"]
                self._roty = rdk_mod["roty"]
                self._rotz = rdk_mod["rotz"]
                self._item_type_obj = rdk_mod["ITEM_TYPE_OBJECT"]
                self._item_type_frame = rdk_mod["ITEM_TYPE_FRAME"]
                r = rdk_mod["Robolink"](robodk_ip=self.host, port=port, args="-NOUI")
            except Exception as exc:
                self._reset_connection_state_locked(f"RoboDK 연결 실패: {exc}")
                return False

        self._rdk = r
        self.active_port = port
        try:
            r.Command("API_NODELAY", "1")
        except Exception:
            pass

        try:
            if not self._load_scene_items_locked():
                st_path = Path(self.station_path)
                if st_path.exists():
                    r.AddFile(str(st_path))
                    if not self._load_scene_items_locked():
                        self._reset_connection_state_locked(
                            f"BlockFactory 스테이션 구조를 찾을 수 없습니다: {st_path}"
                        )
                        return False
                else:
                    self._reset_connection_state_locked(
                        f"활성 스테이션이 BlockFactory가 아니며 파일도 없습니다: {st_path}"
                    )
                    return False
        except Exception as exc:
            self._reset_connection_state_locked(f"RoboDK 씬 로드 실패: {exc}")
            return False

        self.connected = True
        self.last_error = None
        if self.phase == "DISCONNECTED":
            self.phase = "IDLE"
        return True

    def _tick_locked(self) -> bool:
        """화면 갱신 후 `tick_sec` 대기. 중단 요청 시 False 반환."""
        if self._rdk is not None:
            self._rdk.Render()
        if self.tick_sec > 0.0:
            if self._stop_event.wait(self.tick_sec):
                return False
        elif self._stop_event.is_set():
            return False
        return True

    def _move_arm_locked(
        self,
        arm_idx: int,
        target_xyz: tuple[float, float, float],
        *,
        carry_obj: Any | None = None,
        count: int = 9,
    ) -> bool:
        assert self._transl is not None and self._roty is not None and self._rotz is not None
        start = self._arm_pos[arm_idx]
        for pt in cosine_steps(start, target_xyz, count):
            if self._stop_event.is_set():
                return False
            cur_xyz = (pt[0], pt[1], pt[2])
            self._arm_pos[arm_idx] = cur_xyz
            parts = list(self._links[arm_idx])
            poses = compute_arm_poses(
                arm_idx,
                cur_xyz,
                transl_fn=self._transl,
                roty_fn=self._roty,
                rotz_fn=self._rotz,
            )
            if carry_obj is not None:
                parts.append(carry_obj)
                poses.append(self._transl(*cur_xyz) * self._transl(0, 0, -30))
            self._rdk.setPoses(parts, poses)
            if not self._tick_locked():
                return False
        return True

    def _basket_world_pos_locked(self, block_name: str) -> tuple[float, float, float]:
        assert self._transl is not None
        cart = self._frames[CART_FRAME_NAME]
        slot = BLOCK_SLOTS[block_name]
        p = (cart.PoseAbs() * self._transl(*slot) * self._transl(0, 0, 30)).Pos()
        return (float(p[0]), float(p[1]), float(p[2]))

    def _drive_waffle_to_dock_locked(self, *, belt_obj: Any | None = None) -> bool:
        assert self._transl is not None and self._rotz is not None
        cart = self._frames[CART_FRAME_NAME]
        belt_iter = (
            iter(cosine_steps(BELT_START_POS, BELT_END_POS, 24))
            if belt_obj is not None
            else None
        )
        for pos, yaw in waffle_outbound_poses():
            if self._stop_event.is_set():
                return False
            cart.setPose(self._transl(*pos) * self._rotz(yaw))
            if belt_iter is not None and belt_obj is not None:
                bpt = next(belt_iter, None)
                if bpt is not None:
                    belt_obj.setPose(self._transl(*bpt))
            if not self._tick_locked():
                return False
        # Waffle 이동(72 step)이 벨트(24 step)보다 먼저 끝날 수는 없지만 안전상 벨트 잔여 스텝도 마무리
        if belt_iter is not None and belt_obj is not None:
            for bpt in belt_iter:
                if self._stop_event.is_set():
                    return False
                belt_obj.setPose(self._transl(*bpt))
                if not self._tick_locked():
                    return False
        self.waffle_location = "DOCK"
        return True

    def _reset_scene_locked(self) -> bool:
        assert self._transl is not None and self._roty is not None and self._rotz is not None
        cart = self._frames[CART_FRAME_NAME]
        self._rdk.Render(False)
        try:
            cart.setPose(self._transl(*START_POS))
            for block_name, slot in BLOCK_SLOTS.items():
                obj = self._objects[block_name]
                obj.setParent(cart)
                obj.setPose(self._transl(*slot))
            for arm_idx in (0, 1):
                self._arm_pos[arm_idx] = HOME_POSES[arm_idx]
                self._rdk.setPoses(
                    self._links[arm_idx],
                    compute_arm_poses(
                        arm_idx,
                        HOME_POSES[arm_idx],
                        transl_fn=self._transl,
                        roty_fn=self._roty,
                        rotz_fn=self._rotz,
                    ),
                )
            self.waffle_location = "START"
            self._live_suction_active = False
            self._carried_block_name = None
            self._live_waffle_origin = None
            self._rdk.Render()
            return True
        finally:
            self._rdk.Render(True)

    # -------------------------------------------------------------------------
    # 동기 실행 메서드 (스레드 풀에서 호출)
    # -------------------------------------------------------------------------
    def _connect_sync(self) -> dict[str, Any]:
        with self._lock:
            self._ensure_connected_locked(force_probe=True)
            return self._status_snapshot()

    def _status_sync(self) -> dict[str, Any]:
        with self._lock:
            if not self.busy and self.enabled and not self.connected:
                self._ensure_connected_locked(force_probe=False)
            return self._status_snapshot()

    def _reset_scene_sync(self) -> dict[str, Any]:
        with self._lock:
            self._stop_event.clear()
            if not self._ensure_connected_locked():
                return self._status_snapshot()
            self.busy = True
            self.phase = "RESETTING"
            try:
                self._reset_scene_locked()
                self.last_error = None
            except Exception as exc:
                self.last_error = f"씬 초기화 오류: {exc}"
            finally:
                self.busy = False
                self.phase = "IDLE" if self.connected else "DISCONNECTED"
            return self._status_snapshot()

    def _prepare_cycle_sync(self, target_color: str) -> bool:
        with self._lock:
            self._stop_event.clear()
            self.active_color = _normalize_color_key(target_color)
            if not self._ensure_connected_locked():
                return False
            self.busy = True
            self.phase = "RESETTING"
            try:
                return self._reset_scene_locked()
            except Exception as exc:
                self.last_error = f"사이클 초기화 오류: {exc}"
                return False
            finally:
                self.busy = False
                self.phase = "IDLE" if self.connected else "DISCONNECTED"

    def _run_dobot_pick_place_sync(self, target_color: str, include_place: bool = True) -> bool:
        with self._lock:
            self._stop_event.clear()
            self.active_color = _normalize_color_key(target_color)
            if not self._ensure_connected_locked():
                return False
            if self.sync_mode == "ros_mirror" and self._is_live_dobot_active():
                # 실제 /dobot/pose + 흡착 이벤트가 실시간으로 팔/블록을 미러링하므로 덮어쓰지 않음
                return True
            block_name = _block_name_for_color(self.active_color)
            obj = self._objects[block_name]
            world = self._frames[WORLD_FRAME_NAME]
            self.busy = True
            self.phase = "DOBOT_PICK_PLACE"
            self._rdk.Render(False)
            try:
                bx, by, bz = self._basket_world_pos_locked(block_name)
                if not self._move_arm_locked(0, (-315.0, -245.0, 125.0)):
                    return False
                if not self._move_arm_locked(0, (bx, by, 125.0)):
                    return False
                if not self._move_arm_locked(0, (bx, by, bz)):
                    return False
                if include_place:
                    obj.setParentStatic(world)
                    if not self._move_arm_locked(0, (bx, by, 125.0), carry_obj=obj):
                        return False
                    if not self._move_arm_locked(0, (-315.0, -245.0, 125.0), carry_obj=obj):
                        return False
                    if not self._move_arm_locked(0, HOME_POSES[0], carry_obj=obj):
                        return False
                    if not self._move_arm_locked(0, (-120.0, -124.0, 84.0), carry_obj=obj, count=5):
                        return False
                    if not self._move_arm_locked(0, HOME_POSES[0], count=5):
                        return False
                return True
            except Exception as exc:
                self.last_error = f"Dobot 트윈 오류: {exc}"
                return False
            finally:
                try:
                    self._rdk.Render(True)
                except Exception:
                    pass
                self.busy = False
                self.phase = "IDLE" if self.connected else "DISCONNECTED"

    def _run_dobot_home_sync(self) -> bool:
        with self._lock:
            self._stop_event.clear()
            if not self._ensure_connected_locked():
                return False
            if self.sync_mode == "ros_mirror" and self._is_live_dobot_active():
                return True
            self.busy = True
            self.phase = "DOBOT_HOME"
            self._rdk.Render(False)
            try:
                return self._move_arm_locked(0, HOME_POSES[0], count=7)
            except Exception as exc:
                self.last_error = f"Dobot HOME 트윈 오류: {exc}"
                return False
            finally:
                try:
                    self._rdk.Render(True)
                except Exception:
                    pass
                self.busy = False
                self.phase = "IDLE" if self.connected else "DISCONNECTED"

    def _run_rail_transfer_sync(
        self,
        target_color: str | None = None,
        move_waffle_to_dock: bool = True,
    ) -> bool:
        with self._lock:
            self._stop_event.clear()
            if target_color is not None:
                self.active_color = _normalize_color_key(target_color)
            if not self._ensure_connected_locked():
                return False
            block_name = _block_name_for_color(self.active_color)
            obj = self._objects[block_name]
            world = self._frames[WORLD_FRAME_NAME]
            self.busy = True
            self.phase = "RAIL_TRANSFER"
            self._rdk.Render(False)
            try:
                if obj.Parent().item != world.item:
                    obj.setParentStatic(world)
                if move_waffle_to_dock:
                    return self._drive_waffle_to_dock_locked(belt_obj=obj)
                assert self._transl is not None
                for bpt in cosine_steps(BELT_START_POS, BELT_END_POS, 24):
                    if self._stop_event.is_set():
                        return False
                    obj.setPose(self._transl(*bpt))
                    if not self._tick_locked():
                        return False
                return True
            except Exception as exc:
                self.last_error = f"컨베이어 트윈 오류: {exc}"
                return False
            finally:
                try:
                    self._rdk.Render(True)
                except Exception:
                    pass
                self.busy = False
                self.phase = "IDLE" if self.connected else "DISCONNECTED"

    def _run_soarm_sort_sync(self, target_color: str | None = None) -> bool:
        with self._lock:
            self._stop_event.clear()
            if target_color is not None:
                self.active_color = _normalize_color_key(target_color)
            if not self._ensure_connected_locked():
                return False
            block_name = _block_name_for_color(self.active_color)
            obj = self._objects[block_name]
            cart = self._frames[CART_FRAME_NAME]
            slot = BLOCK_SLOTS[block_name]
            self.busy = True
            self.phase = "SOARM_SORT"
            self._rdk.Render(False)
            try:
                if self.waffle_location != "DOCK":
                    if not self._drive_waffle_to_dock_locked(belt_obj=None):
                        return False
                bx, by, bz = self._basket_world_pos_locked(block_name)
                if not self._move_arm_locked(1, (-120.0, 56.0, 118.0)):
                    return False
                if not self._move_arm_locked(1, (-120.0, 56.0, 84.0), count=5):
                    return False
                if not self._move_arm_locked(1, (-120.0, 56.0, 135.0), carry_obj=obj):
                    return False
                if not self._move_arm_locked(1, (-45.0, 188.0, 125.0), carry_obj=obj):
                    return False
                if not self._move_arm_locked(1, (bx, by, 94.0), carry_obj=obj):
                    return False
                if not self._move_arm_locked(1, (bx, by, bz), carry_obj=obj):
                    return False
                assert self._transl is not None
                obj.setParentStatic(cart)
                obj.setPose(self._transl(*slot))
                if not self._move_arm_locked(1, (bx, by, 94.0)):
                    return False
                if not self._move_arm_locked(1, (-45.0, 188.0, 125.0)):
                    return False
                if not self._move_arm_locked(1, (-120.0, 56.0, 135.0)):
                    return False
                if not self._move_arm_locked(1, HOME_POSES[1]):
                    return False
                return True
            except Exception as exc:
                self.last_error = f"SO-ARM 트윈 오류: {exc}"
                return False
            finally:
                try:
                    self._rdk.Render(True)
                except Exception:
                    pass
                self.busy = False
                self.phase = "IDLE" if self.connected else "DISCONNECTED"

    def _run_turtlebot_return_sync(self) -> bool:
        with self._lock:
            self._stop_event.clear()
            if not self._ensure_connected_locked():
                return False
            cart = self._frames[CART_FRAME_NAME]
            self.busy = True
            self.phase = "TURTLEBOT_DELIVERY"
            self._rdk.Render(False)
            try:
                assert self._transl is not None and self._rotz is not None
                for pos, yaw in waffle_return_poses():
                    if self._stop_event.is_set():
                        return False
                    cart.setPose(self._transl(*pos) * self._rotz(yaw))
                    if not self._tick_locked():
                        return False
                self.waffle_location = "START"
                return True
            except Exception as exc:
                self.last_error = f"TurtleBot 복귀 트윈 오류: {exc}"
                return False
            finally:
                try:
                    self._rdk.Render(True)
                except Exception:
                    pass
                self.busy = False
                self.phase = "IDLE" if self.connected else "DISCONNECTED"

    # -------------------------------------------------------------------------
    # ROS 2 실시간 모방 (`ros_mirror`) 연동 및 미러링 루프
    # -------------------------------------------------------------------------
    def _ensure_mirror_thread_locked(self) -> None:
        if self._mirror_thread is not None and self._mirror_thread.is_alive():
            return
        self._mirror_stop.clear()
        self._mirror_thread = threading.Thread(
            target=self._mirror_loop,
            name="robodk_ros_mirror",
            daemon=True,
        )
        self._mirror_thread.start()

    def _mirror_loop(self) -> None:
        interval = 1.0 / MIRROR_LOOP_HZ
        while not self._mirror_stop.wait(interval):
            with self._lock:
                if not self.enabled or self.sync_mode != "ros_mirror" or self.busy:
                    continue
                if not self._live_dobot_dirty and not self._live_waffle_dirty:
                    continue
                try:
                    self._apply_live_mirror_step_locked()
                except Exception as exc:
                    self.last_error = f"실시간 미러링 오류: {exc}"

    def _apply_live_mirror_step_locked(self) -> bool:
        if not self._ensure_connected_locked():
            return False
        assert self._transl is not None and self._roty is not None and self._rotz is not None
        updated = False

        if self._live_dobot_dirty and self._live_dobot_xyz is not None:
            cur_xyz = self._live_dobot_xyz
            self._live_dobot_dirty = False
            self._arm_pos[0] = cur_xyz
            parts = list(self._links[0])
            poses = compute_arm_poses(
                0,
                cur_xyz,
                transl_fn=self._transl,
                roty_fn=self._roty,
                rotz_fn=self._rotz,
            )
            if self._live_suction_active and self._carried_block_name in self._objects:
                parts.append(self._objects[self._carried_block_name])
                poses.append(self._transl(*cur_xyz) * self._transl(0, 0, -30))
            self._rdk.setPoses(parts, poses)
            updated = True

        if self._live_waffle_dirty and self._live_waffle_pose is not None:
            pos, yaw = self._live_waffle_pose
            self._live_waffle_dirty = False
            cart = self._frames[CART_FRAME_NAME]
            cart.setPose(self._transl(*pos) * self._rotz(yaw))
            # 도킹 영역 근처 도달 여부로 위치 라벨 갱신
            if math.hypot(pos[0] - DOCK_POS[0], pos[1] - DOCK_POS[1]) <= 90.0:
                self.waffle_location = "DOCK"
            elif math.hypot(pos[0] - START_POS[0], pos[1] - START_POS[1]) <= 90.0:
                self.waffle_location = "START"
            else:
                self.waffle_location = "MOVING"
            updated = True

        if updated and self._rdk is not None:
            self._rdk.Render()
        return updated

    def attach_ros2_bridge(
        self,
        bridge: Any,
        *,
        dobot_pose_topic: str = "/dobot/pose",
        waffle_odom_topic: str = "/odom",
    ) -> None:
        """ROS 2 토픽(`/dobot/pose`, `/odom`)을 구독해 `ros_mirror` 모드에서 실시간 모방합니다."""
        try:
            from geometry_msgs.msg import PoseStamped
        except ImportError:
            return

        def _on_dobot_pose(msg: Any) -> None:
            p = msg.pose.position
            self.on_live_dobot_pose(float(p.x) * 1000.0, float(p.y) * 1000.0, float(p.z) * 1000.0)

        sub_dobot = bridge.node.create_subscription(
            PoseStamped,
            dobot_pose_topic,
            _on_dobot_pose,
            5,
            callback_group=bridge.callback_group,
        )
        self._ros_subs.append(sub_dobot)

        try:
            from nav_msgs.msg import Odometry

            def _on_waffle_odom(msg: Any) -> None:
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                self.on_live_waffle_odom(float(p.x), float(p.y), _quat_to_yaw(q))

            sub_odom = bridge.node.create_subscription(
                Odometry,
                waffle_odom_topic,
                _on_waffle_odom,
                5,
                callback_group=bridge.callback_group,
            )
            self._ros_subs.append(sub_odom)
        except Exception:
            pass

        with self._lock:
            if self.sync_mode == "ros_mirror":
                self._ensure_mirror_thread_locked()

    def on_live_dobot_pose(self, x_mm: float, y_mm: float, z_mm: float) -> None:
        target = dobot_base_mm_to_workcell_mm(x_mm, y_mm, z_mm)
        with self._lock:
            self._live_dobot_xyz = target
            self._live_dobot_ts = time.monotonic()
            self._live_dobot_dirty = True

    def on_live_waffle_odom(self, x_m: float, y_m: float, yaw_rad: float) -> None:
        with self._lock:
            if self._live_waffle_origin is None:
                self._live_waffle_origin = (float(x_m), float(y_m), float(yaw_rad))
            pos, yaw = waffle_odom_to_workcell_pose(x_m, y_m, yaw_rad, self._live_waffle_origin)
            self._live_waffle_pose = (pos, yaw)
            self._live_waffle_ts = time.monotonic()
            self._live_waffle_dirty = True

    def set_live_suction(self, active: bool, *, target_color: str | None = None) -> None:
        with self._lock:
            self._live_suction_active = bool(active)
            if not self.enabled or self.sync_mode != "ros_mirror" or not self.connected:
                if not active:
                    self._carried_block_name = None
                return
            world = self._frames.get(WORLD_FRAME_NAME)
            if world is None or self._transl is None:
                return

            if active:
                if target_color is not None:
                    self.active_color = _normalize_color_key(target_color)
                    chosen = _block_name_for_color(self.active_color)
                else:
                    # 현재 Dobot 툴 위치와 가장 가까운 블록 자동 선택
                    arm_xyz = self._arm_pos[0]
                    best_name = _block_name_for_color(self.active_color)
                    best_dist = float("inf")
                    for bname in BLOCK_SLOTS:
                        obj = self._objects.get(bname)
                        if obj is None:
                            continue
                        bp = obj.PoseAbs().Pos()
                        dist = math.sqrt(
                            (bp[0] - arm_xyz[0]) ** 2 + (bp[1] - arm_xyz[1]) ** 2 + (bp[2] - arm_xyz[2]) ** 2
                        )
                        if dist < best_dist:
                            best_dist = dist
                            best_name = bname
                    chosen = best_name
                obj = self._objects.get(chosen)
                if obj is not None:
                    obj.setParentStatic(world)
                    self._carried_block_name = chosen
                    self._live_dobot_dirty = True
            else:
                if self._carried_block_name and self._carried_block_name in self._objects:
                    obj = self._objects[self._carried_block_name]
                    cur_xyz = self._arm_pos[0]
                    drop_x, drop_y, drop_z = cur_xyz[0], cur_xyz[1], cur_xyz[2] - 30.0
                    # 컨베이어 벨트 영역 위면 벨트 표면 높이(Z=54mm)에 스냅
                    if -180.0 <= drop_x <= -60.0 and -170.0 <= drop_y <= 90.0:
                        drop_z = BELT_START_POS[2]
                    obj.setParentStatic(world)
                    obj.setPose(self._transl(drop_x, drop_y, drop_z))
                    if self._rdk is not None:
                        self._rdk.Render()
                self._carried_block_name = None

    def update_live_block_pose(
        self,
        color: str,
        dobot_x_mm: float,
        dobot_y_mm: float,
        dobot_z_mm: float,
    ) -> None:
        with self._lock:
            if not self.enabled or self.sync_mode != "ros_mirror" or not self.connected or self.busy:
                return
            block_name = _block_name_for_color(color)
            if self._live_suction_active and self._carried_block_name == block_name:
                return
            obj = self._objects.get(block_name)
            world = self._frames.get(WORLD_FRAME_NAME)
            if obj is None or world is None or self._transl is None:
                return
            wx, wy, wz = dobot_base_mm_to_workcell_mm(dobot_x_mm, dobot_y_mm, dobot_z_mm)
            # 작업 영역 내 유효한 좌표만 반영
            if -1000.0 <= wx <= 400.0 and -700.0 <= wy <= 700.0:
                obj.setParentStatic(world)
                obj.setPose(self._transl(wx, wy, max(0.0, wz - 30.0)))
                if self._rdk is not None:
                    self._rdk.Render()

    # -------------------------------------------------------------------------
    # 공개 비동기 API
    # -------------------------------------------------------------------------
    async def get_status(self) -> dict[str, Any]:
        return await asyncio.to_thread(self._status_sync)

    async def connect(self) -> dict[str, Any]:
        return await asyncio.to_thread(self._connect_sync)

    def update_config(
        self,
        *,
        enabled: bool | None = None,
        sync_mode: str | None = None,
        host: str | None = None,
        port: int | None = None,
        tick_sec: float | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            if sync_mode is not None:
                mode_val = sync_mode.strip().lower()
                if mode_val not in VALID_SYNC_MODES:
                    raise ValueError(
                        f"지원하지 않는 sync_mode입니다: {sync_mode} (허용값: {VALID_SYNC_MODES})"
                    )
                self.sync_mode = mode_val
                if mode_val == "ros_mirror" and self.enabled:
                    self._ensure_mirror_thread_locked()
            if enabled is not None:
                self.enabled = bool(enabled)
                if not self.enabled:
                    self._stop_event.set()
                    self._reset_connection_state_locked()
                    self.phase = "IDLE"
                elif self.sync_mode == "ros_mirror":
                    self._ensure_mirror_thread_locked()
            if host is not None and host.strip():
                self.host = host.strip()
                self._reset_connection_state_locked()
            if port is not None:
                self.port = int(port) if int(port) > 0 else None
                self._reset_connection_state_locked()
            if tick_sec is not None:
                self.tick_sec = max(0.0, min(0.2, float(tick_sec)))
            return self._status_snapshot()

    async def reset_scene(self) -> dict[str, Any]:
        return await asyncio.to_thread(self._reset_scene_sync)

    async def prepare_cycle(self, target_color: str) -> bool:
        if not self.enabled:
            return False
        return await asyncio.to_thread(self._prepare_cycle_sync, target_color)

    async def run_dobot_pick_place(self, target_color: str, *, include_place: bool = True) -> bool:
        if not self.enabled:
            return False
        return await asyncio.to_thread(self._run_dobot_pick_place_sync, target_color, include_place)

    async def run_dobot_home(self) -> bool:
        if not self.enabled:
            return False
        return await asyncio.to_thread(self._run_dobot_home_sync)

    async def run_rail_transfer(
        self,
        target_color: str | None = None,
        *,
        move_waffle_to_dock: bool = True,
    ) -> bool:
        if not self.enabled:
            return False
        return await asyncio.to_thread(self._run_rail_transfer_sync, target_color, move_waffle_to_dock)

    async def run_soarm_sort(self, target_color: str | None = None) -> bool:
        if not self.enabled:
            return False
        return await asyncio.to_thread(self._run_soarm_sort_sync, target_color)

    async def run_turtlebot_return(self) -> bool:
        if not self.enabled:
            return False
        return await asyncio.to_thread(self._run_turtlebot_return_sync)

    async def run_full_demo(self, target_color: str = "RED") -> dict[str, Any]:
        color = _normalize_color_key(target_color)
        if not self.enabled:
            return {
                "ok": False,
                "color": color,
                "message": "RoboDK 디지털 트윈 연동이 비활성화되어 있습니다.",
                "status": self._status_snapshot(),
            }
        self._stop_event.clear()
        if not await self.prepare_cycle(color):
            return {
                "ok": False,
                "color": color,
                "message": self.last_error or "RoboDK 스테이션에 연결할 수 없습니다.",
                "status": self._status_snapshot(),
            }
        for step_name, coro in (
            ("DOBOT_PICK_PLACE", self.run_dobot_pick_place(color, include_place=True)),
            ("RAIL_TRANSFER", self.run_rail_transfer(color, move_waffle_to_dock=True)),
            ("SOARM_SORT", self.run_soarm_sort(color)),
            ("TURTLEBOT_DELIVERY", self.run_turtlebot_return()),
        ):
            ok = await coro
            if not ok:
                return {
                    "ok": False,
                    "color": color,
                    "failed_step": step_name,
                    "message": self.last_error or f"트윈 시연 중단됨 ({step_name})",
                    "status": self._status_snapshot(),
                }
        return {
            "ok": True,
            "color": color,
            "message": f"RoboDK BlockFactory {color} 전체 시연 완료",
            "status": self._status_snapshot(),
        }

    def emergency_stop(self) -> None:
        self._stop_event.set()

    def close(self) -> None:
        self._stop_event.set()
        self._mirror_stop.set()
        with self._lock:
            self._reset_connection_state_locked()
