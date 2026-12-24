"""Offline simulation tests for AMCL drift recovery and goal replanning."""

from __future__ import annotations

import math
from types import SimpleNamespace

import mission


class _FakeRuntime:
    """Simulates a differential-drive robot with AMCL pose tracking and injected drift."""

    def __init__(self, start_pose: list[float], drift_events: dict[int, tuple[str, list[float]]] | None = None):
        self.pose = [float(start_pose[0]), float(start_pose[1]), float(start_pose[2])]
        self.drift_events = dict(drift_events or {})
        self.call_count = 0
        self.history: list[tuple[float, float, list[float]]] = []

    def check(self) -> dict:
        return {"pose": list(self.pose)}

    def execute_with_driver(self, label, length, delta, p0, *, recoverable_drift=True, **_kw):
        self.call_count += 1
        assert math.dist(self.pose[:2], p0[:2]) < 1e-6
        self.history.append((length, delta, list(self.pose)))

        # Injected mid-motion drift / AMCL jump
        if self.call_count in self.drift_events:
            reason, new_pose = self.drift_events.pop(self.call_count)
            assert recoverable_drift is True
            self.pose = [float(new_pose[0]), float(new_pose[1]), float(new_pose[2])]
            return {"status": "replan_needed", "reason": reason, "pose": list(self.pose), "log": f"fake_{self.call_count}.csv"}

        if length:
            self.pose[0] += length * math.cos(self.pose[2])
            self.pose[1] += length * math.sin(self.pose[2])
        else:
            self.pose[2] = math.remainder(self.pose[2] + delta, math.tau)
        return {"status": "moved", "pose": list(self.pose), "log": f"fake_{self.call_count}.csv"}


def test_initial_offset_replans_to_goal_with_final_yaw() -> None:
    prev = {"name": "A", "pose": [0.0, 0.0, 0.0]}
    target = {"name": "P1", "pose": [0.80, 0.0, 0.0], "reverse": False}
    # 22cm lateral offset + 40 deg yaw error (legacy step() would raise 'outside segment')
    start = [0.10, 0.22, math.radians(40.0)]

    try:
        mission.step(start, prev, target)
    except ValueError as exc:
        assert "outside segment" in str(exc)
    else:
        raise AssertionError("legacy step() should still reject >10cm offset")

    plan0 = mission.plan_from_current(start, prev, target, align_final_yaw=True)
    assert plan0["replanned"] is True
    assert plan0["action"] == "turn"

    rt = _FakeRuntime(start)
    out = mission.navigate_to_waypoint(
        rt, "outbound", 1, prev, target, execute=True, align_final_yaw=True, max_steps=40, max_replans=6
    )
    assert out["status"] == "arrived", out
    fx, fy, fyaw = out["final_pose"]
    assert math.dist((fx, fy), target["pose"][:2]) <= 0.035
    assert abs(math.remainder(fyaw - target["pose"][2], math.tau)) <= 0.06


def test_mid_motion_amcl_jump_and_heading_drift_recover_and_arrive() -> None:
    prev = {"name": "wp_1", "pose": [0.0, 0.0, 0.0]}
    target = {"name": "wp_2", "pose": [0.90, 0.0, 0.0], "reverse": False}
    rt = _FakeRuntime(
        [0.0, 0.0, 0.0],
        drift_events={
            2: ("localization disagreement", [0.18, 0.14, math.radians(22.0)]),
            5: ("heading", [0.35, -0.11, math.radians(-18.0)]),
        },
    )
    out = mission.navigate_to_waypoint(
        rt, "outbound", 2, prev, target, execute=True, align_final_yaw=True, max_steps=40, max_replans=6
    )
    assert out["status"] == "arrived", out
    assert out["replans"] == 2
    assert math.dist(out["final_pose"][:2], target["pose"][:2]) <= 0.035


def test_reverse_segment_drift_recovery_arrives_at_a() -> None:
    prev = {"name": "wp_1", "pose": [1.0, 0.0, math.pi]}
    target = {"name": "A", "pose": [0.0, 0.0, 0.0], "reverse": True}
    # Robot starts facing +X (reversing toward -X), shifted +0.18m laterally
    rt = _FakeRuntime(
        [0.95, 0.18, math.radians(20.0)],
        drift_events={
            4: ("rotation drift", [0.75, -0.12, math.radians(-12.0)]),
        },
    )
    out = mission.navigate_to_waypoint(
        rt, "return", 4, prev, target, execute=True, align_final_yaw=True, max_steps=40, max_replans=6
    )
    assert out["status"] == "arrived", out
    assert out["replans"] == 1
    assert math.dist(out["final_pose"][:2], target["pose"][:2]) <= 0.035
    assert abs(math.remainder(out["final_pose"][2] - target["pose"][2], math.tau)) <= 0.06


def test_safety_guards_corridor_and_max_replans() -> None:
    prev = {"name": "A", "pose": [0.0, 0.0, 0.0]}
    target = {"name": "B", "pose": [1.0, 0.0, 0.0], "reverse": False}

    # > 0.45m offset must be blocked for safety
    try:
        mission.plan_from_current([0.3, 0.60, 0.0], prev, target, max_corridor_m=0.45)
    except ValueError as exc:
        assert "outside segment" in str(exc)
    else:
        raise AssertionError("offset > max_corridor_m must raise ValueError")

    # Exceeding max_replans must safely stop
    rt = _FakeRuntime(
        [0.0, 0.0, 0.0],
        drift_events={
            1: ("heading", [0.05, 0.06, 0.1]),
            2: ("heading", [0.08, -0.05, -0.1]),
            3: ("localization disagreement", [0.10, 0.12, 0.2]),
        },
    )
    out = mission.navigate_to_waypoint(
        rt, "outbound", 1, prev, target, execute=True, max_steps=20, max_replans=2
    )
    assert out["status"] == "max_replans_exceeded"
    assert out["replans"] == 3


if __name__ == "__main__":
    test_initial_offset_replans_to_goal_with_final_yaw()
    test_mid_motion_amcl_jump_and_heading_drift_recover_and_arrive()
    test_reverse_segment_drift_recovery_arrives_at_a()
    test_safety_guards_corridor_and_max_replans()
    print("replan & recovery tests OK")
