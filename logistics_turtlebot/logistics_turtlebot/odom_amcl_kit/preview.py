"""Zero-motion RViz ghost & corridor preview for Odom_AMCL_Kit.

Simulates `mission.plan_from_current` along a mission and publishes visualization
markers on `/odom_amcl_route` (IDs >= 1000) so the already-open RViz window
shows robot-width corridors, FWD/REV direction arrows, and an animated ghost
Waffle Pi. Never imports `Twist`, never publishes `/cmd_vel`, never acquires
motion locks.
"""
import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

from mission import geometry, plan_from_current, read, validate

ROBOT_LEN_M = 0.283
ROBOT_WID_M = 0.306
ROBOT_BACK_OFFSET_M = 0.0555
BASE_ID = 1000


def quat_z(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def build_frames(
    mission_name: str,
    pts: list[dict],
    start_pose: list[float] | None = None,
    speed: float = 1.0,
    fps: int = 15,
) -> tuple[list[dict], list[dict]]:
    """Simulate all legs and return (frames, leg_summaries)."""
    validate(pts)
    spd = max(0.1, float(speed))
    cur = [float(v) for v in (start_pose if start_pose is not None else pts[0]['pose'])]
    frames: list[dict] = []
    summaries: list[dict] = []
    trail: list[tuple[float, float]] = [(cur[0], cur[1])]

    ang_rate = 1.1 * spd
    lin_rate = 0.22 * spd

    for idx in range(1, len(pts)):
        prev = pts[idx - 1]
        w = pts[idx]
        leg_label = f"{idx}:{prev['name']}->{w['name']}"
        converged = False
        steps = 0

        for _ in range(80):
            op = plan_from_current(cur, prev, w, max_corridor_m=0.45, align_final_yaw=True)
            if op['action'] == 'position_in_tolerance':
                pause_n = max(1, int(0.4 * fps))
                for _ in range(pause_n):
                    frames.append(dict(
                        x=cur[0], y=cur[1], yaw=cur[2],
                        leg_label=leg_label, mode='ARRIVED',
                        trail_len=len(trail),
                    ))
                converged = True
                break

            steps += 1
            if op['action'] == 'turn':
                delta = float(op['radians'])
                n_sub = max(2, int(math.ceil(abs(delta) / ang_rate * fps)))
                yaw0 = cur[2]
                for k in range(1, n_sub + 1):
                    y_k = math.remainder(yaw0 + delta * (k / n_sub), math.tau)
                    frames.append(dict(
                        x=cur[0], y=cur[1], yaw=y_k,
                        leg_label=leg_label, mode='TURN',
                        trail_len=len(trail),
                    ))
                cur[2] = math.remainder(yaw0 + delta, math.tau)
            elif op['action'] == 'translate':
                dist_m = float(op['meters'])
                mode = 'REV' if dist_m < 0 else 'FWD'
                n_sub = max(2, int(math.ceil(abs(dist_m) / lin_rate * fps)))
                x0, y0, yaw0 = cur[0], cur[1], cur[2]
                cx, cy = math.cos(yaw0), math.sin(yaw0)
                for k in range(1, n_sub + 1):
                    frac = k / n_sub
                    xk = x0 + dist_m * frac * cx
                    yk = y0 + dist_m * frac * cy
                    trail.append((xk, yk))
                    frames.append(dict(
                        x=xk, y=yk, yaw=yaw0,
                        leg_label=leg_label, mode=mode,
                        trail_len=len(trail),
                    ))
                cur[0] = x0 + dist_m * cx
                cur[1] = y0 + dist_m * cy
            else:
                raise RuntimeError(f'Unexpected action {op["action"]} on leg {leg_label}')

        if not converged:
            raise RuntimeError(f'Preview simulation did not converge on leg {leg_label}')

        leg_d, _ = geometry(prev['pose'], w)
        summaries.append(dict(
            index=idx,
            start=prev['name'],
            target=w['name'],
            reverse=bool(w['reverse']),
            meters=round(leg_d, 4),
            steps=steps,
            final_pose=[round(v, 6) for v in cur],
        ))

    hold_n = max(1, int(1.0 * fps))
    final_label = f"done:{pts[-1]['name']}"
    for _ in range(hold_n):
        frames.append(dict(
            x=cur[0], y=cur[1], yaw=cur[2],
            leg_label=final_label, mode='DONE',
            trail_len=len(trail),
        ))

    # Attach shared full trail so renderer can slice up to frame['trail_len']
    for fr in frames:
        fr['trail'] = trail

    return frames, summaries


def run_ros_preview(mission_name: str, pts: list[dict], *, from_current: bool, loops: int, speed: float) -> None:
    import rclpy
    from builtin_interfaces.msg import Duration
    from geometry_msgs.msg import Point
    from tf2_ros import Buffer, TransformException, TransformListener
    from visualization_msgs.msg import Marker, MarkerArray

    stop_flag = {'stop': False}

    def _on_signal(_signum, _frame):
        stop_flag['stop'] = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    rclpy.init()
    node = rclpy.create_node('odom_amcl_preview')
    pub = node.create_publisher(MarkerArray, '/odom_amcl_route', 4)

    start_pose = None
    if from_current:
        buf = Buffer()
        TransformListener(buf, node)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and not stop_flag['stop']:
            rclpy.spin_once(node, timeout_sec=0.05)
            try:
                tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
                t = tf.transform.translation
                q = tf.transform.rotation
                yaw = 2.0 * math.atan2(q.z, q.w)
                if all(math.isfinite(v) for v in (t.x, t.y, yaw)):
                    start_pose = [t.x, t.y, yaw]
                    break
            except TransformException:
                pass
        if start_pose is None:
            print('[preview] TF map->base_footprint unavailable; falling back to route start.', file=sys.stderr, flush=True)

    fps = 15
    frames, summaries = build_frames(mission_name, pts, start_pose=start_pose, speed=speed, fps=fps)
    print(json.dumps(dict(status='preview_started', mission=mission_name, legs=summaries, frames=len(frames)),
                     ensure_ascii=False), flush=True)

    def make_marker(mid: int, mtype: int, x: float, y: float, z: float, yaw: float,
                    size: tuple[float, float, float], color: tuple[float, float, float, float]) -> Marker:
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = node.get_clock().now().to_msg()
        m.ns = ''
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        qx, qy, qz, qw = quat_z(yaw)
        m.pose.position = Point(x=float(x), y=float(y), z=float(z))
        m.pose.orientation.x = qx
        m.pose.orientation.y = qy
        m.pose.orientation.z = qz
        m.pose.orientation.w = qw
        m.scale.x, m.scale.y, m.scale.z = (float(s) for s in size)
        m.color.r, m.color.g, m.color.b, m.color.a = (float(c) for c in color)
        m.lifetime = Duration(sec=2)
        return m

    mode_colors = {
        'TURN': (0.65, 0.25, 0.95, 0.65),
        'FWD': (0.05, 0.78, 0.98, 0.65),
        'REV': (1.00, 0.50, 0.05, 0.70),
        'ARRIVED': (0.15, 0.85, 0.35, 0.70),
        'DONE': (0.15, 0.85, 0.35, 0.70),
    }

    static_markers: list[Marker] = []
    next_id = BASE_ID
    for idx, (u, v) in enumerate(zip(pts, pts[1:]), 1):
        ux, uy = float(u['pose'][0]), float(u['pose'][1])
        vx, vy = float(v['pose'][0]), float(v['pose'][1])
        dx, dy = vx - ux, vy - uy
        seg_len = math.hypot(dx, dy)
        seg_yaw = math.atan2(dy, dx)
        mx, my = (ux + vx) * 0.5, (uy + vy) * 0.5
        is_rev = bool(v['reverse'])

        corridor_col = (1.0, 0.55, 0.10, 0.26) if is_rev else (0.15, 0.65, 1.0, 0.22)
        arrow_col = (0.98, 0.45, 0.05, 0.95) if is_rev else (0.05, 0.45, 0.95, 0.95)

        static_markers.append(make_marker(
            next_id, Marker.CUBE, mx, my, 0.008, seg_yaw,
            (seg_len + ROBOT_LEN_M, ROBOT_WID_M, 0.008), corridor_col,
        ))
        next_id += 1

        for frac in (0.30, 0.70):
            ax = ux + dx * frac
            ay = uy + dy * frac
            static_markers.append(make_marker(
                next_id, Marker.ARROW, ax, ay, 0.035, seg_yaw,
                (0.14, 0.03, 0.045), arrow_col,
            ))
            next_id += 1

        # Offset label perpendicular to segment so it doesn't sit under the line
        nx, ny = (-dy / max(1e-6, seg_len), dx / max(1e-6, seg_len))
        label_txt = f"{idx}: {'REV' if is_rev else 'FWD'} {seg_len:.2f}m"
        lbl = make_marker(
            next_id, Marker.TEXT_VIEW_FACING, mx + nx * 0.22, my + ny * 0.22, 0.14, 0.0,
            (0.0, 0.0, 0.065), (1.0, 1.0, 1.0, 0.95),
        )
        lbl.text = label_txt
        static_markers.append(lbl)
        next_id += 1

    trail_id = next_id
    body_id = next_id + 1
    arrow_id = next_id + 2
    status_id = next_id + 3
    max_id = status_id

    dt = 1.0 / fps
    done_loops = 0
    trail_pts = frames[0]['trail'] if frames else []

    try:
        while not stop_flag['stop']:
            for fr in frames:
                if stop_flag['stop']:
                    break
                stamp = node.get_clock().now().to_msg()
                out = MarkerArray()
                for m in static_markers:
                    m.header.stamp = stamp
                    out.markers.append(m)

                t_m = make_marker(
                    trail_id, Marker.LINE_STRIP, 0.0, 0.0, 0.03, 0.0,
                    (0.022, 0.0, 0.0), (0.20, 0.95, 0.35, 0.85),
                )
                t_m.points = [Point(x=float(px), y=float(py), z=0.0) for px, py in trail_pts[:fr['trail_len']]]
                out.markers.append(t_m)

                x, y, yaw = fr['x'], fr['y'], fr['yaw']
                mode = fr['mode']
                bx = x - ROBOT_BACK_OFFSET_M * math.cos(yaw)
                by = y - ROBOT_BACK_OFFSET_M * math.sin(yaw)
                out.markers.append(make_marker(
                    body_id, Marker.CUBE, bx, by, 0.06, yaw,
                    (ROBOT_LEN_M, ROBOT_WID_M, 0.10), mode_colors[mode],
                ))
                out.markers.append(make_marker(
                    arrow_id, Marker.ARROW, x, y, 0.13, yaw,
                    (0.22, 0.04, 0.055), (1.0, 0.92, 0.10, 1.0),
                ))
                st = make_marker(
                    status_id, Marker.TEXT_VIEW_FACING, x, y, 0.24, 0.0,
                    (0.0, 0.0, 0.075), (1.0, 1.0, 1.0, 1.0),
                )
                st.text = f"[PREVIEW {mission_name}] {fr['leg_label']} ({mode})"
                out.markers.append(st)

                pub.publish(out)
                rclpy.spin_once(node, timeout_sec=0.0)
                time.sleep(dt)

            done_loops += 1
            if loops > 0 and done_loops >= loops:
                break
    finally:
        clr = MarkerArray()
        stamp = node.get_clock().now().to_msg()
        for mid in range(BASE_ID, max_id + 1):
            dm = Marker()
            dm.header.frame_id = 'map'
            dm.header.stamp = stamp
            dm.ns = ''
            dm.id = mid
            dm.action = Marker.DELETE
            clr.markers.append(dm)
        pub.publish(clr)
        rclpy.spin_once(node, timeout_sec=0.05)
        time.sleep(0.05)
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    cfg_dir = Path(__file__).resolve().parent
    routes_path = cfg_dir / 'routes.yaml'
    missions = read(routes_path)['missions']

    ap = argparse.ArgumentParser(description='Zero-motion RViz route & ghost preview')
    ap.add_argument('mission', choices=sorted(missions.keys()))
    ap.add_argument('--from-current', action='store_true')
    ap.add_argument('--loops', type=int, default=0)
    ap.add_argument('--speed', type=float, default=1.0)
    ap.add_argument('--offline-test', action='store_true')
    args = ap.parse_args()

    pts = missions[args.mission]
    if args.offline_test:
        frames, summaries = build_frames(args.mission, pts, speed=args.speed)
        print(json.dumps(dict(
            status='offline_ok',
            mission=args.mission,
            frames=len(frames),
            legs=summaries,
        ), ensure_ascii=False))
        return

    run_ros_preview(
        args.mission,
        pts,
        from_current=args.from_current,
        loops=args.loops,
        speed=args.speed,
    )


if __name__ == '__main__':
    main()
