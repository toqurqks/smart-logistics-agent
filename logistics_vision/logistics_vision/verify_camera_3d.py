"""
RealSense D435i + YOLO 3D 좌표 실시간 검증 및 캘리브레이션 포인트 수집 CLI.

기능:
1. 실시간 RGB + Depth 컬러맵 화면에 YOLO 바운딩 박스, 색상 라벨, 3D 카메라 좌표(m/mm) 오버레이
2. 마우스 클릭으로 임의 픽셀의 3D 좌표(x, y, z) m 즉시 측정 (Hand-Eye 캘리브레이션 기준점 측정용)
3. 단축키:
   - [s] : 다중 프레임(기본 5프레임) 중앙값 안정화 검출 실행 (ROS 2 /vision/detect_object와 동일 로직)
   - [c] : 현재 측정된 3D 좌표(클릭 좌표 또는 1순위 검출 물체)를 캘리브레이션 CSV에 추가
   - [1] / [2] / [0] : 목표 색상 필터 RED / BLUE / ALL 전환
   - [h] : HSV 블록 보조 검출 ON/OFF 토글 (커스텀 YOLO 학습 전 단색 블록 테스트용)
   - [d] : Depth 컬러맵 나란히 보기 ON/OFF
   - [q] / [ESC] : 종료
4. `--headless` 모드: GUI 없이 터미널에서 다중 프레임 안정화 검출 결과를 JSON으로 출력

실행 예시:
  python3 -m logistics_vision.verify_camera_3d --model yolov8n.pt --fallback-hsv
  python3 -m logistics_vision.verify_camera_3d --model best.pt --target RED
  python3 -m logistics_vision.verify_camera_3d --headless --frames 5 --target ALL --fallback-hsv
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from logistics_vision.config import VisionConfig
from logistics_vision.depth_utils import Detection3D
from logistics_vision.realsense_camera import RGBDFrame, RealSenseCamera
from logistics_vision.yolo_detector import YoloDepthDetector, normalize_target_color


COLOR_BGR_MAP = {
    "RED": (60, 60, 245),
    "BLUE": (245, 130, 60),
    "UNKNOWN": (0, 215, 255),
}


def render_overlay(
    frame: RGBDFrame,
    detections: list[Detection3D],
    *,
    target_color: str,
    detector_mode: str,
    roi_xyxy: tuple[int, int, int, int] | None = None,
    clicked_px: tuple[int, int] | None = None,
    clicked_3d: tuple[float, float, float] | None = None,
    show_depth: bool = True,
) -> np.ndarray:
    vis = frame.color_bgr.copy()
    h, w = vis.shape[:2]

    if roi_xyxy is not None:
        rx1, ry1, rx2, ry2 = roi_xyxy
        cv2.rectangle(vis, (rx1, ry1), (rx2, ry2), (0, 220, 120), 2)
        cv2.putText(vis, "ROI", (rx1 + 4, max(44, ry1 + 16)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 120), 1, cv2.LINE_AA)

    for idx, det in enumerate(detections):
        x1, y1, x2, y2 = det.bbox_xyxy
        u, v = det.center_px
        color = COLOR_BGR_MAP.get(det.color_label, (0, 255, 0))
        thickness = 3 if idx == 0 else 2

        cv2.rectangle(vis, (x1, y1), (x2, y2), color, thickness)
        cv2.circle(vis, (u, v), 5, (0, 255, 0), -1)

        header = f"[{det.color_label}] {det.class_name} {det.confidence:.2f}"
        if det.source == "hsv_fallback":
            header += " (HSV)"
        coord_m = f"X:{det.x_m:+.3f} Y:{det.y_m:+.3f} Z:{det.z_m:.3f} m"
        coord_mm = f"({det.x_m*1000:+.0f}, {det.y_m*1000:+.0f}, {det.z_m*1000:.0f} mm)"

        tx = max(6, min(x1, w - 250))
        ty = max(42, y1 - 8)
        cv2.putText(vis, header, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 2, cv2.LINE_AA)
        cv2.putText(vis, coord_m, (tx, min(h - 24, y2 + 18)), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(vis, coord_mm, (tx, min(h - 6, y2 + 36)), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (180, 255, 180), 1, cv2.LINE_AA)

    # 마우스 클릭 픽셀 3D 측정 오버레이
    if clicked_px is not None:
        cu, cv_y = clicked_px
        cv2.drawMarker(vis, (cu, cv_y), (0, 255, 255), cv2.MARKER_CROSS, 18, 2)
        if clicked_3d is not None:
            cx, cy, cz = clicked_3d
            txt = f"Click({cu},{cv_y}) -> X:{cx:+.4f} Y:{cy:+.4f} Z:{cz:.4f} m"
            cv2.putText(vis, txt, (10, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2, cv2.LINE_AA)
        else:
            cv2.putText(
                vis,
                f"Click({cu},{cv_y}) -> Invalid Depth (0 or out of range)",
                (10, h - 14),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 120, 255),
                2,
                cv2.LINE_AA,
            )

    # 상단 HUD
    hud = (
        f"Mode:{detector_mode.upper()} | Target:{target_color} | Det:{len(detections)} | "
        "[1]RED [2]BLUE [0]ALL [m]Mode [s]Stable [c]CSV [d]Depth [q]Quit"
    )
    cv2.rectangle(vis, (0, 0), (w, 28), (18, 24, 38), -1)
    cv2.putText(vis, hud, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (235, 242, 255), 1, cv2.LINE_AA)

    if not show_depth:
        return vis

    depth_m = frame.depth_raw.astype(np.float32) * frame.depth_scale
    depth_norm = np.clip((depth_m / 1.5) * 255.0, 0, 255).astype(np.uint8)
    depth_color = cv2.applyColorMap(depth_norm, cv2.COLORMAP_JET)
    depth_color[frame.depth_raw == 0] = (20, 20, 20)
    cv2.putText(depth_color, "Aligned Depth (0~1.5m)", (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    return np.hstack([vis, depth_color])


def append_calibration_csv(
    csv_path: Path,
    label: str,
    cam_xyz_m: tuple[float, float, float],
) -> None:
    """`logistics_orchestrator/tools/calibrate_tool.py` 호환 CSV 형식으로 카메라 3D 좌표를 추가합니다."""
    is_new = not csv_path.exists()
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with csv_path.open("a", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        if is_new:
            writer.writerow(["label", "cam_x", "cam_y", "cam_z", "dobot_x", "dobot_y", "dobot_z"])
        writer.writerow(
            [
                label,
                f"{cam_xyz_m[0]:.5f}",
                f"{cam_xyz_m[1]:.5f}",
                f"{cam_xyz_m[2]:.5f}",
                "TODO_DOBOT_X_MM",
                "TODO_DOBOT_Y_MM",
                "TODO_DOBOT_Z_MM",
            ]
        )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="RealSense D435i + YOLO 3D 좌표 검증 도구")
    parser.add_argument("--model", default="yolov8n.pt", help="YOLO 가중치 경로 (기본: yolov8n.pt)")
    parser.add_argument("--target", default="ALL", help="목표 색상 필터 (RED, BLUE, ALL)")
    parser.add_argument("--conf", type=float, default=0.35, help="YOLO 신뢰도 임계값 (기본: 0.35)")
    parser.add_argument("--classes", nargs="*", default=[], help="허용할 YOLO 클래스명 목록 (비우면 전체)")
    parser.add_argument("--color-mode", choices=["auto", "class", "hsv"], default="auto", help="색상 판별 모드")
    parser.add_argument("--detector-mode", choices=["hybrid", "yolo", "hsv"], default="hybrid", help="검출 모드 (기본: hybrid)")
    parser.add_argument("--roi", nargs=4, type=int, metavar=("X1", "Y1", "X2", "Y2"), default=None, help="작업 영역 ROI (픽셀)")
    parser.add_argument("--fallback-hsv", action="store_true", help="(--detector-mode hybrid 호환 옵션)")
    parser.add_argument("--width", type=int, default=640, help="카메라 가로 해상도")
    parser.add_argument("--height", type=int, default=480, help="카메라 세로 해상도")
    parser.add_argument("--fps", type=int, default=30, help="카메라 FPS")
    parser.add_argument("--frames", type=int, default=5, help="안정화 중앙값 계산 프레임 수")
    parser.add_argument("--headless", action="store_true", help="GUI 없이 다중 프레임 안정화 검출 1회 수행 후 JSON 출력")
    parser.add_argument("--no-depth-view", action="store_true", help="Depth 컬러맵 숨김")
    parser.add_argument(
        "--save-csv",
        type=Path,
        default=Path("calibration_points_recorded.csv"),
        help="[c] 키로 저장할 캘리브레이션 CSV 경로",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    detector_mode = "hybrid" if args.fallback_hsv and args.detector_mode == "yolo" else args.detector_mode
    roi_tuple = tuple(args.roi) if args.roi is not None else None
    cfg = VisionConfig(
        width=args.width,
        height=args.height,
        fps=args.fps,
        roi_xyxy=roi_tuple,
        detector_mode=detector_mode,
        model_path=args.model,
        conf_threshold=args.conf,
        allowed_classes=args.classes,
        color_mode=args.color_mode,
        enable_hsv_fallback=(detector_mode != "yolo"),
        stable_frames=args.frames,
    )
    target_color = normalize_target_color(args.target)

    print(f"[Vision] 검출 모드: {cfg.detector_mode} | YOLO 모델: {cfg.model_path} | ROI: {cfg.roi_xyxy}")
    detector = YoloDepthDetector(cfg)

    with RealSenseCamera(cfg) as cam:
        print(f"[Vision] 카메라 연결됨: {cam.device_info}")
        print(f"[Vision] Intrinsics: {cam.intrinsics}")

        if args.headless:
            det, _ = detector.detect_target_stable(
                cam.get_aligned_frame,
                target_color=target_color,
                num_frames=cfg.stable_frames,
                detector_mode=cfg.detector_mode,
            )
            payload: dict[str, Any] = {
                "detected": det is not None,
                "target_color": target_color,
                "detector_mode": cfg.detector_mode,
                "roi_xyxy": list(cfg.roi_xyxy) if cfg.roi_xyxy else None,
                "device": cam.device_info,
                "result": det.to_dict() if det else None,
            }
            print(json.dumps(payload, indent=2, ensure_ascii=False))
            return

        # OpenCV Qt 백엔드에서는 창 이름에 비-ASCII 문자(예: '—')가 들어가면
        # cvSetMouseCallback에서 NULL window handler 에러가 발생하므로 순수 ASCII만 사용
        win_name = "Smart Logistics Vision - YOLO 3D Verify"
        cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)

        mode_cycle = ["hybrid", "hsv", "yolo"]
        state: dict[str, Any] = {
            "clicked_px": None,
            "show_depth": not args.no_depth_view,
            "detector_mode": cfg.detector_mode,
            "target_color": target_color,
            "saved_count": 0,
        }

        def _on_mouse(event: int, x: int, y: int, _flags: int, _param: Any) -> None:
            if event == cv2.EVENT_LBUTTONDOWN and x < cfg.width and y < cfg.height:
                state["clicked_px"] = (x, y)
            elif event == cv2.EVENT_RBUTTONDOWN:
                state["clicked_px"] = None

        mouse_bound = False
        print("[Vision] 실시간 3D 검증 창을 열었습니다. [m] 모드 전환, [s] 안정화 측정, [c] CSV 기록, [q] 종료")

        while True:
            frame = cam.get_aligned_frame()
            detections = detector.detect_frame(
                frame,
                target_color=state["target_color"],
                detector_mode=state["detector_mode"],
            )

            clicked_3d = None
            if state["clicked_px"] is not None:
                cu, cv_y = state["clicked_px"]
                clicked_3d, _ = cam.pixel_to_3d(frame, cu, cv_y)

            canvas = render_overlay(
                frame,
                detections,
                target_color=state["target_color"],
                detector_mode=state["detector_mode"],
                roi_xyxy=cfg.roi_xyxy,
                clicked_px=state["clicked_px"],
                clicked_3d=clicked_3d,
                show_depth=state["show_depth"],
            )
            cv2.imshow(win_name, canvas)
            if not mouse_bound:
                cv2.setMouseCallback(win_name, _on_mouse)
                mouse_bound = True

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key == ord("1"):
                state["target_color"] = "RED"
            elif key == ord("2"):
                state["target_color"] = "BLUE"
            elif key == ord("0"):
                state["target_color"] = "ALL"
            elif key == ord("m"):
                next_i = (mode_cycle.index(state["detector_mode"]) + 1) % len(mode_cycle)
                state["detector_mode"] = mode_cycle[next_i]
                print(f"[Vision] Detector Mode -> {state['detector_mode']}")
            elif key == ord("d"):
                state["show_depth"] = not state["show_depth"]
            elif key == ord("s"):
                det, _ = detector.detect_target_stable(
                    cam.get_aligned_frame,
                    target_color=state["target_color"],
                    num_frames=cfg.stable_frames,
                    detector_mode=state["detector_mode"],
                )
                print("=" * 64)
                if det is None:
                    print(f"[안정화 측정 실패] 목표({state['target_color']}) 물체를 찾지 못했습니다.")
                else:
                    print(json.dumps(det.to_dict(), indent=2, ensure_ascii=False))
                print("=" * 64)
            elif key == ord("c"):
                point_to_save: tuple[float, float, float] | None = None
                source_tag = ""
                if clicked_3d is not None:
                    point_to_save = clicked_3d
                    source_tag = "click"
                elif detections:
                    d0 = detections[0]
                    point_to_save = (d0.x_m, d0.y_m, d0.z_m)
                    source_tag = d0.color_label.lower()

                if point_to_save is None:
                    print("[CSV 기록 실패] 저장할 클릭 좌표 또는 검출 물체가 없습니다.")
                else:
                    state["saved_count"] += 1
                    lbl = f"P{state['saved_count']}_{source_tag}"
                    append_calibration_csv(args.save_csv, lbl, point_to_save)
                    print(
                        f"[CSV 기록 완료] {args.save_csv} <- {lbl}: "
                        f"({point_to_save[0]:+.5f}, {point_to_save[1]:+.5f}, {point_to_save[2]:.5f}) m"
                    )

        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
