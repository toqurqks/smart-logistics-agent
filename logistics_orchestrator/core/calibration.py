"""
Depth 카메라(RealSense D435i) 좌표계 -> Dobot 베이스 좌표계 변환 및 MoveJ/MoveL 픽킹 경로 생성 모듈.

기능:
1. 4x4 강체 변환 행렬(`T_CAMERA_TO_DOBOT`) 기반 `camera_color_optical_frame (m)` -> `dobot_base_frame (m/mm)` 변환
2. Kabsch(SVD) 캘리브레이션 결과의 JSON 영속화(`calibration_data.json`) 및 서버 재시작 없는 실시간 갱신
3. 미세 오프셋(`FINE_OFFSET_M`), 허공 안전 테스트 오프셋(`hover_test_offset_mm`, 예: +30mm),
   안전 작업 영역(`DOBOT_WORKSPACE_LIMITS_M`), `NaN/Inf/z<=0` 사전 차단
4. Dobot `MoveJ` / `MoveL` 기반 Pick & Place 안전 웨이포인트 시퀀스 자동 생성:
   - `MoveJ` 접근 상공 -> `MoveL` 수직 하강(파지) -> 흡착/그리퍼 ON -> `MoveL` 수직 상승
   - `MoveJ` 컨베이어 적재 상공 -> `MoveL` 수직 하강(적재) -> 흡착/그리퍼 OFF -> `MoveL` 수직 복귀
"""

from __future__ import annotations

import json
import math
import os
import threading
from pathlib import Path
from typing import Any

import numpy as np

from models.schemas import Pose3D

# 기본 영속화 파일 경로 (환경변수 CALIBRATION_FILE로 재정의 가능)
DEFAULT_CALIBRATION_FILE = Path(
    os.getenv(
        "CALIBRATION_FILE",
        str(Path(__file__).resolve().parent / "calibration_data.json"),
    )
)

# =============================================================================
# 초기 더미 기본값 (실측 캘리브레이션 전 안전 테스트용)
# =============================================================================
DEFAULT_T_CAMERA_TO_DOBOT: np.ndarray = np.array(
    [
        [0.0, -1.0,  0.0, 0.220],
        [-1.0, 0.0,  0.0, 0.000],
        [0.0,  0.0, -1.0, 0.480],
        [0.0,  0.0,  0.0, 1.000],
    ],
    dtype=np.float64,
)

# 모듈 레벨 하위 호환 변수 (런타임 캘리브레이션 갱신 시 함께 동기화)
T_CAMERA_TO_DOBOT: np.ndarray = DEFAULT_T_CAMERA_TO_DOBOT.copy()

FINE_OFFSET_M: tuple[float, float, float] = (0.000, 0.000, 0.000)

DOBOT_WORKSPACE_LIMITS_M: dict[str, tuple[float, float]] = {
    "x": (0.120, 0.300),
    "y": (-0.180, 0.180),
    "z": (-0.050, 0.150),
}

IS_CALIBRATED: bool = False

# MoveJ / MoveL 안전 픽킹 기본 파라미터 (단위: mm)
DEFAULT_APPROACH_HEIGHT_MM: float = 85.0   # 바구니 테두리 회피용 상공 접근 높이 (+85mm)
DEFAULT_HOVER_TEST_OFFSET_MM: float = 0.0  # 1차 허공 테스트 시 +30.0mm로 설정 권장


class WorkspaceRangeError(ValueError):
    """변환된 Dobot 좌표가 안전 작업 영역을 벗어났거나 입력 좌표가 유효하지 않을 때."""


class CalibrationManager:
    """실시간 캘리브레이션 상태 관리 및 JSON 저장/로드 매니저."""

    def __init__(self, storage_path: Path | None = None) -> None:
        self._lock = threading.RLock()
        self.storage_path: Path = storage_path or DEFAULT_CALIBRATION_FILE
        self.matrix_4x4: np.ndarray = DEFAULT_T_CAMERA_TO_DOBOT.copy()
        self.fine_offset_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.workspace_limits_m: dict[str, tuple[float, float]] = {
            k: tuple(v) for k, v in DOBOT_WORKSPACE_LIMITS_M.items()
        }
        self.is_calibrated: bool = False
        self.approach_height_mm: float = DEFAULT_APPROACH_HEIGHT_MM
        self.hover_test_offset_mm: float = DEFAULT_HOVER_TEST_OFFSET_MM
        self.rmse_mm: float | None = None
        self.max_error_mm: float | None = None
        self.det_rotation: float = float(np.linalg.det(self.matrix_4x4[:3, :3]))
        self.points: list[dict[str, Any]] = []
        self.per_point_errors_mm: list[dict[str, Any]] = []

        if self.storage_path.exists():
            try:
                self.load_from_file(self.storage_path)
            except Exception:
                # 손상된 파일로 서버 기동이 막히지 않도록 기본값 유지
                pass
        self._sync_module_globals()

    def _sync_module_globals(self) -> None:
        global T_CAMERA_TO_DOBOT, FINE_OFFSET_M, DOBOT_WORKSPACE_LIMITS_M, IS_CALIBRATED
        T_CAMERA_TO_DOBOT = self.matrix_4x4.copy()
        FINE_OFFSET_M = self.fine_offset_m
        DOBOT_WORKSPACE_LIMITS_M = {k: tuple(v) for k, v in self.workspace_limits_m.items()}
        IS_CALIBRATED = self.is_calibrated

    def load_from_file(self, path: Path | None = None) -> None:
        target = path or self.storage_path
        data = json.loads(target.read_text(encoding="utf-8"))
        with self._lock:
            mat = np.asarray(data["matrix_4x4"], dtype=np.float64)
            if mat.shape != (4, 4):
                raise ValueError("matrix_4x4는 4x4 행렬이어야 합니다.")
            self.matrix_4x4 = mat
            self.is_calibrated = bool(data.get("is_calibrated", True))

            off_mm = data.get("fine_offset_mm")
            if isinstance(off_mm, list) and len(off_mm) == 3:
                self.fine_offset_m = (
                    float(off_mm[0]) / 1000.0,
                    float(off_mm[1]) / 1000.0,
                    float(off_mm[2]) / 1000.0,
                )

            ws_mm = data.get("workspace_limits_mm")
            if isinstance(ws_mm, dict):
                for axis in ("x", "y", "z"):
                    if axis in ws_mm and len(ws_mm[axis]) == 2:
                        lo, hi = float(ws_mm[axis][0]) / 1000.0, float(ws_mm[axis][1]) / 1000.0
                        if hi > lo:
                            self.workspace_limits_m[axis] = (lo, hi)

            if "approach_height_mm" in data:
                self.approach_height_mm = float(data["approach_height_mm"])
            if "hover_test_offset_mm" in data:
                self.hover_test_offset_mm = float(data["hover_test_offset_mm"])

            self.rmse_mm = data.get("rmse_mm")
            self.max_error_mm = data.get("max_error_mm")
            self.det_rotation = float(np.linalg.det(self.matrix_4x4[:3, :3]))
            self.points = list(data.get("points", []))
            self.per_point_errors_mm = list(data.get("per_point_errors_mm", []))
            self._sync_module_globals()

    def save_to_file(self, path: Path | None = None) -> Path:
        target = path or self.storage_path
        with self._lock:
            payload = self.get_status_dict()
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
        return target

    def solve_and_apply(
        self,
        point_pairs: list[dict[str, Any]],
        *,
        persist: bool = True,
    ) -> dict[str, Any]:
        """
        최소 3개(권장 4~6개)의 (카메라 m, Dobot mm) 기준점 쌍으로
        Kabsch(SVD) 3D 강체 변환 행렬을 계산하고 즉시 적용합니다.
        """
        from tools.calibrate_tool import (
            estimate_rigid_transform_kabsch,
            evaluate_transform,
            quality_verdict,
        )

        if len(point_pairs) < 3:
            raise ValueError(f"최소 3개(권장 4~6개) 이상의 기준점이 필요합니다. 현재: {len(point_pairs)}개")

        cam_pts = []
        dob_pts = []
        labels = []
        normalized_points: list[dict[str, Any]] = []
        for idx, p in enumerate(point_pairs, start=1):
            lbl = str(p.get("label") or f"P{idx}").strip()
            cx, cy, cz = float(p["cam_x_m"]), float(p["cam_y_m"]), float(p["cam_z_m"])
            dx_mm, dy_mm, dz_mm = float(p["dobot_x_mm"]), float(p["dobot_y_mm"]), float(p["dobot_z_mm"])
            if not all(math.isfinite(v) for v in (cx, cy, cz, dx_mm, dy_mm, dz_mm)):
                raise ValueError(f"기준점 '{lbl}'에 유효하지 않은 숫자(NaN/Inf)가 포함되어 있습니다.")
            if cz <= 0.0:
                raise ValueError(f"기준점 '{lbl}'의 카메라 Z(깊이)는 0보다 커야 합니다: {cz}")

            cam_pts.append([cx, cy, cz])
            dob_pts.append([dx_mm / 1000.0, dy_mm / 1000.0, dz_mm / 1000.0])
            labels.append(lbl)
            normalized_points.append(
                {
                    "label": lbl,
                    "cam_x_m": round(cx, 5),
                    "cam_y_m": round(cy, 5),
                    "cam_z_m": round(cz, 5),
                    "dobot_x_mm": round(dx_mm, 2),
                    "dobot_y_mm": round(dy_mm, 2),
                    "dobot_z_mm": round(dz_mm, 2),
                }
            )

        cam_arr = np.asarray(cam_pts, dtype=np.float64)
        dob_arr = np.asarray(dob_pts, dtype=np.float64)

        T = estimate_rigid_transform_kabsch(cam_arr, dob_arr)
        res = evaluate_transform(T, cam_arr, dob_arr, labels, method="Rigid (Kabsch/SVD)")

        with self._lock:
            self.matrix_4x4 = T
            self.is_calibrated = True
            self.rmse_mm = res.rmse_mm
            self.max_error_mm = res.max_error_mm
            self.det_rotation = res.det_rotation
            self.points = normalized_points
            self.per_point_errors_mm = res.per_point_errors_mm
            self._sync_module_globals()

        if persist:
            self.save_to_file()

        status = self.get_status_dict()
        status["verdict"] = quality_verdict(res.rmse_mm, res.max_error_mm)
        return status

    def update_tuning(
        self,
        *,
        fine_offset_mm: list[float] | None = None,
        approach_height_mm: float | None = None,
        hover_test_offset_mm: float | None = None,
        workspace_limits_mm: dict[str, list[float]] | None = None,
        persist: bool = True,
    ) -> dict[str, Any]:
        with self._lock:
            if fine_offset_mm is not None:
                if len(fine_offset_mm) != 3:
                    raise ValueError("fine_offset_mm는 [dx, dy, dz] 3개 값이어야 합니다.")
                self.fine_offset_m = (
                    float(fine_offset_mm[0]) / 1000.0,
                    float(fine_offset_mm[1]) / 1000.0,
                    float(fine_offset_mm[2]) / 1000.0,
                )
            if approach_height_mm is not None:
                if not (5.0 <= float(approach_height_mm) <= 180.0):
                    raise ValueError("approach_height_mm는 5~180 mm 범위여야 합니다.")
                self.approach_height_mm = float(approach_height_mm)
            if hover_test_offset_mm is not None:
                if not (-30.0 <= float(hover_test_offset_mm) <= 100.0):
                    raise ValueError("hover_test_offset_mm는 -30~100 mm 범위여야 합니다.")
                self.hover_test_offset_mm = float(hover_test_offset_mm)
            if workspace_limits_mm is not None:
                for axis in ("x", "y", "z"):
                    if axis in workspace_limits_mm:
                        bounds = workspace_limits_mm[axis]
                        if len(bounds) != 2 or float(bounds[1]) <= float(bounds[0]):
                            raise ValueError(f"workspace_limits_mm['{axis}']는 [min, max] (max > min) 형식이어야 합니다.")
                        self.workspace_limits_m[axis] = (float(bounds[0]) / 1000.0, float(bounds[1]) / 1000.0)
            self._sync_module_globals()

        if persist:
            self.save_to_file()
        return self.get_status_dict()

    def reset_to_default(self, *, persist: bool = False) -> dict[str, Any]:
        with self._lock:
            self.matrix_4x4 = DEFAULT_T_CAMERA_TO_DOBOT.copy()
            self.fine_offset_m = (0.0, 0.0, 0.0)
            self.workspace_limits_m = {
                "x": (0.120, 0.300),
                "y": (-0.180, 0.180),
                "z": (-0.050, 0.150),
            }
            self.is_calibrated = False
            self.approach_height_mm = DEFAULT_APPROACH_HEIGHT_MM
            self.hover_test_offset_mm = DEFAULT_HOVER_TEST_OFFSET_MM
            self.rmse_mm = None
            self.max_error_mm = None
            self.det_rotation = float(np.linalg.det(self.matrix_4x4[:3, :3]))
            self.points = []
            self.per_point_errors_mm = []
            self._sync_module_globals()
        if persist and self.storage_path.exists():
            self.storage_path.unlink(missing_ok=True)
        return self.get_status_dict()

    def get_status_dict(self) -> dict[str, Any]:
        with self._lock:
            return {
                "is_calibrated": self.is_calibrated,
                "matrix_4x4": [[round(float(v), 6) for v in row] for row in self.matrix_4x4.tolist()],
                "fine_offset_mm": [round(v * 1000.0, 2) for v in self.fine_offset_m],
                "approach_height_mm": round(self.approach_height_mm, 2),
                "hover_test_offset_mm": round(self.hover_test_offset_mm, 2),
                "workspace_limits_mm": {
                    axis: [round(lo * 1000.0, 1), round(hi * 1000.0, 1)]
                    for axis, (lo, hi) in self.workspace_limits_m.items()
                },
                "rmse_mm": self.rmse_mm,
                "max_error_mm": self.max_error_mm,
                "det_rotation": round(self.det_rotation, 6),
                "points": list(self.points),
                "per_point_errors_mm": list(self.per_point_errors_mm),
            }


# 전역 싱글톤 캘리브레이션 매니저
calibration_manager = CalibrationManager()


def is_calibrated() -> bool:
    return calibration_manager.is_calibrated


def _validate_workspace(
    x_m: float,
    y_m: float,
    z_m: float,
    limits_m: dict[str, tuple[float, float]] | None = None,
) -> None:
    lim = limits_m or calibration_manager.workspace_limits_m
    for axis, val in (("x", x_m), ("y", y_m), ("z", z_m)):
        if not math.isfinite(val):
            raise WorkspaceRangeError(f"변환된 Dobot {axis.upper()} 좌표가 유효하지 않습니다({val}).")
        low, high = lim[axis]
        if not (low <= val <= high):
            raise WorkspaceRangeError(
                f"변환된 Dobot {axis.upper()} 좌표({val:.4f}m = {val*1000:.1f}mm)가 "
                f"안전 범위 [{low*1000:.1f}mm, {high*1000:.1f}mm]를 벗어났습니다."
            )


def camera_to_dobot(
    camera_pose: Pose3D,
    *,
    enforce_workspace_limits: bool = True,
    include_hover_offset: bool = False,
) -> Pose3D:
    """
    Depth 카메라 3D 좌표(m)를 Dobot 기준 3D 좌표(m)로 변환합니다.

    Args:
        camera_pose: 카메라 좌표계(`camera_color_optical_frame`) 기준 물체 좌표 (m, rad)
        enforce_workspace_limits: True이면 Dobot 안전 작업 영역 이탈 시 WorkspaceRangeError 발생
        include_hover_offset: True이면 1차 허공 테스트 오프셋(`hover_test_offset_mm`)을 Z에 추가
    """
    if not all(math.isfinite(v) for v in (camera_pose.x, camera_pose.y, camera_pose.z)):
        raise WorkspaceRangeError("카메라 좌표에 NaN/Inf 값이 포함되어 있습니다.")
    if camera_pose.z <= 0.0:
        raise WorkspaceRangeError(f"카메라 Depth(z)가 0 이하입니다: {camera_pose.z:.4f}m")

    with calibration_manager._lock:
        T = calibration_manager.matrix_4x4.copy()
        dx, dy, dz = calibration_manager.fine_offset_m
        hover_m = (calibration_manager.hover_test_offset_mm / 1000.0) if include_hover_offset else 0.0
        limits = dict(calibration_manager.workspace_limits_m)

    p_cam = np.array([camera_pose.x, camera_pose.y, camera_pose.z, 1.0], dtype=np.float64)
    p_dobot = T @ p_cam

    x_m = float(p_dobot[0] + dx)
    y_m = float(p_dobot[1] + dy)
    z_m = float(p_dobot[2] + dz + hover_m)

    if enforce_workspace_limits:
        _validate_workspace(x_m, y_m, z_m, limits_m=limits)

    # 회전 행렬의 XY 평면 회전을 반영한 Dobot R축 yaw 계산
    rot_yaw = math.atan2(float(T[1, 0]), float(T[0, 0]))
    dobot_yaw = camera_pose.yaw + rot_yaw if abs(camera_pose.yaw) > 1e-6 else 0.0

    return Pose3D(
        x=round(x_m, 4),
        y=round(y_m, 4),
        z=round(z_m, 4),
        roll=0.0,
        pitch=0.0,
        yaw=round(dobot_yaw, 4),
        frame_id="dobot_base_frame",
    )


def pose_m_to_dobot_mm(dobot_pose: Pose3D) -> dict[str, float]:
    """표준 좌표(m, rad)를 Dobot 드라이버 단위(mm, deg)로 변환합니다."""
    return {
        "x_mm": round(dobot_pose.x * 1000.0, 2),
        "y_mm": round(dobot_pose.y * 1000.0, 2),
        "z_mm": round(dobot_pose.z * 1000.0, 2),
        "r_deg": round(math.degrees(dobot_pose.yaw), 2),
    }


def plan_dobot_pick_place_waypoints(
    camera_pose: Pose3D,
    *,
    place_pose_m: Pose3D | None = None,
    approach_height_mm: float | None = None,
    hover_test_offset_mm: float | None = None,
    include_place_sequence: bool = True,
) -> dict[str, Any]:
    """
    카메라 3D 좌표(m)로부터 Dobot이 `MoveJ` / `MoveL`로 안전하게 파지(및 적재)할
    전체 웨이포인트 시퀀스를 생성합니다.

    전략:
    - 장거리 수평 이동 및 상공 진입: `MoveJ` (빠르고 특이점 회피에 유리)
    - 물체 직상공 수직 하강 / 상승: `MoveL` (바구니 벽면 및 인접 블록 충돌 방지)
    """
    with calibration_manager._lock:
        eff_approach_mm = (
            float(approach_height_mm)
            if approach_height_mm is not None
            else calibration_manager.approach_height_mm
        )
        eff_hover_mm = (
            float(hover_test_offset_mm)
            if hover_test_offset_mm is not None
            else calibration_manager.hover_test_offset_mm
        )
        limits = dict(calibration_manager.workspace_limits_m)
        calibrated = calibration_manager.is_calibrated

    # 1. 카메라 -> Dobot 기본 픽킹 좌표 변환 (workspace 검사 포함)
    raw_dobot_pose = camera_to_dobot(camera_pose, enforce_workspace_limits=False, include_hover_offset=False)
    pick_x_m = raw_dobot_pose.x
    pick_y_m = raw_dobot_pose.y
    pick_z_m = round(raw_dobot_pose.z + eff_hover_mm / 1000.0, 4)

    pick_pose_m = Pose3D(
        x=pick_x_m,
        y=pick_y_m,
        z=pick_z_m,
        roll=0.0,
        pitch=0.0,
        yaw=raw_dobot_pose.yaw,
        frame_id="dobot_base_frame",
    )

    warnings: list[str] = []
    if not calibrated:
        warnings.append(
            "임시 더미 캘리브레이션 행렬을 사용 중입니다. 실기기 이동 전 4~6개 기준점으로 Hand-Eye 캘리브레이션을 완료하세요."
        )
    if eff_hover_mm > 0.0:
        warnings.append(f"허공 안전 테스트 오프셋(+{eff_hover_mm:.1f}mm)이 적용되어 물체 위에서 정지합니다.")
    if eff_approach_mm < 50.0:
        warnings.append(
            f"상공 접근 높이(+{eff_approach_mm:.1f}mm)가 낮아 바구니 테두리와 충돌할 수 있습니다. (권장: 75~95mm)"
        )

    in_workspace = True
    try:
        _validate_workspace(pick_pose_m.x, pick_pose_m.y, pick_pose_m.z, limits_m=limits)
    except WorkspaceRangeError as exc:
        in_workspace = False
        warnings.append(str(exc))

    z_max_mm = round(limits["z"][1] * 1000.0, 2)
    pick_mm = pose_m_to_dobot_mm(pick_pose_m)
    approach_z_mm = round(min(pick_mm["z_mm"] + eff_approach_mm, z_max_mm), 2)
    if pick_mm["z_mm"] + eff_approach_mm > z_max_mm:
        warnings.append(
            f"접근 상공 Z({pick_mm['z_mm'] + eff_approach_mm:.1f}mm)가 상한({z_max_mm:.1f}mm)으로 클램프되었습니다."
        )

    def _wp(
        step: int,
        name: str,
        motion: str,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        r_deg: float,
        suction: bool | None,
        note: str,
    ) -> dict[str, Any]:
        cmd = (
            f"{motion}(x={x_mm:.2f}, y={y_mm:.2f}, z={z_mm:.2f}, r={r_deg:.2f})"
            if motion in {"MoveJ", "MoveL"}
            else f"{motion}(suction={'ON' if suction else 'OFF'})"
        )
        return {
            "step": step,
            "name": name,
            "motion": motion,
            "x_mm": round(x_mm, 2),
            "y_mm": round(y_mm, 2),
            "z_mm": round(z_mm, 2),
            "r_deg": round(r_deg, 2),
            "suction": suction,
            "command": cmd,
            "note": note,
        }

    waypoints: list[dict[str, Any]] = [
        _wp(
            1,
            "APPROACH_PICK",
            "MoveJ",
            pick_mm["x_mm"],
            pick_mm["y_mm"],
            approach_z_mm,
            pick_mm["r_deg"],
            False,
            f"바구니 상공 안전 높이로 먼저 이동 (+{approach_z_mm - pick_mm['z_mm']:.1f}mm, 테두리 회피)",
        ),
        _wp(
            2,
            "DESCEND_PICK",
            "MoveL",
            pick_mm["x_mm"],
            pick_mm["y_mm"],
            pick_mm["z_mm"],
            pick_mm["r_deg"],
            False,
            "Z축 수직 직선 하강 (블록 파지)",
        ),
        _wp(
            3,
            "GRASP_ON",
            "IO_WAIT",
            pick_mm["x_mm"],
            pick_mm["y_mm"],
            pick_mm["z_mm"],
            pick_mm["r_deg"],
            True,
            "흡착컵/그리퍼 ON 후 0.4초 안정화 대기",
        ),
        _wp(
            4,
            "RETRACT_PICK",
            "MoveL",
            pick_mm["x_mm"],
            pick_mm["y_mm"],
            approach_z_mm,
            pick_mm["r_deg"],
            True,
            "수직 직선 상승 (바구니 탈출)",
        ),
    ]

    if include_place_sequence and place_pose_m is not None:
        place_mm = pose_m_to_dobot_mm(place_pose_m)
        place_above_z_mm = round(min(place_mm["z_mm"] + eff_approach_mm, z_max_mm), 2)
        waypoints.extend(
            [
                _wp(
                    5,
                    "APPROACH_PLACE",
                    "MoveJ",
                    place_mm["x_mm"],
                    place_mm["y_mm"],
                    place_above_z_mm,
                    place_mm["r_deg"],
                    True,
                    "컨베이어 시작점 상공 이동",
                ),
                _wp(
                    6,
                    "DESCEND_PLACE",
                    "MoveL",
                    place_mm["x_mm"],
                    place_mm["y_mm"],
                    place_mm["z_mm"],
                    place_mm["r_deg"],
                    True,
                    "컨베이어 시작점 수직 하강",
                ),
                _wp(
                    7,
                    "RELEASE_OFF",
                    "IO_WAIT",
                    place_mm["x_mm"],
                    place_mm["y_mm"],
                    place_mm["z_mm"],
                    place_mm["r_deg"],
                    False,
                    "흡착컵/그리퍼 OFF 후 0.3초 대기",
                ),
                _wp(
                    8,
                    "RETRACT_PLACE",
                    "MoveL",
                    place_mm["x_mm"],
                    place_mm["y_mm"],
                    place_above_z_mm,
                    place_mm["r_deg"],
                    False,
                    "컨베이어 상공 안전 복귀",
                ),
            ]
        )

    return {
        "is_calibrated": calibrated,
        "in_workspace": in_workspace,
        "safe_to_execute": calibrated and in_workspace,
        "camera_pose": camera_pose,
        "dobot_pick_pose_m": pick_pose_m,
        "dobot_pick_pose_mm": pick_mm,
        "approach_height_mm": eff_approach_mm,
        "hover_test_offset_mm": eff_hover_mm,
        "warnings": warnings,
        "waypoints": waypoints,
    }
