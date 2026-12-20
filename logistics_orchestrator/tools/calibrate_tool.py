"""
Hand-Eye 캘리브레이션 행렬 자동 계산 도구 (Depth 카메라 -> Dobot 베이스 좌표계).

현장에서 기준점 4~6곳의 (카메라 3D 좌표, Dobot 수동 티칭 좌표) 쌍을 CSV로 기록한 뒤
이 스크립트를 실행하면:
1. Kabsch(SVD) 기반 3D 강체 변환 행렬 T_CAMERA_TO_DOBOT (4x4, meter 단위) 계산
2. (참고용) Affine 3D 변환과 오차(mm) 비교 (깊이 스케일 왜곡 여부 진단)
3. 각 기준점별 오차(dx, dy, dz, 유클리드 거리 mm), RMSE, 최대 오차 출력
4. `core/calibration.py`에 바로 붙여넣을 수 있는 Python 코드 출력

사용 예시:
  # 기본 실행 (카메라: m, Dobot: mm — 현장에서 가장 흔한 조합)
  python tools/calibrate_tool.py --csv tools/calibration_points_sample.csv

  # Dobot 좌표도 meter 단위로 기록한 경우
  python tools/calibrate_tool.py --csv my_points.csv --dobot-unit m

  # 계산된 행렬을 JSON 파일로 저장
  python tools/calibrate_tool.py --csv my_points.csv --save-json calib_result.json
"""

from __future__ import annotations

import argparse
import csv
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass
class CalibrationResult:
    method: str
    matrix_4x4: np.ndarray        # camera(m) -> dobot(m) 4x4 동차 변환 행렬
    per_point_errors_mm: list[dict[str, float]]
    rmse_mm: float
    max_error_mm: float
    det_rotation: float


def load_point_pairs_csv(
    csv_path: Path,
    *,
    camera_unit: str = "m",
    dobot_unit: str = "mm",
) -> tuple[np.ndarray, np.ndarray, list[str]]:
    """
    CSV에서 (카메라 좌표, Dobot 좌표) 쌍을 읽어 모두 meter(m) 단위로 변환해 반환합니다.

    필수 컬럼:
      cam_x, cam_y, cam_z, dobot_x, dobot_y, dobot_z
    선택 컬럼:
      label (예: center, top_left 등)
    """
    cam_scale = 0.001 if camera_unit.lower() == "mm" else 1.0
    dob_scale = 0.001 if dobot_unit.lower() == "mm" else 1.0

    cam_pts: list[list[float]] = []
    dob_pts: list[list[float]] = []
    labels: list[str] = []

    with csv_path.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        required = {"cam_x", "cam_y", "cam_z", "dobot_x", "dobot_y", "dobot_z"}
        if reader.fieldnames is None or not required.issubset(set(reader.fieldnames)):
            raise ValueError(
                f"CSV 헤더에 필수 컬럼이 부족합니다. 필요 컬럼: {sorted(required)}, 현재: {reader.fieldnames}"
            )

        for idx, row in enumerate(reader, start=1):
            if not row.get("cam_x") or str(row["cam_x"]).strip().startswith("#"):
                continue
            cam_pts.append(
                [
                    float(row["cam_x"]) * cam_scale,
                    float(row["cam_y"]) * cam_scale,
                    float(row["cam_z"]) * cam_scale,
                ]
            )
            dob_pts.append(
                [
                    float(row["dobot_x"]) * dob_scale,
                    float(row["dobot_y"]) * dob_scale,
                    float(row["dobot_z"]) * dob_scale,
                ]
            )
            labels.append((row.get("label") or f"P{idx}").strip())

    if len(cam_pts) < 3:
        raise ValueError(f"최소 3개(권장 4~6개) 이상의 기준점이 필요합니다. 현재: {len(cam_pts)}개")

    return np.asarray(cam_pts, dtype=np.float64), np.asarray(dob_pts, dtype=np.float64), labels


def estimate_rigid_transform_kabsch(
    cam_points_m: np.ndarray,
    dobot_points_m: np.ndarray,
) -> np.ndarray:
    """
    Kabsch (SVD) 알고리즘으로 최소제곱 3D 강체 변환 행렬 T (4x4, det(R)=+1)를 계산합니다.
      p_dobot ≈ R @ p_cam + t
    """
    if cam_points_m.shape != dobot_points_m.shape or cam_points_m.shape[1] != 3:
        raise ValueError("cam_points_m과 dobot_points_m은 모두 (N, 3) 형태여야 합니다.")
    if len(cam_points_m) < 3:
        raise ValueError("강체 변환 계산에는 최소 3개 이상의 점이 필요합니다.")

    centroid_cam = cam_points_m.mean(axis=0)
    centroid_dob = dobot_points_m.mean(axis=0)

    src = cam_points_m - centroid_cam
    dst = dobot_points_m - centroid_dob

    H = src.T @ dst
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T

    # 반사(Reflection, det=-1) 방지 보정
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1.0
        R = Vt.T @ U.T

    t = centroid_dob - R @ centroid_cam

    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def estimate_affine_transform(
    cam_points_m: np.ndarray,
    dobot_points_m: np.ndarray,
) -> np.ndarray:
    """
    최소제곱 3D Affine 변환 행렬 (4x4) 계산 (카메라 깊이 스케일 편차 진단용).
    최소 4개의 비공면(non-coplanar) 점이 있을 때 안정적입니다.
    """
    ones = np.ones((len(cam_points_m), 1), dtype=np.float64)
    A = np.hstack([cam_points_m, ones])  # (N, 4)
    X, _, _, _ = np.linalg.lstsq(A, dobot_points_m, rcond=None)  # (4, 3)

    T = np.eye(4, dtype=np.float64)
    T[:3, :4] = X.T
    return T


def evaluate_transform(
    T: np.ndarray,
    cam_points_m: np.ndarray,
    dobot_points_m: np.ndarray,
    labels: list[str],
    method: str,
) -> CalibrationResult:
    ones = np.ones((len(cam_points_m), 1), dtype=np.float64)
    cam_h = np.hstack([cam_points_m, ones])
    pred_m = (T @ cam_h.T).T[:, :3]

    diff_mm = (pred_m - dobot_points_m) * 1000.0
    dists_mm = np.linalg.norm(diff_mm, axis=1)

    per_point = []
    for lbl, d_vec, dist in zip(labels, diff_mm, dists_mm):
        per_point.append(
            {
                "label": lbl,
                "dx_mm": round(float(d_vec[0]), 2),
                "dy_mm": round(float(d_vec[1]), 2),
                "dz_mm": round(float(d_vec[2]), 2),
                "err_mm": round(float(dist), 2),
            }
        )

    rmse_mm = float(np.sqrt(np.mean(dists_mm**2)))
    max_err_mm = float(np.max(dists_mm))
    det_r = float(np.linalg.det(T[:3, :3]))

    return CalibrationResult(
        method=method,
        matrix_4x4=T,
        per_point_errors_mm=per_point,
        rmse_mm=round(rmse_mm, 3),
        max_error_mm=round(max_err_mm, 3),
        det_rotation=round(det_r, 6),
    )


def format_calibration_python_snippet(T: np.ndarray) -> str:
    rows = []
    for r in range(4):
        vals = ", ".join(f"{T[r, c]: .6f}" for c in range(4))
        rows.append(f"        [{vals}],")
    body = "\n".join(rows)
    return (
        "# 아래 코드를 core/calibration.py에 복사해 붙여넣으세요.\n"
        "T_CAMERA_TO_DOBOT: np.ndarray = np.array(\n"
        "    [\n"
        f"{body}\n"
        "    ],\n"
        "    dtype=np.float64,\n"
        ")\n"
        "IS_CALIBRATED: bool = True"
    )


def quality_verdict(rmse_mm: float, max_err_mm: float) -> str:
    if rmse_mm <= 3.0 and max_err_mm <= 5.0:
        return "✅ 우수 (바로 허공 +3cm 안전 테스트 진행 가능)"
    if rmse_mm <= 6.0:
        return "⚠️ 보통 (파지 전 FINE_OFFSET_M 미세 보정 및 이상치 점 확인 권장)"
    return "❌ 오차 큼 (기준점 측정 실수, 단위(m/mm) 혼동, 또는 카메라 흔들림 재확인 필요)"


def main() -> None:
    parser = argparse.ArgumentParser(description="Depth 카메라 -> Dobot 4x4 캘리브레이션 행렬 계산 도구")
    parser.add_argument("--csv", required=True, type=Path, help="측정 기준점 CSV 파일 경로")
    parser.add_argument("--camera-unit", choices=["m", "mm"], default="m", help="CSV의 카메라 좌표 단위 (기본: m)")
    parser.add_argument("--dobot-unit", choices=["mm", "m"], default="mm", help="CSV의 Dobot 좌표 단위 (기본: mm)")
    parser.add_argument("--show-affine", action="store_true", help="참고용 Affine 3D 변환 결과도 함께 출력")
    parser.add_argument("--save-json", type=Path, default=None, help="계산 결과를 JSON 파일로 저장할 경로")
    args = parser.parse_args()

    cam_m, dob_m, labels = load_point_pairs_csv(
        args.csv,
        camera_unit=args.camera_unit,
        dobot_unit=args.dobot_unit,
    )

    T_rigid = estimate_rigid_transform_kabsch(cam_m, dob_m)
    res_rigid = evaluate_transform(T_rigid, cam_m, dob_m, labels, method="Rigid (Kabsch/SVD)")

    print("=" * 72)
    print(f"📐 Hand-Eye 캘리브레이션 결과 ({res_rigid.method}) — 기준점 {len(labels)}개")
    print("=" * 72)
    print(f"RMSE 오차   : {res_rigid.rmse_mm:.3f} mm")
    print(f"최대 오차   : {res_rigid.max_error_mm:.3f} mm")
    print(f"det(R)      : {res_rigid.det_rotation:.6f} (정상 강체 회전 = +1.0)")
    print(f"품질 판정   : {quality_verdict(res_rigid.rmse_mm, res_rigid.max_error_mm)}")
    print("\n[기준점별 잔차 (예측 - 실측, 단위: mm)]")
    for p in res_rigid.per_point_errors_mm:
        print(
            f"  - {p['label']:<12s} | dx={p['dx_mm']:+6.2f}  dy={p['dy_mm']:+6.2f}  "
            f"dz={p['dz_mm']:+6.2f}  | 오차={p['err_mm']:5.2f} mm"
        )

    print("\n" + "-" * 72)
    print(format_calibration_python_snippet(T_rigid))
    print("-" * 72)

    if args.show_affine and len(labels) >= 4:
        T_aff = estimate_affine_transform(cam_m, dob_m)
        res_aff = evaluate_transform(T_aff, cam_m, dob_m, labels, method="Affine 3D")
        print(
            f"\n[참고: Affine 3D 진단] RMSE={res_aff.rmse_mm:.3f} mm, "
            f"최대 오차={res_aff.max_error_mm:.3f} mm, det(A)={res_aff.det_rotation:.4f}"
        )
        if res_rigid.rmse_mm - res_aff.rmse_mm > 3.0:
            print("  💡 Rigid 대비 Affine 오차가 크게 줄었습니다 -> 카메라 Depth 스케일 왜곡 가능성이 있습니다.")

    if args.save_json is not None:
        payload = {
            "method": res_rigid.method,
            "points_count": len(labels),
            "rmse_mm": res_rigid.rmse_mm,
            "max_error_mm": res_rigid.max_error_mm,
            "matrix_4x4": T_rigid.tolist(),
            "per_point_errors_mm": res_rigid.per_point_errors_mm,
        }
        args.save_json.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"\n💾 JSON 저장 완료: {args.save_json}")


if __name__ == "__main__":
    main()
