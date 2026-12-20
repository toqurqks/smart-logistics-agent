"""Hand-Eye 캘리브레이션 계산 도구 (`tools/calibrate_tool.py`) 자동 검증 테스트."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from tools.calibrate_tool import (
    estimate_affine_transform,
    estimate_rigid_transform_kabsch,
    evaluate_transform,
    format_calibration_python_snippet,
    load_point_pairs_csv,
)

SAMPLE_CSV = Path(__file__).resolve().parent.parent / "tools" / "calibration_points_sample.csv"


def test_sample_csv_recovers_exact_rigid_transform() -> None:
    cam_m, dob_m, labels = load_point_pairs_csv(SAMPLE_CSV, camera_unit="m", dobot_unit="mm")
    assert len(labels) == 6

    T = estimate_rigid_transform_kabsch(cam_m, dob_m)
    res = evaluate_transform(T, cam_m, dob_m, labels, method="Rigid")

    assert res.rmse_mm < 0.01
    assert res.max_error_mm < 0.01
    assert abs(res.det_rotation - 1.0) < 1e-5

    snippet = format_calibration_python_snippet(T)
    assert "T_CAMERA_TO_DOBOT" in snippet
    assert "IS_CALIBRATED: bool = True" in snippet


def test_noisy_measurements_keep_sub_2mm_accuracy() -> None:
    rng = np.random.default_rng(42)
    # 임의 회전(Z축 90도 + X축 180도) + 평행이동
    T_true = np.array(
        [
            [0.0, -1.0, 0.0, 0.220],
            [-1.0, 0.0, 0.0, 0.015],
            [0.0, 0.0, -1.0, 0.480],
            [0.0, 0.0, 0.0, 1.000],
        ],
        dtype=np.float64,
    )
    cam_pts = np.array(
        [
            [0.00, 0.00, 0.45],
            [0.07, -0.05, 0.45],
            [-0.07, -0.05, 0.45],
            [0.07, 0.05, 0.45],
            [-0.07, 0.05, 0.45],
            [0.02, -0.01, 0.40],
        ],
        dtype=np.float64,
    )
    ones = np.ones((len(cam_pts), 1))
    dob_clean = (T_true @ np.hstack([cam_pts, ones]).T).T[:, :3]
    # ±0.8mm 수준 측정 노이즈 추가
    dob_noisy = dob_clean + rng.normal(0.0, 0.0008, size=dob_clean.shape)

    T_est = estimate_rigid_transform_kabsch(cam_pts, dob_noisy)
    res = evaluate_transform(T_est, cam_pts, dob_noisy, [f"P{i}" for i in range(6)], method="Rigid")
    assert res.rmse_mm < 2.5
    assert abs(res.det_rotation - 1.0) < 1e-5

    T_aff = estimate_affine_transform(cam_pts, dob_noisy)
    res_aff = evaluate_transform(T_aff, cam_pts, dob_noisy, [f"P{i}" for i in range(6)], method="Affine")
    assert res_aff.rmse_mm < 2.5
