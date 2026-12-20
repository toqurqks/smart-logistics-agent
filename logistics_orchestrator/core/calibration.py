"""
Depth 카메라(RealSense D435i) 좌표계 -> Dobot 베이스 좌표계 변환 모듈.

=============================================================================
[TODO: USER_FILL] 실제 카메라 & Dobot 장비 연결 시 반드시 채워야 할 파일입니다!
=============================================================================
현재는 기기 없이 통신/제어 흐름을 검증할 수 있도록 임의의 더미 변환 행렬과
안전 작업 영역(Workspace) 클램프 예시를 넣어 두었습니다.

추후 Hand-Eye 캘리브레이션을 수행한 뒤:
1) `T_CAMERA_TO_DOBOT` 4x4 동차 변환 행렬(또는 Affine 변환 계수)을 실측값으로 교체하세요.
2) `DOBOT_WORKSPACE_LIMITS_M`를 실제 Dobot Magician 도달 가능 범위로 맞추세요.
3) `pose_m_to_dobot_mm()`에서 Dobot SDK(mm, deg) 규격에 맞는지 확인하세요.
"""

from __future__ import annotations

import math
import numpy as np

from models.schemas import Pose3D


# =============================================================================
# [TODO: USER_FILL] 1. Hand-Eye 캘리브레이션 4x4 동차 변환 행렬 (카메라 -> Dobot)
# =============================================================================
# 단위: 회전(무차원 3x3), 평행이동 t = [tx, ty, tz] (단위: meter)
#
# 수식:
#     [ X_dobot ]                     [ X_cam ]
#     [ Y_dobot ] = T_CAMERA_TO_DOBOT [ Y_cam ]
#     [ Z_dobot ]                     [ Z_cam ]
#     [    1    ]                     [   1   ]
#
# 아래 값은 현재 "임의의 더미 값"입니다. (카메라가 작업대 위 0.48m 높이에서
# 아래를 내려다보는 Eye-to-Hand 배치를 가정한 예시 행렬)
T_CAMERA_TO_DOBOT: np.ndarray = np.array(
    [
        [0.0, -1.0,  0.0, 0.220],   # [TODO: USER_FILL] Dobot X 축 변환 행
        [-1.0, 0.0,  0.0, 0.000],   # [TODO: USER_FILL] Dobot Y 축 변환 행
        [0.0,  0.0, -1.0, 0.480],   # [TODO: USER_FILL] Dobot Z 축 변환 행 (카메라 높이 오프셋)
        [0.0,  0.0,  0.0, 1.000],
    ],
    dtype=np.float64,
)

# [TODO: USER_FILL] 2. 미세 보정 오프셋 (단위: meter) — 캘리브레이션 후 1~5mm 미세 튜닝용
FINE_OFFSET_M: tuple[float, float, float] = (
    0.000,  # dx (m)
    0.000,  # dy (m)
    0.000,  # dz (m) - 예: 흡착컵/그리퍼 끝단 길이 보정
)

# [TODO: USER_FILL] 3. Dobot Magician 안전 작업 영역 제한 (단위: meter)
# 실제 기기 연결 시 충돌/리밋 초과를 막기 위해 실측 안전 범위로 수정하세요.
DOBOT_WORKSPACE_LIMITS_M: dict[str, tuple[float, float]] = {
    "x": (0.120, 0.300),
    "y": (-0.180, 0.180),
    "z": (-0.050, 0.150),
}

# 캘리브레이션이 아직 더미 상태임을 로그로 알리기 위한 플래그
# [TODO: USER_FILL] 실측 행렬을 입력한 뒤 True로 변경하세요.
IS_CALIBRATED: bool = False


class WorkspaceRangeError(ValueError):
    """변환된 Dobot 좌표가 안전 작업 영역을 벗어났을 때 발생하는 예외."""


def camera_to_dobot(
    camera_pose: Pose3D,
    *,
    enforce_workspace_limits: bool = True,
) -> Pose3D:
    """
    Depth 카메라 3D 좌표(m)를 Dobot 기준 3D 좌표(m)로 변환합니다.

    Args:
        camera_pose: 카메라 좌표계(`camera_color_optical_frame`) 기준 물체 좌표 (m, rad)
        enforce_workspace_limits: True이면 Dobot 안전 작업 영역 이탈 시 예외 발생

    Returns:
        Dobot 베이스 좌표계(`dobot_base_frame`) 기준 좌표 (m, rad)
    """
    p_cam = np.array([camera_pose.x, camera_pose.y, camera_pose.z, 1.0], dtype=np.float64)
    p_dobot = T_CAMERA_TO_DOBOT @ p_cam

    dx, dy, dz = FINE_OFFSET_M
    x_m = float(p_dobot[0] + dx)
    y_m = float(p_dobot[1] + dy)
    z_m = float(p_dobot[2] + dz)

    if enforce_workspace_limits:
        _validate_workspace(x_m, y_m, z_m)

    # [TODO: USER_FILL] 물체 회전(yaw)이 필요한 경우 카메라 yaw -> Dobot R축 변환 추가
    return Pose3D(
        x=round(x_m, 4),
        y=round(y_m, 4),
        z=round(z_m, 4),
        roll=0.0,
        pitch=0.0,
        yaw=round(camera_pose.yaw, 4),
        frame_id="dobot_base_frame",
    )


def _validate_workspace(x_m: float, y_m: float, z_m: float) -> None:
    for axis, val in (("x", x_m), ("y", y_m), ("z", z_m)):
        low, high = DOBOT_WORKSPACE_LIMITS_M[axis]
        if not (low <= val <= high):
            raise WorkspaceRangeError(
                f"변환된 Dobot {axis.upper()} 좌표({val:.4f}m)가 안전 범위 [{low:.3f}m, {high:.3f}m]를 벗어났습니다."
            )


def pose_m_to_dobot_mm(dobot_pose: Pose3D) -> dict[str, float]:
    """
    표준 좌표(m, rad)를 Dobot Magician 드라이버에서 주로 쓰는 단위(mm, deg)로 변환합니다.
    (PDF 10페이지: 공통 좌표 계약은 m/rad, 장비별 단위 변환은 드라이버 계층에서 처리)
    """
    return {
        "x_mm": round(dobot_pose.x * 1000.0, 2),
        "y_mm": round(dobot_pose.y * 1000.0, 2),
        "z_mm": round(dobot_pose.z * 1000.0, 2),
        "r_deg": round(math.degrees(dobot_pose.yaw), 2),
    }
