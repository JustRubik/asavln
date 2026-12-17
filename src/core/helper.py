# ./src/core/helper.py
"""Tập hợp hàm toán học thuần Python dùng chung cho robot.py và slam.py.

Vấn đề file này giải quyết:
    - Chuẩn hóa góc hướng về đoạn [-pi, pi] khi tính bearing LiDAR và cập nhật
      góc quay odometry trong FastSLAM 1.0.
    - Cung cấp các phép toán ma trận 2x2 tối thiểu cho bộ lọc EKF (cập nhật
      landmark covariance, Kalman gain, innovation covariance S và nghịch đảo S)
      mà không cần cài thêm thư viện ngoài như NumPy.
    - Tách phần tính toán dùng chung ra khỏi logic cảm biến và thuật toán SLAM
      để tránh lặp code và dễ kiểm thử độc lập.
"""

from __future__ import annotations

import math

# =============================================================================
# INTERFACES CỦA helper.py
# -----------------------------------------------------------------------------
# [Public]
# - wrap_angle(angle: float) -> float
# - identity2() -> list[list[float]]
# - mat2_transpose(m: list[list[float]]) -> list[list[float]]
# - mat2_add(a: list[list[float]], b: list[list[float]]) -> list[list[float]]
# - mat2_sub(a: list[list[float]], b: list[list[float]]) -> list[list[float]]
# - mat2_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]
# - mat2_det(m: list[list[float]]) -> float
# - mat2_inv(m: list[list[float]]) -> list[list[float]] | None
# =============================================================================


def wrap_angle(angle: float) -> float:
    """Đưa góc (rad) về khoảng [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def identity2() -> list[list[float]]:
    """Trả về ma trận đơn vị 2x2."""
    return [[1.0, 0.0], [0.0, 1.0]]


def mat2_transpose(m: list[list[float]]) -> list[list[float]]:
    """Chuyển vị ma trận 2x2."""
    return [[m[0][0], m[1][0]], [m[0][1], m[1][1]]]


def mat2_add(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    """Cộng hai ma trận 2x2."""
    return [
        [a[0][0] + b[0][0], a[0][1] + b[0][1]],
        [a[1][0] + b[1][0], a[1][1] + b[1][1]],
    ]


def mat2_sub(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    """Trừ hai ma trận 2x2 (a - b)."""
    return [
        [a[0][0] - b[0][0], a[0][1] - b[0][1]],
        [a[1][0] - b[1][0], a[1][1] - b[1][1]],
    ]


def mat2_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    """Nhân hai ma trận 2x2 (a @ b)."""
    return [
        [
            a[0][0] * b[0][0] + a[0][1] * b[1][0],
            a[0][0] * b[0][1] + a[0][1] * b[1][1],
        ],
        [
            a[1][0] * b[0][0] + a[1][1] * b[1][0],
            a[1][0] * b[0][1] + a[1][1] * b[1][1],
        ],
    ]


def mat2_det(m: list[list[float]]) -> float:
    """Tính định thức của ma trận 2x2."""
    return m[0][0] * m[1][1] - m[0][1] * m[1][0]


def mat2_inv(m: list[list[float]]) -> list[list[float]] | None:
    """Nghịch đảo ma trận 2x2; trả về None nếu gần suy biến."""
    det = mat2_det(m)
    if abs(det) < 1e-12:
        return None
    inv_det = 1.0 / det
    return [
        [m[1][1] * inv_det, -m[0][1] * inv_det],
        [-m[1][0] * inv_det, m[0][0] * inv_det],
    ]
