# ./src/core/robot.py
"""Module Robot, cảm biến LiDAR phạm vi 1 ô và stub lưu đường đi slamMap."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

if __package__:
    from .helper import wrap_angle
else:
    from helper import wrap_angle


# =============================================================================
# INTERFACES CỦA robot.py
# -----------------------------------------------------------------------------
# 1. Dataclass LidarReading:
#    - cell: tuple[int, int]
#    - is_blocked: bool
#    - range_dist: float
#    - bearing: float
#
# 2. Dataclass SlamMapBuffer:
#    - grid: list[list[str]]
#    - path: list[tuple[int, int]]
#    - path_color: str
#    - path_width_px: int
#    - cell_centered: bool
#    [Public]
#    - save_path() -> None                                     [stub comment]
#
# 3. Class Robot:
#    [Public]
#    - __init__(start_pos, direction)
#    - rotate_right() -> tuple[int, int]
#    - peek_front() -> tuple[int, int]
#    - get_lidar_cells() -> list[tuple[int, int]]
#    - move_forward() -> tuple[int, int]
#    - scan_lidar(grid_map: Any) -> list[LidarReading]
#    [Private]
#    - _is_cell_blocked(grid_map: Any, row: int, col: int) -> bool
#    - _compute_polar(target_row: int, target_col: int) -> tuple[float, float]
# =============================================================================


# Hệ trục (row, col), 0-indexed: row tăng xuống dưới, col tăng sang phải.
DEFAULT_START_POS: tuple[int, int] = (0, 0)

# Quy ước vector hướng (dr, dc):
#   (0, 1)  -> phải  (Đông, mặc định)
#   (1, 0)  -> xuống (Nam)
#   (0, -1) -> trái  (Tây)
#   (-1, 0) -> lên   (Bắc)
# Xoay phải 90 độ: (dr, dc) -> (dc, -dr)
DEFAULT_DIRECTION: tuple[int, int] = (0, 1)

# Quy cách lưu/vẽ đường đi trên slamMap (stub cho module lưu sau này).
SLAM_MAP_PATH_COLOR: str = "#0000FF"  # màu xanh nước biển
SLAM_MAP_PATH_WIDTH_PX: int = 3  # rộng 3 px
SLAM_MAP_CELL_CENTERED: bool = True  # đi theo tâm các cells


@dataclass
class LidarReading:
    """Kết quả quét một ô từ LiDAR phạm vi 1 ô quanh ô mục tiêu."""

    cell: tuple[int, int]
    is_blocked: bool
    range_dist: float
    bearing: float  # góc tương đối so với hướng hiện tại của robot


@dataclass
class SlamMapBuffer:
    """Bộ đệm slamMap lưu lưới trạng thái và đường đi (sẽ viết lưu file sau)."""

    grid: list[list[str]]
    path: list[tuple[int, int]] = field(default_factory=list)
    path_color: str = SLAM_MAP_PATH_COLOR
    path_width_px: int = SLAM_MAP_PATH_WIDTH_PX
    cell_centered: bool = SLAM_MAP_CELL_CENTERED

    def save_path(self) -> None:
        # TODO (module lưu slamMap sẽ viết sau):
        # Lưu self.path lên slamMap theo quy cách:
        #   - màu: self.path_color ("#0000FF" - xanh nước biển)
        #   - độ rộng nét: self.path_width_px (3 px)
        #   - tọa độ: đi theo tâm từng cell trong self.path (self.cell_centered = True)
        pass


class Robot:
    """Robot di chuyển 1 ô/lượt theo vector hướng (dr, dc), xoay phải khi gặp cản."""

    def __init__(
        self,
        start_pos: tuple[int, int] = DEFAULT_START_POS,
        direction: tuple[int, int] = DEFAULT_DIRECTION,
    ) -> None:
        # start_pos: mặc định (0, 0) (0-indexed).
        # direction: vector (dr, dc), mặc định (0, 1) -> sang phải (Đông).
        #   Các hướng hợp lệ: (0, 1) phải, (1, 0) xuống, (0, -1) trái, (-1, 0) lên.
        self.pos: tuple[int, int] = start_pos
        self.direction: tuple[int, int] = direction

    def rotate_right(self) -> tuple[int, int]:
        """Xoay trục sang phải 90 độ theo hướng hiện tại: (dr, dc) -> (dc, -dr)."""
        dr, dc = self.direction
        self.direction = (dc, -dr)
        return self.direction

    def peek_front(self) -> tuple[int, int]:
        """Trả về tọa độ ô mục tiêu ngay trước mặt robot."""
        return (self.pos[0] + self.direction[0], self.pos[1] + self.direction[1])

    def get_lidar_cells(self) -> list[tuple[int, int]]:
        """Trả về ô mục tiêu trước mặt và 3 ô lân cận còn lại (trừ ô hiện tại).

        Ví dụ hướng sang phải (0, 1):
                 |o|
            |R|target|o|
                 |o|
        """
        target_r, target_c = self.peek_front()
        cur_r, cur_c = self.pos
        neighbors = [
            (target_r - 1, target_c),
            (target_r + 1, target_c),
            (target_r, target_c - 1),
            (target_r, target_c + 1),
        ]
        return [(target_r, target_c)] + [
            cell for cell in neighbors if cell != (cur_r, cur_c)
        ]

    def move_forward(self) -> tuple[int, int]:
        """Tiến 1 ô theo hướng hiện tại và trả về tọa độ mới."""
        self.pos = self.peek_front()
        return self.pos

    def scan_lidar(self, grid_map: Any) -> list[LidarReading]:
        """Quét ô mục tiêu + 3 ô lân cận quanh nó bằng LiDAR."""
        readings: list[LidarReading] = []
        for row, col in self.get_lidar_cells():
            blocked = self._is_cell_blocked(grid_map, row, col)
            dist, bearing = self._compute_polar(row, col)
            readings.append(
                LidarReading(
                    cell=(row, col),
                    is_blocked=blocked,
                    range_dist=dist,
                    bearing=bearing,
                )
            )
        return readings

    def _is_cell_blocked(self, grid_map: Any, row: int, col: int) -> bool:
        if row < 0 or col < 0 or row >= grid_map.rows or col >= grid_map.cols:
            return True
        return bool(grid_map.is_boundary(row, col) or grid_map.is_obstacle(row, col))

    def _compute_polar(self, target_row: int, target_col: int) -> tuple[float, float]:
        dr = target_row - self.pos[0]
        dc = target_col - self.pos[1]
        dist = math.hypot(dr, dc)
        heading = math.atan2(self.direction[0], self.direction[1])
        bearing = wrap_angle(math.atan2(dr, dc) - heading)
        return dist, bearing


if __name__ == "__main__":

    class _DummyMap:
        def __init__(self, rows: int, cols: int) -> None:
            self.rows = rows
            self.cols = cols
            self._obstacles = {(0, 2), (1, 1)}

        def is_boundary(self, row: int, col: int) -> bool:
            return row < 0 or col < 0 or row >= self.rows or col >= self.cols

        def is_obstacle(self, row: int, col: int) -> bool:
            return (row, col) in self._obstacles

    bot = Robot()
    print("Start:", bot.pos, "Dir:", bot.direction)
    print("LiDAR cells:", bot.get_lidar_cells())
    for rd in bot.scan_lidar(_DummyMap(4, 4)):
        print(" ", rd)
    print("Rotate right ->", bot.rotate_right())
    print("Move forward ->", bot.move_forward())
