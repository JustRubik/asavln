# ./src/core/robot.py
# Module Robot, cam bien LiDAR pham vi 1 o (bi chan boi vat can) va stub luu slamMap.

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any

from core.helper import wrap_angle


# =============================================================================
# INTERFACES CUA robot.py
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
#    - get_lidar_cells(grid_map: Any | None = None) -> list[tuple[int, int]]
#    - move_forward() -> tuple[int, int]
#    - scan_lidar(grid_map: Any) -> list[LidarReading]
#    [Private]
#    - _is_cell_blocked(grid_map: Any, row: int, col: int) -> bool
#    - _compute_polar(target_row: int, target_col: int) -> tuple[float, float]
# =============================================================================


# He truc (row, col), 0-indexed: row tang xuong duoi, col tang sang phai.
DEFAULT_START_POS: tuple[int, int] = (0, 0)

# Quy uoc vector huong (dr, dc):
#   (0, 1)  -> phai  (Dong, mac dinh)
#   (1, 0)  -> xuong (Nam)
#   (0, -1) -> trai  (Tay)
#   (-1, 0) -> len   (Bac)
# Xoay phai 90 do: (dr, dc) -> (dc, -dr)
DEFAULT_DIRECTION: tuple[int, int] = (0, 1)

# Quy cach luu/ve duong di tren slamMap (stub cho module luu sau nay).
SLAM_MAP_PATH_COLOR: str = "#0000FF"  # mau xanh nuoc bien
SLAM_MAP_PATH_WIDTH_PX: int = 3       # rong 3 px
SLAM_MAP_CELL_CENTERED: bool = True   # di theo tam cac cells


@dataclass
class LidarReading:
    # Ket qua quet mot o tu LiDAR pham vi 1 o quanh o muc tieu.
    cell: tuple[int, int]
    is_blocked: bool
    range_dist: float
    bearing: float  # goc tuong doi so voi huong hien tai cua robot


@dataclass
class SlamMapBuffer:
    # Bo dem slamMap luu luoi trang thai va duong di (se viet luu file sau).
    grid: list[list[str]]
    path: list[tuple[int, int]] = field(default_factory=list)
    path_color: str = SLAM_MAP_PATH_COLOR
    path_width_px: int = SLAM_MAP_PATH_WIDTH_PX
    cell_centered: bool = SLAM_MAP_CELL_CENTERED

    def save_path(self) -> None:
        # TODO (module luu slamMap se viet sau):
        # Luu self.path len slamMap theo quy cach:
        #   - mau: self.path_color ("#0000FF" - xanh nuoc bien)
        #   - do rong net: self.path_width_px (3 px)
        #   - toa do: di theo tam tung cell trong self.path (self.cell_centered = True)
        pass


class Robot:
    # Robot di chuyen 1 o/luot theo vector huong (dr, dc), xoay phai quanh truc.

    def __init__(
        self,
        start_pos: tuple[int, int] = DEFAULT_START_POS,
        direction: tuple[int, int] = DEFAULT_DIRECTION,
    ) -> None:
        self.pos: tuple[int, int] = start_pos
        self.direction: tuple[int, int] = direction

    def rotate_right(self) -> tuple[int, int]:
        # Xoay truc sang phai 90 do theo huong hien tai: (dr, dc) -> (dc, -dr).
        dr, dc = self.direction
        self.direction = (dc, -dr)
        return self.direction

    def peek_front(self) -> tuple[int, int]:
        # Tra ve toa do o muc tieu ngay truoc mat robot.
        return (self.pos[0] + self.direction[0], self.pos[1] + self.direction[1])

    def get_lidar_cells(self, grid_map: Any | None = None) -> list[tuple[int, int]]:
        # Phuong an A: neu o muc tieu truoc mat bi chan (vat can hoac ngoai bien)
        # thi tia LiDAR dung lai, chi tra ve [target].
        # Neu target thong (hoac khong truyen grid_map), tra ve target + 3 o ke con lai.
        target = self.peek_front()
        if grid_map is not None and self._is_cell_blocked(grid_map, target[0], target[1]):
            return [target]

        target_r, target_c = target
        cur_r, cur_c = self.pos
        neighbors = [
            (target_r - 1, target_c),
            (target_r + 1, target_c),
            (target_r, target_c - 1),
            (target_r, target_c + 1),
        ]
        return [target] + [cell for cell in neighbors if cell != (cur_r, cur_c)]

    def move_forward(self) -> tuple[int, int]:
        # Tien 1 o theo huong hien tai va tra ve toa do moi.
        self.pos = self.peek_front()
        return self.pos

    def scan_lidar(self, grid_map: Any) -> list[LidarReading]:
        # Quet theo phuong an A: dung lai tai o target neu target la vat can/ngoai bien.
        readings: list[LidarReading] = []
        for row, col in self.get_lidar_cells(grid_map):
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
        # Chi coi ra ngoai luoi la tuong bien; khong chan grid_map.is_boundary()
        # vi trong map.py cac o vien trong van di duoc neu FREE.
        if row < 0 or col < 0 or row >= grid_map.rows or col >= grid_map.cols:
            return True
        return bool(grid_map.is_obstacle(row, col))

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
            self._obstacles = {(0, 1), (2, 0)}

        def is_boundary(self, row: int, col: int) -> bool:
            return row == 0 or col == 0 or row == self.rows - 1 or col == self.cols - 1

        def is_obstacle(self, row: int, col: int) -> bool:
            return (row, col) in self._obstacles

    dummy = _DummyMap(5, 5)
    bot = Robot()
    print("Huong phai (target bi chan):", bot.get_lidar_cells(dummy))
    bot.rotate_right()
    print("Huong xuong (target trong):", bot.get_lidar_cells(dummy))

