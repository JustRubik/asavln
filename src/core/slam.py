# ./src/core/Slam.py
# """Module FastSLAM 1.0 (pure Python, tương thích PySide6 qua vòng lặp / QTimer).
#
# Luồng chạy tuần tự:
#     1. MainWindow gọi Map.generate() (và Map.set_obstacle(...) bên trong quá trình sinh map).
#     2. Sau khi map hoàn tất, khởi tạo FastSlam1(grid_map, ...).
#     3. Renderer / MainWindow gọi slam.step() mỗi RELOAD_TIME_MS (ví dụ bằng QTimer).
# """

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Any, Protocol

# =============================================================================
# INTERFACES & DANH MỤC METHOD (ĐƯỢC GOM TẠI ĐẦU FILE)
# -----------------------------------------------------------------------------
# 1. External Interface từ ./src/core/Map.py (MapProtocol):
#    - rows: int
#    - cols: int
#    - generate() -> Any                        [sinh map; set_obstacle chỉ chạy ở đây]
#    - is_boundary(row: int, col: int) -> bool
#    - is_obstacle(row: int, col: int) -> bool
#    - set_obstacle(row: int, col: int, value: bool = True) -> None
#      (Slam.py KHÔNG gọi set_obstacle; chỉ đọc map đã load xong.)
#
# 2. Interface / Stub lưu đường đi slamMap (sẽ viết module riêng sau):
#    - SlamMapBuffer.save_path() -> None
#    - FastSlam1.save_path_to_slam_map() -> None
#    - Quy cách nét vẽ: màu xanh nước biển "#0000FF", rộng 3 px, đi theo tâm các cells.
#
# 3. Module-level math helpers (internal):
#    - _wrap_angle(angle: float) -> float
#    - _identity2() -> list[list[float]]
#    - _mat2_transpose(m) -> list[list[float]]
#    - _mat2_add(a, b) -> list[list[float]]
#    - _mat2_sub(a, b) -> list[list[float]]
#    - _mat2_mul(a, b) -> list[list[float]]
#    - _mat2_det(m) -> float
#    - _mat2_inv(m) -> list[list[float]] | None
#
# 4. Dataclasses:
#    - Landmark(mean, cov)
#    - Particle(r, c, theta, weight, landmarks, next_landmark_id)
#    - LidarReading(cell, is_blocked, range_dist, bearing)
#    - SlamMapBuffer(grid, path, path_color, path_width_px, cell_centered)
#        * save_path() -> None                                     [public stub]
#
# 5. Class Robot:
#    [Public]
#    - __init__(start_pos, direction)
#    - rotate_right() -> tuple[int, int]
#    - peek_front() -> tuple[int, int]
#    - get_lidar_cells() -> list[tuple[int, int]]
#    - move_forward() -> tuple[int, int]
#    - scan_lidar(grid_map: MapProtocol) -> list[LidarReading]
#    [Private]
#    - _is_cell_blocked(grid_map: MapProtocol, row: int, col: int) -> bool
#    - _compute_polar(target_row: int, target_col: int) -> tuple[float, float]
#
# 6. Class FastSlam1:
#    [Public]
#    - __init__(grid_map, num_particles, start_pos, direction, reload_time_ms,
#               motion_noise_trans, motion_noise_rot,
#               lidar_range_noise, lidar_bearing_noise, goal_pos)
#    - step() -> dict[str, Any]
#    - run(max_steps: int | None = None) -> dict[str, Any]
#    - get_best_particle() -> Particle
#    - get_state() -> dict[str, Any]
#    - save_path_to_slam_map() -> None                         [stub comment]
#    [Private]
#    - _init_particles() -> list[Particle]
#    - _motion_rotation_update(delta_rot: float) -> None
#    - _motion_translation_update(delta_trans: float) -> None
#    - _measurement_update(readings: list[LidarReading]) -> None
#    - _associate_landmark(particle, z_range, z_bearing) -> int | None
#    - _init_landmark(particle, z_range, z_bearing) -> None
#    - _update_landmark_ekf(particle, landmark_id, z_range, z_bearing) -> float
#    - _normalize_weights() -> None
#    - _effective_sample_size() -> float
#    - _resample_particles() -> None
#    - _clone_particle(particle: Particle) -> Particle
#    - _update_slam_grid(readings: list[LidarReading]) -> None
#    - _mark_dead_end_if_needed() -> bool
#    - _choose_next_direction() -> tuple[int, int] | None
#    - _is_grid_blocked(row: int, col: int, include_dead_ends: bool = True) -> bool
#    - _in_bounds(row: int, col: int) -> bool
#    - _count_passable_cells() -> int
# =============================================================================


class MapProtocol(Protocol):
    """Contract tương thích với module Map.py (không cần kế thừa)."""

    rows: int
    cols: int

    def generate(self) -> Any: ...
    def is_boundary(self, row: int, col: int) -> bool: ...
    def is_obstacle(self, row: int, col: int) -> bool: ...
    def set_obstacle(self, row: int, col: int, value: bool = True) -> None: ...


# =============================================================================
# CẤU HÌNH MẶC ĐỊNH (DỄ CHỈNH KHI DEBUG / BENCHMARK)
# =============================================================================

# reload time: khoảng thời gian giữa mỗi lượt di chuyển của robot (đơn vị: ms).
# Gợi ý truyền vào QTimer.setInterval(RELOAD_TIME_MS) ở mainWindow.py / renderer.py.
RELOAD_TIME_MS: int = 500  # reload time (500 ms; khoảng đã chọn: 500 - 750 ms)

# Hệ trục (row, col), 0-indexed: row tăng xuống dưới, col tăng sang phải.
DEFAULT_START_POS: tuple[int, int] = (0, 0)

# Quy ước vector hướng (dr, dc):
#   (0, 1)  -> phải  (Đông, mặc định)
#   (1, 0)  -> xuống (Nam)
#   (0, -1) -> trái  (Tây)
#   (-1, 0) -> lên   (Bắc)
# Xoay phải 90 độ: (dr, dc) -> (dc, -dr)
DEFAULT_DIRECTION: tuple[int, int] = (0, 1)

# FastSLAM 1.0:
# Mặc định N = 20 cho nhẹ; có thể tăng lên 100 khi test map khó / không ngẫu nhiên.
DEFAULT_NUM_PARTICLES: int = 20

# Nhiễu mặc định = 0.0 (đặt > 0.0 khi debug để kích hoạt đầy đủ EKF & resampling).
DEFAULT_MOTION_NOISE_TRANS: float = 0.0  # độ lệch chuẩn quãng đường (cell)
DEFAULT_MOTION_NOISE_ROT: float = 0.0  # độ lệch chuẩn góc quay (rad)
DEFAULT_LIDAR_RANGE_NOISE: float = 0.0  # độ lệch chuẩn khoảng cách LiDAR (cell)
DEFAULT_LIDAR_BEARING_NOISE: float = 0.0  # độ lệch chuẩn góc đo LiDAR (rad)

# Ngưỡng liên kết dữ liệu landmark (nhỏ hơn khoảng cách giữa 2 ô kề nhau = 1.0).
DEFAULT_ASSOCIATION_THRESHOLD: float = 0.5

# Quy cách lưu/vẽ đường đi trên slamMap (stub cho module lưu sau này).
SLAM_MAP_PATH_COLOR: str = "#0000FF"  # màu xanh nước biển
SLAM_MAP_PATH_WIDTH_PX: int = 3  # rộng 3 px
SLAM_MAP_CELL_CENTERED: bool = True  # đi theo tâm các cells

# Ký hiệu ô trên lưới nội bộ slamMap.
CELL_UNKNOWN: str = "?"
CELL_EMPTY: str = " "
CELL_OBSTACLE: str = "#"
CELL_DEAD_END: str = "x"
CELL_VISITED: str = "."


# =============================================================================
# MATH HELPERS (2x2 PURE PYTHON - KHÔNG CẦN NUMPY)
# =============================================================================


def _wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _identity2() -> list[list[float]]:
    return [[1.0, 0.0], [0.0, 1.0]]


def _mat2_transpose(m: list[list[float]]) -> list[list[float]]:
    return [[m[0][0], m[1][0]], [m[0][1], m[1][1]]]


def _mat2_add(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [a[0][0] + b[0][0], a[0][1] + b[0][1]],
        [a[1][0] + b[1][0], a[1][1] + b[1][1]],
    ]


def _mat2_sub(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [a[0][0] - b[0][0], a[0][1] - b[0][1]],
        [a[1][0] - b[1][0], a[1][1] - b[1][1]],
    ]


def _mat2_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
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


def _mat2_det(m: list[list[float]]) -> float:
    return m[0][0] * m[1][1] - m[0][1] * m[1][0]


def _mat2_inv(m: list[list[float]]) -> list[list[float]] | None:
    det = _mat2_det(m)
    if abs(det) < 1e-12:
        return None
    inv_det = 1.0 / det
    return [
        [m[1][1] * inv_det, -m[0][1] * inv_det],
        [-m[1][0] * inv_det, m[0][0] * inv_det],
    ]


# =============================================================================
# CẤU TRÚC DỮ LIỆU
# =============================================================================


@dataclass
class Landmark:
    """Một landmark (ô vật cản hoặc biên) được EKF ước lượng trong mỗi particle."""

    mean: tuple[float, float]  # (row, col)
    cov: list[list[float]]  # ma trận hiệp phương sai 2x2


@dataclass
class Particle:
    """Một giả thuyết trạng thái robot + tập EKF landmarks (FastSLAM 1.0)."""

    r: float
    c: float
    theta: float  # góc hướng rad: dr = sin(theta), dc = cos(theta)
    weight: float = 1.0
    landmarks: dict[int, Landmark] = field(default_factory=dict)
    next_landmark_id: int = 0


@dataclass
class LidarReading:
    """Kết quả quét một ô từ LiDAR phạm vi 1 ô quanh ô mục tiêu."""

    cell: tuple[int, int]
    is_blocked: bool
    range_dist: float
    bearing: float  # góc tương đối so với hướng hiện tại của robot


@dataclass
class SlamMapBuffer:
    """Bộ đệm slamMap lưu lưới trạng thái và đường đi (sẽ nối module lưu sau)."""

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


# =============================================================================
# CLASS ROBOT
# =============================================================================


class Robot:
    """Robot di chuyển 1 ô/lượt theo vector hướng (dr, dc), xoay phải khi gặp cản."""

    def __init__(
        self,
        start_pos: tuple[int, int] = DEFAULT_START_POS,
        direction: tuple[int, int] = DEFAULT_DIRECTION,
    ) -> None:
        # start_pos: mặc định (0, 0) (0-indexed theo quy ước Python).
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

    def scan_lidar(self, grid_map: MapProtocol) -> list[LidarReading]:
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

    def _is_cell_blocked(self, grid_map: MapProtocol, row: int, col: int) -> bool:
        if row < 0 or col < 0 or row >= grid_map.rows or col >= grid_map.cols:
            return True
        return bool(grid_map.is_boundary(row, col) or grid_map.is_obstacle(row, col))

    def _compute_polar(self, target_row: int, target_col: int) -> tuple[float, float]:
        dr = target_row - self.pos[0]
        dc = target_col - self.pos[1]
        dist = math.hypot(dr, dc)
        heading = math.atan2(self.direction[0], self.direction[1])
        bearing = _wrap_angle(math.atan2(dr, dc) - heading)
        return dist, bearing


# =============================================================================
# CLASS FASTSLAM 1.0
# =============================================================================


class FastSlam1:
    """Bộ giải FastSLAM 1.0 (particle filter cho pose + EKF 2D cho từng landmark).

    Lưu ý:
        - Không kế thừa QObject để tách biệt hoàn toàn logic lõi khỏi PySide6.
        - Dùng self.step() kết hợp QTimer (chu kỳ self.reload_time_ms) khi gắn UI.
    """

    def __init__(
        self,
        grid_map: MapProtocol,
        num_particles: int = DEFAULT_NUM_PARTICLES,
        start_pos: tuple[int, int] = DEFAULT_START_POS,
        direction: tuple[int, int] = DEFAULT_DIRECTION,
        reload_time_ms: int = RELOAD_TIME_MS,  # reload time (ms)
        motion_noise_trans: float = DEFAULT_MOTION_NOISE_TRANS,
        motion_noise_rot: float = DEFAULT_MOTION_NOISE_ROT,
        lidar_range_noise: float = DEFAULT_LIDAR_RANGE_NOISE,
        lidar_bearing_noise: float = DEFAULT_LIDAR_BEARING_NOISE,
        goal_pos: tuple[int, int] | None = None,
    ) -> None:
        self.map: MapProtocol = grid_map
        self.num_particles: int = max(1, num_particles)
        self.reload_time_ms: int = reload_time_ms  # reload time giữa mỗi lượt di chuyển

        # Thông số nhiễu: mặc định 0.0; đổi > 0.0 khi debug EKF / resampling.
        self.motion_noise_trans: float = motion_noise_trans
        self.motion_noise_rot: float = motion_noise_rot
        self.lidar_range_noise: float = lidar_range_noise
        self.lidar_bearing_noise: float = lidar_bearing_noise
        self.association_threshold: float = DEFAULT_ASSOCIATION_THRESHOLD

        # Đích mặc định là (rows - 1, cols - 1) vì map đánh chỉ số từ (0, 0).
        # Nếu map có viền biên bao quanh ngoài cùng, truyền goal_pos=(rows - 2, cols - 2).
        self.goal_pos: tuple[int, int] = (
            goal_pos if goal_pos is not None else (grid_map.rows - 1, grid_map.cols - 1)
        )

        self.rng = random.Random()
        self.robot = Robot(start_pos=start_pos, direction=direction)

        grid = [
            [CELL_UNKNOWN for _ in range(grid_map.cols)] for _ in range(grid_map.rows)
        ]
        self.slam_map = SlamMapBuffer(grid=grid, path=[start_pos])
        if self._in_bounds(start_pos[0], start_pos[1]):
            self.slam_map.grid[start_pos[0]][start_pos[1]] = CELL_VISITED

        self.visited: set[tuple[int, int]] = {start_pos}
        self.dead_ends: list[tuple[int, int]] = []
        self.step_count: int = 0
        self.done: bool = False
        self.status: str = "running"

        self._total_passable_cells: int = self._count_passable_cells()
        self.particles: list[Particle] = self._init_particles()

    # -------------------------------------------------------------------------
    # PUBLIC METHODS
    # -------------------------------------------------------------------------

    def step(self) -> dict[str, Any]:
        """Thực hiện đúng 1 lượt quét LiDAR + cập nhật FastSLAM 1.0 + di chuyển 1 ô."""
        if self.done:
            return self.get_state()

        # 1. Quét LiDAR theo hướng hiện tại và cập nhật FastSLAM 1.0.
        readings = self.robot.scan_lidar(self.map)
        self._update_slam_grid(readings)
        self._measurement_update(readings)

        # 2. Kiểm tra điều kiện dừng (đã tới đích).
        if self.robot.pos == self.goal_pos:
            self.done = True
            self.status = "reached_goal"
            self.save_path_to_slam_map()
            return self.get_state()

        # 3. Nếu 3 hướng quanh ô hiện tại bị cản, đánh dấu ngõ cụt 'x'.
        self._mark_dead_end_if_needed()

        # 4. Tìm hướng đi được bằng cách xoay phải quanh trục (không quay đầu ngay).
        next_dir = self._choose_next_direction()
        if next_dir is None:
            self.done = True
            self.status = "blocked"
            return self.get_state()

        # 5. Di chuyển 1 ô và cập nhật odometry cho particles.
        new_pos = self.robot.move_forward()
        self._motion_translation_update(1.0)
        self.step_count += 1

        self.visited.add(new_pos)
        self.slam_map.path.append(new_pos)
        if (
            self._in_bounds(new_pos[0], new_pos[1])
            and self.slam_map.grid[new_pos[0]][new_pos[1]] != CELL_DEAD_END
        ):
            self.slam_map.grid[new_pos[0]][new_pos[1]] = CELL_VISITED

        # 6. Stub ghi đường đi màu xanh nước biển (3 px) lên slamMap.
        self.save_path_to_slam_map()

        # 7. Kiểm tra đích ngay sau khi đặt chân tới ô đích.
        if self.robot.pos == self.goal_pos:
            self.done = True
            self.status = "reached_goal"

        return self.get_state()

    def run(self, max_steps: int | None = None) -> dict[str, Any]:
        """Chạy liên tục không qua UI (dùng test / benchmark)."""
        limit = (
            max_steps
            if max_steps is not None
            else max(1, self.map.rows * self.map.cols * 8)
        )
        while not self.done and self.step_count < limit:
            self.step()
        if not self.done:
            self.done = True
            self.status = "max_steps_reached"
        return self.get_state()

    def get_best_particle(self) -> Particle:
        """Trả về particle có trọng số lớn nhất."""
        return max(self.particles, key=lambda p: p.weight)

    def get_state(self) -> dict[str, Any]:
        """Xuất snapshot trạng thái cho renderer.py / mainWindow.py (PySide6)."""
        best = self.get_best_particle()
        rate = (
            len(self.visited) / self._total_passable_cells
            if self._total_passable_cells > 0
            else 0.0
        )
        return {
            "pos": self.robot.pos,
            "direction": self.robot.direction,
            "goal_pos": self.goal_pos,
            "step_count": self.step_count,
            "done": self.done,
            "status": self.status,
            "path": list(self.slam_map.path),
            "path_color": self.slam_map.path_color,
            "path_width_px": self.slam_map.path_width_px,
            "dead_ends": list(self.dead_ends),
            "slam_grid": [row[:] for row in self.slam_map.grid],
            "visited_count": len(self.visited),
            "passable_count": self._total_passable_cells,
            "coverage_rate": rate,
            "best_particle_pose": (best.r, best.c, best.theta),
            "landmark_count": len(best.landmarks),
            "reload_time_ms": self.reload_time_ms,
        }

    def save_path_to_slam_map(self) -> None:
        """Hook stub lưu đường đi của robot vào slamMap (sẽ triển khai module sau)."""
        self.slam_map.save_path()

    # -------------------------------------------------------------------------
    # PRIVATE METHODS: FASTSLAM 1.0
    # -------------------------------------------------------------------------

    def _init_particles(self) -> list[Particle]:
        start_r, start_c = self.robot.pos
        start_theta = math.atan2(self.robot.direction[0], self.robot.direction[1])
        init_weight = 1.0 / self.num_particles
        return [
            Particle(
                r=float(start_r),
                c=float(start_c),
                theta=start_theta,
                weight=init_weight,
            )
            for _ in range(self.num_particles)
        ]

    def _motion_rotation_update(self, delta_rot: float) -> None:
        for p in self.particles:
            rot_noise = (
                self.rng.gauss(0.0, self.motion_noise_rot)
                if self.motion_noise_rot > 0.0
                else 0.0
            )
            p.theta = _wrap_angle(p.theta + delta_rot + rot_noise)

    def _motion_translation_update(self, delta_trans: float) -> None:
        for p in self.particles:
            trans_noise = (
                self.rng.gauss(0.0, self.motion_noise_trans)
                if self.motion_noise_trans > 0.0
                else 0.0
            )
            dist = delta_trans + trans_noise
            p.r += dist * math.sin(p.theta)
            p.c += dist * math.cos(p.theta)

    def _measurement_update(self, readings: list[LidarReading]) -> None:
        # Chỉ vật cản và biên là landmark trong FastSLAM 1.0.
        obstacle_readings = [rd for rd in readings if rd.is_blocked]
        if not obstacle_readings:
            return

        for rd in obstacle_readings:
            r_noise = (
                self.rng.gauss(0.0, self.lidar_range_noise)
                if self.lidar_range_noise > 0.0
                else 0.0
            )
            b_noise = (
                self.rng.gauss(0.0, self.lidar_bearing_noise)
                if self.lidar_bearing_noise > 0.0
                else 0.0
            )
            z_range = max(1e-6, rd.range_dist + r_noise)
            z_bearing = _wrap_angle(rd.bearing + b_noise)

            for p in self.particles:
                lm_id = self._associate_landmark(p, z_range, z_bearing)
                if lm_id is None:
                    self._init_landmark(p, z_range, z_bearing)
                    # Trọng số mặc định cho landmark mới theo FastSLAM 1.0.
                    p.weight *= 1.0
                else:
                    likelihood = self._update_landmark_ekf(p, lm_id, z_range, z_bearing)
                    p.weight *= likelihood

            self._normalize_weights()
            if self._effective_sample_size() < self.num_particles / 2.0:
                self._resample_particles()

    def _associate_landmark(
        self, particle: Particle, z_range: float, z_bearing: float
    ) -> int | None:
        global_angle = particle.theta + z_bearing
        est_r = particle.r + z_range * math.sin(global_angle)
        est_c = particle.c + z_range * math.cos(global_angle)

        best_id: int | None = None
        best_dist = self.association_threshold
        for lm_id, lm in particle.landmarks.items():
            dist = math.hypot(est_r - lm.mean[0], est_c - lm.mean[1])
            if dist < best_dist:
                best_dist = dist
                best_id = lm_id
        return best_id

    def _init_landmark(
        self, particle: Particle, z_range: float, z_bearing: float
    ) -> None:
        global_angle = particle.theta + z_bearing
        mu_r = particle.r + z_range * math.sin(global_angle)
        mu_c = particle.c + z_range * math.cos(global_angle)

        if self.lidar_range_noise == 0.0 and self.lidar_bearing_noise == 0.0:
            cov = [[0.0, 0.0], [0.0, 0.0]]
        else:
            dx_r = mu_r - particle.r
            dx_c = mu_c - particle.c
            q = max(1e-12, dx_r * dx_r + dx_c * dx_c)
            d = math.sqrt(q)
            h = [
                [dx_r / d, dx_c / d],
                [dx_c / q, -dx_r / q],
            ]
            h_inv = _mat2_inv(h)
            q_noise = [
                [self.lidar_range_noise**2, 0.0],
                [0.0, self.lidar_bearing_noise**2],
            ]
            if h_inv is None:
                cov = q_noise
            else:
                cov = _mat2_mul(_mat2_mul(h_inv, q_noise), _mat2_transpose(h_inv))

        lm_id = particle.next_landmark_id
        particle.next_landmark_id += 1
        particle.landmarks[lm_id] = Landmark(mean=(mu_r, mu_c), cov=cov)

    def _update_landmark_ekf(
        self,
        particle: Particle,
        landmark_id: int,
        z_range: float,
        z_bearing: float,
    ) -> float:
        lm = particle.landmarks[landmark_id]
        dx_r = lm.mean[0] - particle.r
        dx_c = lm.mean[1] - particle.c
        q = dx_r * dx_r + dx_c * dx_c
        if q < 1e-12:
            return 1e-9

        pred_range = math.sqrt(q)
        pred_bearing = _wrap_angle(math.atan2(dx_r, dx_c) - particle.theta)
        v_r = z_range - pred_range
        v_b = _wrap_angle(z_bearing - pred_bearing)

        # Khi nhiễu = 0: bỏ qua nghịch đảo ma trận Q=0, vẫn kiểm tra khớp đo lường.
        if self.lidar_range_noise == 0.0 and self.lidar_bearing_noise == 0.0:
            return 1.0 if (abs(v_r) < 1e-6 and abs(v_b) < 1e-6) else 1e-9

        h = [
            [dx_r / pred_range, dx_c / pred_range],
            [dx_c / q, -dx_r / q],
        ]
        ht = _mat2_transpose(h)
        q_noise = [
            [self.lidar_range_noise**2, 0.0],
            [0.0, self.lidar_bearing_noise**2],
        ]

        # S = H * Sigma * H^T + Q
        s = _mat2_add(_mat2_mul(_mat2_mul(h, lm.cov), ht), q_noise)
        det_s = _mat2_det(s)
        s_inv = _mat2_inv(s)
        if s_inv is None or det_s <= 1e-12:
            return 1.0 if (abs(v_r) < 0.25 and abs(v_b) < 0.25) else 1e-9

        # Kalman gain K = Sigma * H^T * S^-1
        k = _mat2_mul(_mat2_mul(lm.cov, ht), s_inv)

        # Cập nhật mean: mu' = mu + K * v
        new_r = lm.mean[0] + k[0][0] * v_r + k[0][1] * v_b
        new_c = lm.mean[1] + k[1][0] * v_r + k[1][1] * v_b
        lm.mean = (new_r, new_c)

        # Cập nhật covariance: Sigma' = (I - K * H) * Sigma
        i_minus_kh = _mat2_sub(_identity2(), _mat2_mul(k, h))
        new_cov = _mat2_mul(i_minus_kh, lm.cov)
        sym_off = 0.5 * (new_cov[0][1] + new_cov[1][0])
        lm.cov = [[new_cov[0][0], sym_off], [sym_off, new_cov[1][1]]]

        # Tính trọng số Gaussian từ innovation: N(v; 0, S)
        maha_sq = v_r * (s_inv[0][0] * v_r + s_inv[0][1] * v_b) + v_b * (
            s_inv[1][0] * v_r + s_inv[1][1] * v_b
        )
        exponent = max(-500.0, -0.5 * maha_sq)
        norm = 1.0 / (2.0 * math.pi * math.sqrt(det_s))
        return max(1e-12, norm * math.exp(exponent))

    def _normalize_weights(self) -> None:
        total = sum(p.weight for p in self.particles)
        if total <= 0.0:
            uniform = 1.0 / self.num_particles
            for p in self.particles:
                p.weight = uniform
            return
        for p in self.particles:
            p.weight /= total

    def _effective_sample_size(self) -> float:
        denom = sum(p.weight * p.weight for p in self.particles)
        if denom <= 0.0:
            return 0.0
        return 1.0 / denom

    def _resample_particles(self) -> None:
        """Low-variance systematic resampling (Thrun, Burgard, Fox)."""
        n = self.num_particles
        new_particles: list[Particle] = []
        r = self.rng.uniform(0.0, 1.0 / n)
        c = self.particles[0].weight
        idx = 0

        for m in range(n):
            u = r + m / n
            while u > c and idx < n - 1:
                idx += 1
                c += self.particles[idx].weight
            clone = self._clone_particle(self.particles[idx])
            clone.weight = 1.0 / n
            new_particles.append(clone)

        self.particles = new_particles

    def _clone_particle(self, particle: Particle) -> Particle:
        cloned_landmarks = {
            lm_id: Landmark(
                mean=lm.mean,
                cov=[[lm.cov[0][0], lm.cov[0][1]], [lm.cov[1][0], lm.cov[1][1]]],
            )
            for lm_id, lm in particle.landmarks.items()
        }
        return Particle(
            r=particle.r,
            c=particle.c,
            theta=particle.theta,
            weight=particle.weight,
            landmarks=cloned_landmarks,
            next_landmark_id=particle.next_landmark_id,
        )

    # -------------------------------------------------------------------------
    # PRIVATE METHODS: SLAM MAP, NGÕ CỤT & ĐIỀU HƯỚNG ROBOT
    # -------------------------------------------------------------------------

    def _update_slam_grid(self, readings: list[LidarReading]) -> None:
        for rd in readings:
            r, c = rd.cell
            if not self._in_bounds(r, c):
                continue
            if rd.is_blocked:
                self.slam_map.grid[r][c] = CELL_OBSTACLE
            elif self.slam_map.grid[r][c] == CELL_UNKNOWN:
                self.slam_map.grid[r][c] = CELL_EMPTY

    def _mark_dead_end_if_needed(self) -> bool:
        """Nếu >= 3 hướng kề quanh ô hiện tại bị cản / là ngõ cụt, đánh dấu 'x'."""
        cur_r, cur_c = self.robot.pos
        neighbors = [
            (cur_r - 1, cur_c),
            (cur_r + 1, cur_c),
            (cur_r, cur_c - 1),
            (cur_r, cur_c + 1),
        ]
        blocked_count = sum(
            1
            for r, c in neighbors
            if self._is_grid_blocked(r, c, include_dead_ends=True)
        )
        if blocked_count >= 3:
            self.slam_map.grid[cur_r][cur_c] = CELL_DEAD_END
            if self.robot.pos not in self.dead_ends:
                self.dead_ends.append(self.robot.pos)
            return True
        return False

    def _choose_next_direction(self) -> tuple[int, int] | None:
        """Ưu tiên đi thẳng; nếu gặp cản thì xoay phải đến khi tìm được ô trống."""
        # Lượt 1: tránh vật cản, biên và ô ngõ cụt 'x'.
        for attempt in range(4):
            front_r, front_c = self.robot.peek_front()
            if not self._is_grid_blocked(front_r, front_c, include_dead_ends=True):
                return self.robot.direction
            self.robot.rotate_right()
            self._motion_rotation_update(math.pi / 2.0)
            if attempt < 3:
                readings = self.robot.scan_lidar(self.map)
                self._update_slam_grid(readings)
                self._measurement_update(readings)

        # Lượt 2 (fallback): nếu bị bao quanh bởi 'x', cho phép đi qua ô trống vật lý để thoát.
        for _ in range(4):
            front_r, front_c = self.robot.peek_front()
            if not self._is_grid_blocked(front_r, front_c, include_dead_ends=False):
                return self.robot.direction
            self.robot.rotate_right()
            self._motion_rotation_update(math.pi / 2.0)

        return None

    def _is_grid_blocked(
        self, row: int, col: int, include_dead_ends: bool = True
    ) -> bool:
        if not self._in_bounds(row, col):
            return True
        if self.map.is_boundary(row, col) or self.map.is_obstacle(row, col):
            return True
        if include_dead_ends and self.slam_map.grid[row][col] == CELL_DEAD_END:
            return True
        return False

    def _in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.map.rows and 0 <= col < self.map.cols

    def _count_passable_cells(self) -> int:
        count = 0
        for r in range(self.map.rows):
            for c in range(self.map.cols):
                if not self.map.is_boundary(r, c) and not self.map.is_obstacle(r, c):
                    count += 1
        return count


# =============================================================================
# DEBUG NHANH (CHẠY TRỰC TIẾP: python3 ./src/core/Slam.py)
# =============================================================================

if __name__ == "__main__":

    class _DummyMap:
        """Map giả lập đúng contract Map.py để test nhanh module Slam.py."""

        def __init__(self, rows: int, cols: int) -> None:
            self.rows = rows
            self.cols = cols
            self._obstacles: set[tuple[int, int]] = set()

        def generate(self) -> None:
            # Có sẵn ngõ cụt tại (0, 3) và (3, 0), đường thông từ (0, 0) -> (4, 4).
            self._obstacles = {
                (0, 4),
                (1, 0),
                (1, 2),
                (1, 3),
                (1, 4),
                (2, 0),
                (2, 2),
                (2, 3),
                (2, 4),
                (4, 0),
                (4, 1),
                (4, 2),
                (4, 3),
            }

        def is_boundary(self, row: int, col: int) -> bool:
            return row < 0 or col < 0 or row >= self.rows or col >= self.cols

        def is_obstacle(self, row: int, col: int) -> bool:
            return (row, col) in self._obstacles

        def set_obstacle(self, row: int, col: int, value: bool = True) -> None:
            if value:
                self._obstacles.add((row, col))
            else:
                self._obstacles.discard((row, col))

    demo_map = _DummyMap(rows=5, cols=5)
    demo_map.generate()

    slam = FastSlam1(
        grid_map=demo_map,
        num_particles=DEFAULT_NUM_PARTICLES,
        start_pos=DEFAULT_START_POS,
        direction=DEFAULT_DIRECTION,
        reload_time_ms=RELOAD_TIME_MS,
    )
    result = slam.run()

    print(f"Status        : {result['status']}")
    print(f"Steps         : {result['step_count']}")
    print(f"Final pos     : {result['pos']} / Goal: {result['goal_pos']}")
    print(f"Dead ends (x) : {result['dead_ends']}")
    print(f"Landmarks     : {result['landmark_count']}")
    print(f"Best pose     : {result['best_particle_pose']}")
    print(
        f"Coverage rate : {result['coverage_rate']:.2%} "
        f"({result['visited_count']}/{result['passable_count']})"
    )
    print(f"Path          : {result['path']}")
    print("SLAM Grid:")
    for row in result["slam_grid"]:
        print(" ".join(row))
