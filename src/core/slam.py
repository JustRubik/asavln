# ./src/core/slam.py
# Module FastSLAM 1.0 (pure Python, tuong thich PySide6 qua QTimer).
#
# Trang thai tung o tren slam_grid (tach ro da quet vs da di qua):
#   - "?" (CELL_UNKNOWN)      : chua quet (chua xac dinh trong hay vat can)
#   - " " (CELL_SCANNED_FREE) : da quet thay trong, nhung chua di qua / chua to
#   - "." (CELL_VISITED)      : da quet va da di qua / da to
#   - "#" (CELL_OBSTACLE)     : da quet thay vat can
#
# Chu ky tai moi o (5 tick = 5 * RELOAD_TIME_MS):
#   - Tick 1: quet LiDAR huong den o hien tai (giu nguyen huong).
#   - Tick 2..4: xoay phai 90 do va quet LiDAR (du 360 do, mui ten khop tia quet).
#   - Tick 5: chon huong di ke tiep tu slam_grid + best_particle_pose theo 2 pha:
#       * Uu tien bam bien trai tren o ke CELL_SCANNED_FREE (" "):
#         Trai -> Thang -> Phai -> Sau.
#       * Pha 1 (PHASE_EXPLORE): neu het o ke " ", BFS toi reachable frontier
#         gan nhat (o di duoc ke it nhat 1 o "?"). Het frontier -> sang Pha 2.
#       * Pha 2 (PHASE_FILL): BFS toi o CELL_SCANNED_FREE (" ") gan nhat con sot.
#       * Dieu kien dung: khong con reachable frontier VA khong con reachable " ".

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
import math
import random
from typing import Any

from core.helper import (
    identity2,
    mat2_add,
    mat2_det,
    mat2_inv,
    mat2_mul,
    mat2_sub,
    mat2_transpose,
    wrap_angle,
)
from core.robot import (
    DEFAULT_DIRECTION,
    DEFAULT_START_POS,
    LidarReading,
    Robot,
    SlamMapBuffer,
)


# =============================================================================
# INTERFACES CUA slam.py
# -----------------------------------------------------------------------------
# 1. Dataclasses:
#    - Landmark(mean, cov)
#    - Particle(r, c, theta, weight, landmarks, next_landmark_id)
#
# 2. Class FastSlam1:
#    [Public]
#    - __init__(grid_map, num_particles, start_pos, direction, reload_time_ms,
#               motion_noise_trans, motion_noise_rot,
#               lidar_range_noise, lidar_bearing_noise)
#    - step() -> dict[str, Any]
#    - run(max_ticks: int | None = None) -> dict[str, Any]
#    - get_best_particle() -> Particle
#    - get_state() -> dict[str, Any]
#    [Private]
#    - _init_particles() -> list[Particle]
#    - _motion_rotation_update(delta_rot: float) -> None
#    - _motion_translation_update(delta_trans: float) -> None
#    - _measurement_update(readings: list[LidarReading]) -> list[tuple[float, float, bool]]
#    - _associate_landmark(particle, z_range, z_bearing) -> int | None
#    - _init_landmark(particle, z_range, z_bearing) -> None
#    - _update_landmark_ekf(particle, landmark_id, z_range, z_bearing) -> float
#    - _normalize_weights() -> None
#    - _effective_sample_size() -> float
#    - _resample_particles() -> None
#    - _clone_particle(particle: Particle) -> Particle
#    - _update_slam_grid(perceived: list[tuple[float, float, bool]]) -> None
#    - _get_estimated_cell() -> tuple[int, int]
#    - _left_wall_dirs(base_dir: tuple[int, int]) -> tuple[tuple[int, int], ...]
#    - _choose_next_direction(cur_pos, base_dir) -> tuple[int, int] | None
#    - _find_bfs_direction(start, base_dir, goal_check) -> tuple[int, int] | None
#    - _find_bfs_direction_to_frontier(start, base_dir) -> tuple[int, int] | None
#    - _find_bfs_direction_to_scanned_free(start, base_dir) -> tuple[int, int] | None
#    - _is_frontier(row: int, col: int) -> bool
#    - _count_cell_states() -> dict[str, int]
#    - _in_bounds(row: int, col: int) -> bool
#    - _count_passable_cells() -> int
# =============================================================================


# =============================================================================
# CAU HINH MAC DINH (CHINH TAI DAY KHI DEBUG / BENCHMARK)
# =============================================================================

# reload time: khoang thoi gian giua moi tick (1 lan xoay quet / 1 lan tien o), don vi ms.
#   - 200 ms/tick -> 1.0 s/o (mac dinh hien tai)
#   - 300 ms/tick -> 1.5 s/o
#   - 500 ms/tick -> 2.5 s/o
RELOAD_TIME_MS: int = 50 # reload time (ms)

# So luong particles: mac dinh N = 20 cho nhe; co the tang len 100 cho map kho.
DEFAULT_NUM_PARTICLES: int = 20

# Nhieu mac dinh = 0.0 (dat > 0.0 khi debug de kich hoat day du EKF & resampling).
DEFAULT_MOTION_NOISE_TRANS: float = 0.0    # do lech chuan quang duong (cell)
DEFAULT_MOTION_NOISE_ROT: float = 0.0      # do lech chuan goc quay (rad)
DEFAULT_LIDAR_RANGE_NOISE: float = 0.0     # do lech chuan khoang cach LiDAR (cell)
DEFAULT_LIDAR_BEARING_NOISE: float = 0.0   # do lech chuan goc do LiDAR (rad)

# Nguong lien ket du lieu landmark (nho hon khoang cach giua 2 o ke nhau = 1.0).
DEFAULT_ASSOCIATION_THRESHOLD: float = 0.5

# So luot quet de xoay du 360 do tai 1 o (4 huong: 0, 90, 180, 270).
FULL_SCAN_STEPS: int = 4

# Ky hieu o tren luoi noi bo slamMap.
CELL_UNKNOWN: str = "?"        # chua quet
CELL_SCANNED_FREE: str = " "   # da quet thay trong, chua di qua
CELL_VISITED: str = "."        # da quet va da di qua / da to
CELL_OBSTACLE: str = "#"       # da quet thay vat can

# Ten cac pha dieu huong.
PHASE_EXPLORE: str = "explore"  # Pha 1: quet het reachable frontier
PHASE_FILL: str = "fill"        # Pha 2: to not cac o CELL_SCANNED_FREE con sot
PHASE_DONE: str = "done"        # Hoan thanh ca 2 pha


# =============================================================================
# CAU TRUC DU LIEU FASTSLAM 1.0
# =============================================================================

@dataclass
class Landmark:
    # Mot landmark (o vat can hoac tuong ngoai bien) duoc EKF uoc luong trong particle.
    mean: tuple[float, float]          # (row, col)
    cov: list[list[float]]             # ma tran hiep phuong sai 2x2


@dataclass
class Particle:
    # Mot gia thuyet trang thai robot + tap EKF landmarks (FastSLAM 1.0).
    r: float
    c: float
    theta: float                       # goc huong rad: dr = sin(theta), dc = cos(theta)
    weight: float = 1.0
    landmarks: dict[int, Landmark] = field(default_factory=dict)
    next_landmark_id: int = 0


# =============================================================================
# CLASS FASTSLAM 1.0
# =============================================================================

class FastSlam1:
    # Bo giai FastSLAM 1.0 (particle filter cho pose + EKF 2D cho tung landmark)
    # ket hop bam bien trai & 2 pha (Explore frontier -> Fill scanned_free).

    def __init__(
        self,
        grid_map: Any,
        num_particles: int = DEFAULT_NUM_PARTICLES,
        start_pos: tuple[int, int] = DEFAULT_START_POS,
        direction: tuple[int, int] = DEFAULT_DIRECTION,
        reload_time_ms: int = RELOAD_TIME_MS,  # reload time (ms)
        motion_noise_trans: float = DEFAULT_MOTION_NOISE_TRANS,
        motion_noise_rot: float = DEFAULT_MOTION_NOISE_ROT,
        lidar_range_noise: float = DEFAULT_LIDAR_RANGE_NOISE,
        lidar_bearing_noise: float = DEFAULT_LIDAR_BEARING_NOISE,
    ) -> None:
        self.map: Any = grid_map
        self.num_particles: int = max(1, num_particles)
        self.reload_time_ms: int = reload_time_ms  # reload time giua moi tick

        # Thong so nhieu: mac dinh 0.0; doi > 0.0 khi debug EKF / resampling.
        self.motion_noise_trans: float = motion_noise_trans
        self.motion_noise_rot: float = motion_noise_rot
        self.lidar_range_noise: float = lidar_range_noise
        self.lidar_bearing_noise: float = lidar_bearing_noise
        self.association_threshold: float = DEFAULT_ASSOCIATION_THRESHOLD

        self.rng = random.Random()
        self.robot = Robot(start_pos=start_pos, direction=direction)

        grid = [
            [CELL_UNKNOWN for _ in range(grid_map.cols)]
            for _ in range(grid_map.rows)
        ]
        self.slam_map = SlamMapBuffer(grid=grid, path=[start_pos])
        if self._in_bounds(start_pos[0], start_pos[1]):
            self.slam_map.grid[start_pos[0]][start_pos[1]] = CELL_VISITED

        # Tap cac o robot da di qua va danh dau bang duong mau xanh nuoc bien.
        self.visited: set[tuple[int, int]] = {start_pos}
        self.last_lidar_cells: list[tuple[int, int]] = []

        # Trang thai chu ky xoay quet 360 do va pha dieu huong hien tai.
        self.scan_steps_done: int = 0
        self._scan_start_direction: tuple[int, int] = direction
        self.phase: str = PHASE_EXPLORE

        self.tick_count: int = 0   # tong so tick (xoay quet + di chuyen)
        self.step_count: int = 0   # tong so o robot da di chuyen
        self.done: bool = False
        self.status: str = "running"

        # Mau so cua CCR: so o trong ban dau cua map.py (khong phai slam_grid).
        self._total_passable_cells: int = self._count_passable_cells()
        self.particles: list[Particle] = self._init_particles()

    # -------------------------------------------------------------------------
    # PUBLIC METHODS
    # -------------------------------------------------------------------------

    def step(self) -> dict[str, Any]:
        # Thuc hien dung 1 tick (1 trong 4 luot quet 360 do, hoac tick thu 5 de di chuyen).
        if self.done:
            return self.get_state()

        self.tick_count += 1

        # Tick 1..4: xoay va quet LiDAR du 360 do quanh o hien tai.
        if self.scan_steps_done < FULL_SCAN_STEPS:
            if self.scan_steps_done == 0:
                self._scan_start_direction = self.robot.direction
            else:
                self.robot.rotate_right()
                self._motion_rotation_update(math.pi / 2.0)

            readings = self.robot.scan_lidar(self.map)
            self.last_lidar_cells = [rd.cell for rd in readings]
            perceived = self._measurement_update(readings)
            self._update_slam_grid(perceived)
            self.scan_steps_done += 1
            return self.get_state()

        # Tick 5: da quet xong 360 do -> chon huong di tiep theo tu slam_grid.
        self.last_lidar_cells = []
        base_dir = self._scan_start_direction
        est_pos = self._get_estimated_cell()
        next_dir = self._choose_next_direction(est_pos, base_dir)

        if next_dir is None:
            self.phase = PHASE_DONE
            self.done = True
            self.status = "completed"
            self.slam_map.save_path()
            return self.get_state()

        # Xoay robot va particles sang huong duoc chon.
        cur_theta = math.atan2(self.robot.direction[0], self.robot.direction[1])
        target_theta = math.atan2(next_dir[0], next_dir[1])
        delta_rot = wrap_angle(target_theta - cur_theta)
        self.robot.direction = next_dir
        self._motion_rotation_update(delta_rot)

        # Bao ve vat ly khi debug nhieu > 0 lam lech pose uoc luong.
        target_r, target_c = self.robot.peek_front()
        if not self._in_bounds(target_r, target_c) or self.map.is_obstacle(target_r, target_c):
            est_r, est_c = est_pos[0] + next_dir[0], est_pos[1] + next_dir[1]
            if self._in_bounds(est_r, est_c) and self.slam_map.grid[est_r][est_c] != CELL_VISITED:
                self.slam_map.grid[est_r][est_c] = CELL_OBSTACLE
            self.scan_steps_done = 0
            return self.get_state()

        # Tien 1 o, cap nhat odometry, path va slam_grid.
        new_pos = self.robot.move_forward()
        self._motion_translation_update(1.0)
        self.step_count += 1

        self.visited.add(new_pos)
        self.slam_map.path.append(new_pos)

        new_est_r, new_est_c = self._get_estimated_cell()
        if self._in_bounds(new_est_r, new_est_c):
            self.slam_map.grid[new_est_r][new_est_c] = CELL_VISITED

        # Stub luu duong di mau xanh nuoc bien (3 px) sang slamMap (trong robot.py).
        self.slam_map.save_path()

        self.scan_steps_done = 0
        self._scan_start_direction = self.robot.direction
        return self.get_state()

    def run(self, max_ticks: int | None = None) -> dict[str, Any]:
        # Chay lien tuc khong qua UI (dung test / benchmark).
        limit = (
            max_ticks
            if max_ticks is not None
            else max(1, self.map.rows * self.map.cols * 40)
        )
        while not self.done and self.tick_count < limit:
            self.step()
        if not self.done:
            self.done = True
            self.status = "max_ticks_reached"
        return self.get_state()

    def get_best_particle(self) -> Particle:
        # Tra ve particle co trong so lon nhat.
        return max(self.particles, key=lambda p: p.weight)

    def get_state(self) -> dict[str, Any]:
        # Xuat snapshot trang thai cho render.py / MainWindow.py (PySide6).
        best = self.get_best_particle()
        # CCR = so o robot da danh dau (duong mau xanh) / so o trong ban dau cua map.py.
        ccr = (
            len(self.visited) / self._total_passable_cells
            if self._total_passable_cells > 0
            else 0.0
        )
        return {
            "pos": self.robot.pos,
            "direction": self.robot.direction,
            "phase": self.phase,
            "step_count": self.step_count,
            "tick_count": self.tick_count,
            "scan_steps_done": self.scan_steps_done,
            "done": self.done,
            "status": self.status,
            "path": list(self.slam_map.path),
            "path_color": self.slam_map.path_color,
            "path_width_px": self.slam_map.path_width_px,
            "lidar_cells": list(self.last_lidar_cells),
            "slam_grid": [row[:] for row in self.slam_map.grid],
            "cell_counts": self._count_cell_states(),
            "visited_count": len(self.visited),
            "passable_count": self._total_passable_cells,
            "ccr": ccr,
            "best_particle_pose": (best.r, best.c, best.theta),
            "landmarks": [lm.mean for lm in best.landmarks.values()],
            "landmark_count": len(best.landmarks),
            "reload_time_ms": self.reload_time_ms,
        }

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
            p.theta = wrap_angle(p.theta + delta_rot + rot_noise)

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

    def _measurement_update(
        self, readings: list[LidarReading]
    ) -> list[tuple[float, float, bool]]:
        # Tra ve danh sach (z_range, z_bearing, is_blocked) da ap dung nhieu cam bien
        # de cap nhat slam_grid theo dung du lieu robot nhan duoc.
        perceived: list[tuple[float, float, bool]] = []
        for rd in readings:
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
            z_bearing = wrap_angle(rd.bearing + b_noise)
            perceived.append((z_range, z_bearing, rd.is_blocked))

            # Chi vat can va tuong ngoai bien la landmark trong FastSLAM 1.0.
            if not rd.is_blocked:
                continue

            for p in self.particles:
                lm_id = self._associate_landmark(p, z_range, z_bearing)
                if lm_id is None:
                    self._init_landmark(p, z_range, z_bearing)
                    p.weight *= 1.0
                else:
                    likelihood = self._update_landmark_ekf(p, lm_id, z_range, z_bearing)
                    p.weight *= likelihood

            self._normalize_weights()
            if self._effective_sample_size() < self.num_particles / 2.0:
                self._resample_particles()

        return perceived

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
            h_inv = mat2_inv(h)
            q_noise = [
                [self.lidar_range_noise ** 2, 0.0],
                [0.0, self.lidar_bearing_noise ** 2],
            ]
            if h_inv is None:
                cov = q_noise
            else:
                cov = mat2_mul(mat2_mul(h_inv, q_noise), mat2_transpose(h_inv))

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
        pred_bearing = wrap_angle(math.atan2(dx_r, dx_c) - particle.theta)
        v_r = z_range - pred_range
        v_b = wrap_angle(z_bearing - pred_bearing)

        # Khi nhieu = 0: bo qua nghich dao ma tran Q=0, van kiem tra khop do luong.
        if self.lidar_range_noise == 0.0 and self.lidar_bearing_noise == 0.0:
            return 1.0 if (abs(v_r) < 1e-6 and abs(v_b) < 1e-6) else 1e-9

        h = [
            [dx_r / pred_range, dx_c / pred_range],
            [dx_c / q, -dx_r / q],
        ]
        ht = mat2_transpose(h)
        q_noise = [
            [self.lidar_range_noise ** 2, 0.0],
            [0.0, self.lidar_bearing_noise ** 2],
        ]

        # S = H * Sigma * H^T + Q
        s = mat2_add(mat2_mul(mat2_mul(h, lm.cov), ht), q_noise)
        det_s = mat2_det(s)
        s_inv = mat2_inv(s)
        if s_inv is None or det_s <= 1e-12:
            return 1.0 if (abs(v_r) < 0.25 and abs(v_b) < 0.25) else 1e-9

        # Kalman gain K = Sigma * H^T * S^-1
        k = mat2_mul(mat2_mul(lm.cov, ht), s_inv)

        # Cap nhat mean: mu' = mu + K * v
        new_r = lm.mean[0] + k[0][0] * v_r + k[0][1] * v_b
        new_c = lm.mean[1] + k[1][0] * v_r + k[1][1] * v_b
        lm.mean = (new_r, new_c)

        # Cap nhat covariance: Sigma' = (I - K * H) * Sigma
        i_minus_kh = mat2_sub(identity2(), mat2_mul(k, h))
        new_cov = mat2_mul(i_minus_kh, lm.cov)
        sym_off = 0.5 * (new_cov[0][1] + new_cov[1][0])
        lm.cov = [[new_cov[0][0], sym_off], [sym_off, new_cov[1][1]]]

        # Trong so Gaussian tu innovation: N(v; 0, S)
        maha_sq = (
            v_r * (s_inv[0][0] * v_r + s_inv[0][1] * v_b)
            + v_b * (s_inv[1][0] * v_r + s_inv[1][1] * v_b)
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
        # Low-variance systematic resampling (Thrun, Burgard, Fox).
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
    # PRIVATE METHODS: SLAM MAP, BAM BIEN TRAI & 2 PHA (EXPLORE -> FILL)
    # -------------------------------------------------------------------------

    def _update_slam_grid(self, perceived: list[tuple[float, float, bool]]) -> None:
        # Chieu ket qua quet theo best_particle_pose len slam_grid.
        best = self.get_best_particle()
        for z_range, z_bearing, is_blocked in perceived:
            global_angle = best.theta + z_bearing
            r = round(best.r + z_range * math.sin(global_angle))
            c = round(best.c + z_range * math.cos(global_angle))
            if not self._in_bounds(r, c):
                continue
            if is_blocked:
                if self.slam_map.grid[r][c] != CELL_VISITED:
                    self.slam_map.grid[r][c] = CELL_OBSTACLE
            elif self.slam_map.grid[r][c] == CELL_UNKNOWN:
                self.slam_map.grid[r][c] = CELL_SCANNED_FREE

    def _get_estimated_cell(self) -> tuple[int, int]:
        best = self.get_best_particle()
        return (round(best.r), round(best.c))

    def _left_wall_dirs(
        self, base_dir: tuple[int, int]
    ) -> tuple[tuple[int, int], ...]:
        # Thu tu uu tien bam bien trai: Trai -> Thang -> Phai -> Sau.
        dr, dc = base_dir
        return (
            (-dc, dr),    # trai
            (dr, dc),     # thang
            (dc, -dr),    # phai
            (-dr, -dc),   # sau
        )

    def _choose_next_direction(
        self, cur_pos: tuple[int, int], base_dir: tuple[int, int]
    ) -> tuple[int, int] | None:
        # Neu dang o Pha 2 nhung lai lo ra frontier moi (vi du khi bat nhieu > 0),
        # quay lai Pha 1 de quet het truoc.
        if (
            self.phase == PHASE_FILL
            and self._find_bfs_direction_to_frontier(cur_pos, base_dir) is not None
        ):
            self.phase = PHASE_EXPLORE

        # 1. Bam bien trai: uu tien o ke da quet trong nhung chua di qua (" ").
        for dr, dc in self._left_wall_dirs(base_dir):
            nr, nc = cur_pos[0] + dr, cur_pos[1] + dc
            if self._in_bounds(nr, nc) and self.slam_map.grid[nr][nc] == CELL_SCANNED_FREE:
                return (dr, dc)

        # 2. Pha 1 (explore): BFS tren slam_grid toi reachable frontier gan nhat.
        if self.phase == PHASE_EXPLORE:
            frontier_dir = self._find_bfs_direction_to_frontier(cur_pos, base_dir)
            if frontier_dir is not None:
                return frontier_dir
            # Het reachable frontier -> chuyen sang Pha 2 (fill).
            self.phase = PHASE_FILL

        # 3. Pha 2 (fill): BFS tren slam_grid toi o CELL_SCANNED_FREE (" ") gan nhat.
        fill_dir = self._find_bfs_direction_to_scanned_free(cur_pos, base_dir)
        if fill_dir is not None:
            return fill_dir

        self.phase = PHASE_DONE
        return None

    def _find_bfs_direction(
        self,
        start: tuple[int, int],
        base_dir: tuple[int, int],
        goal_check: Callable[[int, int], bool],
    ) -> tuple[int, int] | None:
        if not self._in_bounds(start[0], start[1]):
            return None

        priority_dirs = self._left_wall_dirs(base_dir)
        queue: deque[tuple[int, int]] = deque([start])
        first_dir_map: dict[tuple[int, int], tuple[int, int]] = {}
        seen: set[tuple[int, int]] = {start}

        while queue:
            r, c = queue.popleft()
            if (r, c) != start and goal_check(r, c):
                return first_dir_map[(r, c)]

            for dr, dc in priority_dirs:
                nr, nc = r + dr, c + dc
                if not self._in_bounds(nr, nc) or (nr, nc) in seen:
                    continue
                if self.slam_map.grid[nr][nc] not in (CELL_SCANNED_FREE, CELL_VISITED):
                    continue
                seen.add((nr, nc))
                first_dir_map[(nr, nc)] = (
                    (dr, dc) if (r, c) == start else first_dir_map[(r, c)]
                )
                queue.append((nr, nc))

        return None

    def _find_bfs_direction_to_frontier(
        self, start: tuple[int, int], base_dir: tuple[int, int]
    ) -> tuple[int, int] | None:
        return self._find_bfs_direction(start, base_dir, self._is_frontier)

    def _find_bfs_direction_to_scanned_free(
        self, start: tuple[int, int], base_dir: tuple[int, int]
    ) -> tuple[int, int] | None:
        return self._find_bfs_direction(
            start,
            base_dir,
            lambda r, c: self.slam_map.grid[r][c] == CELL_SCANNED_FREE,
        )

    def _is_frontier(self, row: int, col: int) -> bool:
        # Frontier: o da xac dinh di duoc nhung con it nhat 1 o ke la '?' (chua xac dinh).
        if self.slam_map.grid[row][col] not in (CELL_SCANNED_FREE, CELL_VISITED):
            return False
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = row + dr, col + dc
            if self._in_bounds(nr, nc) and self.slam_map.grid[nr][nc] == CELL_UNKNOWN:
                return True
        return False

    def _count_cell_states(self) -> dict[str, int]:
        counts = {
            "unknown": 0,
            "scanned_free": 0,
            "visited": 0,
            "obstacle": 0,
        }
        for row in self.slam_map.grid:
            for cell in row:
                if cell == CELL_UNKNOWN:
                    counts["unknown"] += 1
                elif cell == CELL_SCANNED_FREE:
                    counts["scanned_free"] += 1
                elif cell == CELL_VISITED:
                    counts["visited"] += 1
                elif cell == CELL_OBSTACLE:
                    counts["obstacle"] += 1
        return counts

    def _in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.map.rows and 0 <= col < self.map.cols

    def _count_passable_cells(self) -> int:
        # Dem toan bo o FREE trong map.py ban dau (mau so cua CCR).
        count = 0
        for r in range(self.map.rows):
            for c in range(self.map.cols):
                if not self.map.is_obstacle(r, c):
                    count += 1
        return count


if __name__ == "__main__":
    class _DummyMap:
        def __init__(self, rows: int, cols: int) -> None:
            self.rows = rows
            self.cols = cols
            self._obstacles: set[tuple[int, int]] = set()

        def generate(self) -> None:
            self._obstacles = {
                (0, 4),
                (1, 0), (1, 2), (1, 3), (1, 4),
                (2, 0), (2, 2), (2, 3), (2, 4),
                (4, 0), (4, 1), (4, 2), (4, 3),
            }

        def is_boundary(self, row: int, col: int) -> bool:
            return row == 0 or col == 0 or row == self.rows - 1 or col == self.cols - 1

        def is_obstacle(self, row: int, col: int) -> bool:
            return (row, col) in self._obstacles

        def set_obstacle(self, row: int, col: int, value: bool = True) -> None:
            if value:
                self._obstacles.add((row, col))
            else:
                self._obstacles.discard((row, col))

    demo_map = _DummyMap(rows=5, cols=5)
    demo_map.generate()

    slam = FastSlam1(grid_map=demo_map)
    result = slam.run()
    counts = result["cell_counts"]

    print(f"Status        : {result['status']} (phase={result['phase']})")
    print(f"Moves / Ticks : {result['step_count']} / {result['tick_count']}")
    print(f"Final pos     : {result['pos']}")
    print(f"Landmarks     : {result['landmark_count']}")
    print(f"Best pose     : {result['best_particle_pose']}")
    print(
        f"CCR           : {result['ccr']:.2%} "
        f"({result['visited_count']}/{result['passable_count']})"
    )
    print(
        f"Cell states   : unknown={counts['unknown']} | "
        f"scanned_free={counts['scanned_free']} | "
        f"visited={counts['visited']} | "
        f"obstacle={counts['obstacle']}"
    )
    print("SLAM Grid:")
    for row in result["slam_grid"]:
        print(" ".join(row))

