# Architecture — `asavln`

Tài liệu này mô tả kiến trúc thực tế của project **`asavln`** (chuẩn `src`-layout, Python 3.12+ & PySide6).

---

## 1. Cấu trúc thư mục

```text
asavln/
├── pyproject.toml              # Cấu hình package theo src-layout (package-dir = {"" = "src"})
└── src/
    ├── main.py                 # Entry point khởi chạy QApplication & MainWindow
    ├── app/
    │   ├── MainWindow.py       # Cửa sổ chính, điều phối Map, FastSlam1, Renderers & QTimer
    │   └── render.py           # Lớp vẽ bản đồ gốc (MapRenderer) và bản đồ SLAM (SlamMapRenderer)
    └── core/
        ├── helper.py           # Hàm toán học ma trận 2x2 thuần Python & wrap_angle
        ├── map.py              # Bộ sinh bản đồ lưới ngẫu nhiên theo chunk 5x5
        ├── robot.py            # Trạng thái Robot, cảm biến LiDAR 1 ô & SlamMapBuffer
        └── slam.py             # Thuật toán FastSLAM 1.0, điều hướng 2 pha & chỉ số CCR
```

---

## 2. Tech-stack

* **Ngôn ngữ:** Python 3.12+ (lõi `core/` thuần Python, không phụ thuộc NumPy).
* **GUI / Rendering:** PySide6 (`QMainWindow`, `QWidget`, `QPainter`, `QTimer`).
* **Hệ điều hành:** Linux.

---

## 3. Vai trò từng module & Interface chính

### 3.1 `src/core/helper.py`

* `wrap_angle(angle: float) -> float`: chuẩn hóa góc về $[-\pi, \pi)$.
* Phép toán ma trận $2 \times 2$: `identity2`, `mat2_transpose`, `mat2_add`, `mat2_sub`, `mat2_mul`, `mat2_det`, `mat2_inv`.

### 3.2 `src/core/map.py`

* Lớp `Map(rows, cols, seed)`:
  * Hằng số: `FREE = 0`, `OBSTACLE = 1`, `CHUNK_SIZE = 5`, `OBSTACLE_PROB = 0.22`, `MAX_OBSTACLE_RATIO = 0.40`.
  * Sinh ngẫu nhiên theo từng chunk `5x5`; đảm bảo góc `(0, 0)` và `(rows - 1, cols - 1)` luôn là `FREE`.
  * Loại bỏ các ô trống cô lập và các vùng trống không thông với biên bản đồ.
  * Public methods: `generate()`, `is_boundary(r, c)`, `is_obstacle(r, c)`, `set_obstacle(r, c, value=True)`.

### 3.3 `src/core/robot.py`

* **`LidarReading(cell, range_dist, bearing, is_blocked)`**: dataclass mô tả 1 tia/ô đo từ LiDAR.
* **`SlamMapBuffer`**: lưu `grid` nội bộ, `path` (mặc định màu `#0000FF`, rộng `3 px`) và stub `save_path()`.
* **`Robot`**: lưu `pos` (mặc định `(0, 0)`), `direction` (mặc định `(0, 1)`), các method `rotate_right()`, `rotate_left()`, `turn_around()`, `peek_front()`, `move_forward()`, `scan_lidar(grid_map)`.

### 3.4 `src/core/slam.py`

* **`Landmark(mean, cov)`** và **`Particle(r, c, theta, weight, landmarks, next_landmark_id)`**.
* **`FastSlam1`**:
  * Thuần Python, không kế thừa `QObject`.
  * Hằng số cấu hình: `RELOAD_TIME_MS = 200`, `DEFAULT_NUM_PARTICLES = 20`, các thông số nhiễu mặc định `= 0.0`, `FULL_SCAN_STEPS = 4`.
  * Trạng thái ô: `CELL_UNKNOWN = "?"`, `CELL_SCANNED_FREE = " "`, `CELL_VISITED = "."`, `CELL_OBSTACLE = "#"`.
  * Pha điều hướng: `PHASE_EXPLORE = "explore"`, `PHASE_FILL = "fill"`, `PHASE_DONE = "done"`.
  * Public methods: `step()`, `run(max_ticks=None)`, `get_best_particle()`, `get_state()`.

### 3.5 `src/app/render.py`

* **`_BaseMapRenderer(QWidget)`**: lớp nền dùng chung `CELL_SIZE = 28`, bảng màu gốc, hàm tính `QRectF`/tâm ô và vẽ viền đỏ `3 px`.
* **`MapRenderer`**: vẽ bản đồ gốc (`randomMap`) dạng bàn cờ trắng `#FFFFFF` / xanh lá `#B1E6B8`, vật cản đen `#202020`.
* **`SlamMapRenderer`**: vẽ bản đồ SLAM (`slamMap`) với 4 màu trạng thái ô:
  * `?` chưa quét: `#E0E0E0` (xám nhạt)
  * `" "` đã quét, chưa đi qua: `#FFFFFF` (trắng)
  * `.` đã quét và đã đi qua: `#E8F5E9` (xanh lá rất nhạt)
  * `#` vật cản: `#202020` (đen)
  * Lớp phủ LiDAR bán trong suốt (`QColor(210, 232, 255, 95)`), đường đi nét liền `#0000FF` rộng `3 px`, robot tròn vàng `R = 10 px` có mũi tên hướng, vòng nét đứt magenta biểu diễn `best_particle_pose` (`SHOW_BEST_POSE = True`) và tùy chọn vẽ landmark EKF (`SHOW_LANDMARKS = False`).

### 3.6 `src/app/MainWindow.py` & `src/main.py`

* Đặt `MapRenderer` và `SlamMapRenderer` song song tỷ lệ `1:1` trong `randomMapLayout` và `slamMapLayout`.
* Menu: `File → Quit`, `Scripts → Generate map`, `About`.
* Điều khiển `FastSlam1.step()` bằng `QTimer` theo chu kỳ `slam.reload_time_ms` (`200 ms`).
* In log `# Debug: trạng thái các ô` mỗi khi đổi pha (`explore` → `fill` → `done`) và khi kết thúc lượt chạy.

---

## 4. Luồng dữ liệu mỗi tick

```text
QTimer (200 ms)
    │
    ▼
MainWindow._on_slam_tick()
    │
    ├──► FastSlam1.step()
    │       ├── Tick 1..4: Robot.rotate_right() (từ tick 2) + Robot.scan_lidar()
    │       │              → _measurement_update() → _update_slam_grid()
    │       └── Tick 5   : _choose_next_direction() (bám biên trái / BFS explore / BFS fill)
    │                      → Robot.move_forward() → cập nhật path & visited
    │       └── trả về snapshot get_state()
    │
    └──► SlamMapRenderer.setState(state) → paintEvent()
```

---

## 5. Cách chạy

```bash
# Chạy ứng dụng PySide6 từ thư mục gốc
python3 ./src/main.py

# Debug độc lập từng module core
PYTHONPATH=src python3 -m core.robot
PYTHONPATH=src python3 -m core.slam
```