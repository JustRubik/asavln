# Mô tả Chương trình Mô phỏng FastSLAM 1.0 (`asavln`)

Tài liệu này mô tả chi tiết kiến trúc, thuật toán, cơ chế mô phỏng, giao diện hiển thị PySide6 và lịch sử thiết kế/thay đổi của chương trình mô phỏng **`asavln`**.

---

## 1. Tổng quan chương trình

**`asavln`** là ứng dụng mô phỏng thuật toán **FastSLAM 1.0** trên bản đồ lưới ô vuông 2D (`row, col`, 0-indexed), viết bằng Python 3.12+ (pure Python cho lõi thuật toán, không phụ thuộc NumPy) và giao diện **PySide6**.

Ứng dụng hiển thị song song hai bản đồ:

1. **`randomMap` (`MapRenderer`)**: Bản đồ gốc sinh bởi `map.py`.
2. **`slamMap` (`SlamMapRenderer`)**: Bản đồ do robot tự khám phá, cập nhật dần theo từng lượt quét LiDAR và di chuyển.

---

## 2. Cấu trúc thư mục & Vai trò từng file

```text
asavln/
├── pyproject.toml              # Cấu hình gói theo chuẩn src-layout (package-dir = {"" = "src"})
└── src/
    ├── main.py                 # Entry point khởi chạy QApplication & MainWindow
    ├── app/
    │   ├── MainWindow.py       # Cửa sổ chính, điều phối Map, FastSlam1, Renderers và QTimer
    │   └── render.py           # Vẽ bản đồ gốc (MapRenderer) và bản đồ SLAM (SlamMapRenderer)
    ├── core/
    │   ├── helper.py           # Hàm toán học 2x2 thuần Python & chuẩn hóa góc
    │   ├── map.py              # Sinh bản đồ lưới ngẫu nhiên theo chunk 5x5
    │   ├── robot.py            # Trạng thái Robot, cảm biến LiDAR phạm vi 1 ô & SlamMapBuffer
    │   └── slam.py             # Thuật toán FastSLAM 1.0, điều hướng 2 pha & tính chỉ số CCR
    └── main.py                 # Chương trình chính
```

### Chi tiết từng module

* **`src/core/helper.py`**
  * Chuẩn hóa góc hướng về $[-\pi, \pi)$ (`wrap_angle`).
  * Cung cấp các phép toán ma trận $2\times 2$ (`identity2`, `mat2_transpose`, `mat2_add`, `mat2_sub`, `mat2_mul`, `mat2_det`, `mat2_inv`) phục vụ cập nhật EKF mà không cần cài thêm thư viện ngoài.
* **`src/core/map.py`**
  * Sinh lưới `FREE = 0` / `OBSTACLE = 1` theo từng chunk `5x5` (`CHUNK_SIZE = 5`), xác suất vật cản `0.22`, tỷ lệ tối đa `0.40`.
  * Đảm bảo 2 góc `(0, 0)` và `(rows - 1, cols - 1)` luôn là `FREE`.
  * Loại bỏ các ô trống cô lập và các vùng trống bị bao kín không thông với biên bản đồ.
  * Cung cấp các method public: `generate()`, `is_boundary(r, c)`, `is_obstacle(r, c)`, `set_obstacle(r, c, value=True)`.
* **`src/core/robot.py`**
  * **`Robot`**: Lưu tọa độ `pos` (mặc định `(0, 0)`) và vector hướng `direction` (mặc định `(0, 1)` — sang phải/Đông). Xoay phải 90° theo quy tắc $(dr, dc) \rightarrow (dc, -dr)$.
  * **LiDAR (Phương án A)**: Quét ô mục tiêu ngay trước mặt (`target`) và 3 ô lân cận còn lại (trừ ô hiện tại). Nếu `target` là vật cản hoặc nằm ngoài lưới, tia LiDAR **bị chắn và dừng lại**, chỉ trả về `[target]`.
  * **`SlamMapBuffer`**: Lưu lưới `slam_grid`, danh sách tọa độ đường đi `path`, quy cách vẽ (`#0000FF`, rộng `3 px`, đi theo tâm ô) kèm stub `save_path()` để mở rộng lưu file sau.
* **`src/core/slam.py`**
  * Cài đặt **`FastSlam1`**: Particle filter cho pose $(r, c, \theta)$ kết hợp bộ lọc **EKF 2D** cho từng landmark (vật cản / tường ngoài biên).
  * Thuần Python, không kế thừa `QObject`, giao tiếp với PySide6 thông qua `step()` và `get_state()`.
  * Hỗ trợ cấu hình `N = 20` particles (có thể nâng lên `100` cho map khó), nhiễu odometry/LiDAR mặc định `= 0.0` (chỉnh được khi debug EKF & low-variance resampling).
* **`src/app/render.py`**
  * **`_BaseMapRenderer`**: Lớp nền dùng chung `CELL_SIZE = 28`, bảng màu cơ bản, tính toán `QRectF` / tâm ô và vẽ viền đỏ `3 px`.
  * **`MapRenderer`**: Giữ nguyên giao diện cũ, vẽ bản đồ gốc (bàn cờ trắng `#FFFFFF` / xanh lá `#B1E6B8`, vật cản `#202020`).
  * **`SlamMapRenderer`**: Vẽ `slam_grid` tách 4 trạng thái màu, lớp phủ LiDAR bán trong suốt, đường đi nét liền xanh nước biển `3 px`, robot hình tròn vàng (`R = 10 px`) có mũi tên hướng, vòng nét đứt magenta biểu diễn `best_particle_pose` (debug nhiễu) và tùy chọn hiển thị landmark EKF (`SHOW_LANDMARKS`).
* **`src/app/MainWindow.py`**
  * Đặt `MapRenderer` và `SlamMapRenderer` song song tỷ lệ `1:1` trong `randomMapLayout` và `slamMapLayout`.
  * Dùng `QTimer` chạy theo chu kỳ `slam.reload_time_ms` (mặc định `200 ms`).
  * Gọi `slam.step()` mỗi tick, cập nhật `SlamMapRenderer.setState(state)`, và in log `# Debug: trạng thái các ô` khi chuyển pha hoặc kết thúc.

---

## 3. Cơ chế hoạt động & Thuật toán

### 3.1. Trạng thái các ô trên `slam_grid`

| Ký hiệu | Hằng số | Ý nghĩa | Màu hiển thị (`SlamMapRenderer`) |
| :---: | :--- | :--- | :--- |
| `?` | `CELL_UNKNOWN` | Chưa quét (chưa xác định trống hay vật cản) | Xám nhạt (`#E0E0E0`) |
| `" "` | `CELL_SCANNED_FREE` | Đã quét thấy trống, nhưng **chưa đi qua / chưa tô** | Trắng (`#FFFFFF`) |
| `.` | `CELL_VISITED` | Đã quét **và** đã đi qua / đã tô | Xanh lá rất nhạt (`#E8F5E9`) |
| `#` | `CELL_OBSTACLE` | Đã quét thấy vật cản | Đen (`#202020`) |

* **Tick 1**: Quét LiDAR theo hướng đi vào ô hiện tại (giữ nguyên hướng).
* **Tick 2 – 4**: Lần lượt xoay phải 90° và quét LiDAR để đủ **360°** quanh ô hiện tại (mũi tên robot luôn khớp hướng tia quét).
* **Tick 5**: Dựa trên `slam_grid` và `best_particle_pose`, chọn hướng di chuyển tiếp theo, tiến 1 ô và đánh dấu ô mới là `CELL_VISITED`.

### 3.3. Chiến lược điều hướng 2 pha & Điều kiện dừng

1. **Ưu tiên bám biên trái (tại chỗ):** Chọn ô kề `CELL_SCANNED_FREE` (`" "`) theo thứ tự **Trái $(-dc, dr)$ → Thẳng $(dr, dc)$ → Phải $(dc, -dr)$ → Sau $(-dr, -dc)$** tính theo hướng đến ô hiện tại.
2. **Pha 1 (`explore`):** Nếu xung quanh không còn ô `" "` chưa đi qua, chạy **BFS trên `slam_grid`** tìm *reachable frontier* gần nhất (ô đi được nhưng có ít nhất 1 ô kề là `"?"`). Khi hết reachable frontier → chuyển sang Pha 2.
3. **Pha 2 (`fill`):** Chạy **BFS trên `slam_grid`** tìm ô `CELL_SCANNED_FREE` (`" "`) gần nhất còn sót để robot đi qua và tô kín. (Nếu phát sinh frontier mới do bật nhiễu, tự quay lại Pha 1.)
4. **Điều kiện dừng (`status = "completed"`):** Không còn *reachable frontier* **và** không còn ô `CELL_SCANNED_FREE` có thể tiếp cận bằng BFS từ vị trí hiện tại.

### 3.4. Chỉ số đánh giá `CCR` (Colored / Cells Rate)

$$
\text{CCR} = \frac{\text{Số ô robot đã đi qua và đánh dấu (đường xanh nước biển)}}{\text{Tổng số ô trống (FREE) ban đầu của } \texttt{map.py}}
$$

> Sử dụng `free_count` của bản đồ gốc (`map.py`) thay vì `slam_grid` để tránh sai lệch mẫu số khi có vật cản bị bao kín mà LiDAR không thể nhìn thấy.

---

## 4. Thông số cấu hình chính & Cách chạy

### Các hằng số dễ chỉnh

* **Tốc độ mô phỏng (`reload time`):** `RELOAD_TIME_MS = 200` trong `src/core/slam.py` (`200 ms/tick` $\rightarrow$ `1.0 s/ô`).
* **Số lượng hạt:** `DEFAULT_NUM_PARTICLES = 20` trong `src/core/slam.py` (tăng lên `100` nếu test map khó).
* **Nhiễu FastSLAM 1.0:** `DEFAULT_MOTION_NOISE_*` và `DEFAULT_LIDAR_*_NOISE` (mặc định `0.0`) trong `src/core/slam.py`.
* **Hiển thị debug:** `ROBOT_COLOR` (`#FDD835` vàng / `#FB8C00` cam), `SHOW_BEST_POSE = True`, `SHOW_LANDMARKS = False` trong `src/app/render.py`.

### Lệnh chạy

```bash
# Chạy toàn bộ ứng dụng PySide6 từ thư mục gốc
python3 ./src/main.py

# Debug lẻ từng module core
PYTHONPATH=src python3 -m core.robot
PYTHONPATH=src python3 -m core.slam
```

---

## 5. Lịch sử trao đổi & Quyết định thiết kế

1. **Khởi tạo module FastSLAM 1.0 ban đầu (`Slam.py`)**

   * Thống nhất gốc tọa độ ban đầu, sau đó chuẩn hóa từ `(1, 1)` về **`(0, 0)`** cho khớp chỉ số Python.
   * Chọn biểu diễn hướng bằng **vector `(dr, dc)`**, mặc định sang phải `(0, 1)`, xoay phải 90°.
   * Chọn `N = 20` particles (có thể nâng lên `100`), nhiễu mặc định `= 0.0` nhưng giữ nguyên cấu trúc EKF & resampling để dễ debug.
   * Thống nhất quy ước **gom toàn bộ danh mục interfaces (public & private)** ở đầu file sau phần `import`, và giữ code pure Python không kế thừa `QObject`.
   * Thống nhất quy cách đường đi `slamMap`: màu xanh nước biển (`#0000FF`), rộng `3 px`, đi theo tâm các ô.

2. **Tách module & chuẩn hóa đặt tên**

   * Quy chuẩn tất cả tên file viết thường: `map.py`, `robot.py`, `slam.py`, `helper.py`.
   * Tách `Robot`, `LidarReading` và `SlamMapBuffer` (kèm stub `save_path`) sang `src/core/robot.py`.
   * Tách các hàm toán học góc & ma trận $2\times 2$ sang `src/core/helper.py`.
   * Bỏ `MapProtocol` dư thừa; mỗi file chỉ ghi phần comment interfaces của chính nó.
   * Chuyển toàn bộ comment trong mã nguồn sang dùng dấu `#` thay cho docstring `"""`.

3. **Tích hợp `map.py`, `render.py` và `MainWindow.py`**

   * **Sửa xung đột `is_boundary`:** Trong `map.py`, `is_boundary(r, c)` trả `True` cho cả các ô viền trong vốn vẫn `FREE` và đi được. Đã sửa `robot.py` và `slam.py` để chỉ chặn khi ra ngoài phạm vi lưới (`r < 0`, `c < 0`, `r >= rows`, `c >= cols`) hoặc `is_obstacle(r, c)`.
   * **Mở rộng `src/app/render.py`:** Tách `_BaseMapRenderer` dùng chung cho `MapRenderer` (giữ nguyên tương thích cũ) và `SlamMapRenderer` (hiển thị song song trong `randomMapLayout` và `slamMapLayout`). Thêm vẽ lớp phủ LiDAR bán trong suốt, đường đi nét liền xanh nước biển, robot tròn vàng `R = 10 px` có mũi tên, và vòng nét đứt magenta cho `best_particle_pose`.
   * **Sửa lỗi static typing (`Pylance/Pyright`):** Khai báo rõ `dict[str, Any] | None` cho `SlamMapRenderer.state` và thêm guard `if state is None: return` trong từng hàm `_draw_*` để hết lỗi `"get" is not a known attribute of "None"`.
   * **Gắn `QTimer` trong `MainWindow.py`:** Điều khiển chu kỳ `slam.step()` từ `MainWindow`, căn giữa hai widget bản đồ với tỷ lệ `1:1`.

4. **Sửa lỗi import theo `pyproject.toml`**

   * Khắc phục `ModuleNotFoundError: No module named 'helper'` bằng cách thống nhất import tuyệt đối từ gốc `src/` (`from core.helper import ...`, `from core.robot import ...`) khớp với `package-dir = {"" = "src"}`.
   * Phân tích và chốt không dùng mẹo `sys.path` + `Path` tràn lan ở đầu file, đồng thời giải thích rõ vai trò của `__init__.py` và `package-dir` trong `src`-layout.

5. **Nâng cấp thuật toán: Bám biên trái, LiDAR bị chắn & Dừng 2 pha**

   * Đổi LiDAR sang **Phương án A**: bị chắn bởi vật cản/ngoài biên (không quét xuyên tường).
   * Đổi chu kỳ hoạt động sang **5 tick/ô** (4 tick xoay quét 360° + 1 tick tiến), giảm **`RELOAD_TIME_MS` từ `500 ms` xuống `200 ms`**.
   * Bỏ đánh dấu ngõ cụt `x` (chấm đỏ) để tập trung vào chiến lược khám phá.
   * Phát hiện nguyên nhân bỏ sót nhiều ô ở phiên bản cũ: điều kiện dừng chỉ kiểm tra hết *reachable frontier* (`?`) trong khi `CCR` lại đo số ô đã đi qua (`visited`).
   * **Giải pháp cuối cùng:** Tách rõ 4 trạng thái ô (`?`, `" "`, `.`, `#`) kèm bảng màu trực quan trên `SlamMapRenderer`, triển khai điều hướng **2 pha (`explore` → `fill`)**, dừng khi hết cả *reachable frontier* lẫn *reachable `" "`*, và in log chi tiết gắn nhãn `# Debug: trạng thái các ô`.
