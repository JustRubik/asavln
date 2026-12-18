# Requirements — `asavln`

Tài liệu yêu cầu hệ thống được cập nhật để khớp với bản cài đặt thực tế của chương trình mô phỏng robot 2D sử dụng **FastSLAM 1.0** trong `asavln`.

---

## 1. Phạm vi hệ thống

* Mô phỏng robot di động 2D trên bản đồ lưới ô vuông có kích thước cố định, sinh ngẫu nhiên theo `seed`.
* Cài đặt thuật toán **FastSLAM 1.0** thuần Python (không phụ thuộc NumPy), tách biệt rõ lõi thuật toán (`src/core/`) và giao diện PySide6 (`src/app/`).
* Hiển thị song song bản đồ gốc (`randomMap`) và bản đồ khám phá (`slamMap`), đồng thời tính chỉ số độ phủ **`CCR`**.

---

## 2. Môi trường & Bản đồ (`map.py`)

* \[x\] Lưới 2D kích thước cố định (`rows × cols`), hỗ trợ nhiều kịch bản demo (`10×10`, `20×20`, seed cố định hoặc ngẫu nhiên).
* \[x\] Sinh vật cản ngẫu nhiên theo chunk `5×5` với mật độ tối đa `40%` (`MAX_OBSTACLE_RATIO = 0.40`).
* \[x\] Hai góc `(0, 0)` và `(rows - 1, cols - 1)` luôn là ô trống (`FREE`).
* \[x\] Loại bỏ ô trống cô lập và các vùng trống không thông với biên bản đồ.
* \[x\] Hỗ trợ `seed` để tái lập chính xác cùng một bản đồ.

---

## 3. Robot & Cảm biến LiDAR (`robot.py`)

* \[x\] Robot khởi tạo tại `(0, 0)` với hướng mặc định `(0, 1)` (Đông).
* \[x\] Hỗ trợ xoay phải/trái $90^\circ$, quay ngược $180^\circ$, kiểm tra ô phía trước và tiến 1 ô.
* \[x\] Không đi xuyên qua vật cản và không đi ra ngoài phạm vi lưới.
* \[x\] LiDAR tầm 1 ô (Phương án A): quét `target` và tối đa 3 ô lân cận; nếu `target` là vật cản hoặc ngoài biên thì tia dừng lại.
* \[x\] Lưu lịch sử đường đi (`SlamMapBuffer.path`) với cấu hình nét liền xanh nước biển (`#0000FF`), rộng `3 px`.

---

## 4. Thuật toán FastSLAM 1.0 (`slam.py`)

* \[x\] Thuần Python, không kế thừa `QObject`, giao tiếp qua `step()` và `get_state()`.
* \[x\] Khởi tạo tập particle ($N = 20$ mặc định, có thể tăng lên `100` cho map khó).
* \[x\] Mỗi particle duy trì pose $(r, c, \theta)$, trọng số $w_i$ và bản đồ landmark EKF riêng.
* \[x\] Hỗ trợ cấu hình nhiễu chuyển động và nhiễu LiDAR (mặc định `= 0.0` để dễ debug, có thể đặt `> 0.0` để kích hoạt đầy đủ EKF & resampling).
* \[x\] Thực hiện Data Association theo khoảng cách Euclid (`threshold = 0.5`), khởi tạo landmark mới, cập nhật EKF $2 \times 2$, chuẩn hóa trọng số và Low-variance Systematic Resampling khi $N_{\text{eff}} < N/2$.
* \[x\] Chọn particle có trọng số lớn nhất (`get_best_particle()`) làm pose ước lượng và chiếu lên `slam_grid`.

---

## 5. Điều hướng 2 pha & Điều kiện dừng (`slam.py`)

* \[x\] Chu kỳ 5 tick/ô: 4 tick xoay quét $360^\circ$ + 1 tick di chuyển.
* \[x\] Tách rõ 4 trạng thái ô trên `slam_grid`: `?` (chưa quét), `" "` (đã quét trống, chưa đi qua), `.` (đã quét và đã đi qua), `#` (vật cản).
* \[x\] Ưu tiên bám biên trái theo thứ tự `Trái → Thẳng → Phải → Sau` trên các ô `" "`.
* \[x\] Pha 1 (`explore`): BFS tới *reachable frontier* gần nhất cho đến khi hết frontier đi tới được.
* \[x\] Pha 2 (`fill`): BFS tới ô `" "` gần nhất còn sót để robot đi qua và tô kín.
* \[x\] Điều kiện dừng: chỉ dừng (`status = "completed"`) khi không còn *reachable frontier* **và** không còn ô `" "` đi tới được.

---

## 6. Giao diện & Hiển thị (`render.py`, `MainWindow.py`)

* \[x\] Hiển thị song song `MapRenderer` (`randomMap`) và `SlamMapRenderer` (`slamMap`) theo tỷ lệ `1:1`.
* \[x\] Tách màu trực quan 4 trạng thái ô trên `SlamMapRenderer` (`#E0E0E0`, `#FFFFFF`, `#E8F5E9`, `#202020`).
* \[x\] Vẽ lớp phủ LiDAR bán trong suốt, đường đi nét liền xanh nước biển `3 px`, robot tròn vàng (`R = 10 px`) có mũi tên hướng.
* \[x\] Vẽ vòng nét đứt magenta cho `best_particle_pose` (`SHOW_BEST_POSE = True`) và hỗ trợ bật/tắt landmark (`SHOW_LANDMARKS`).
* \[x\] Điều khiển tốc độ mô phỏng bằng `QTimer` theo `RELOAD_TIME_MS = 200`.

---

## 7. Đánh giá & Log Debug

* \[x\] Tính chỉ số **`CCR`** = số ô đã đi qua (`visited`) / tổng số ô trống (`FREE`) ban đầu của `map.py`.
* \[x\] In log `# Debug: trạng thái các ô` (pha hiện tại, `unknown`, `scanned_free`, `visited`, `obstacle`, `moves`, `ticks`, `CCR`).
* \[x\] In seed của `map` để dễ debug.
