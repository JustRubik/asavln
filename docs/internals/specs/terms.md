# Terminology — `asavln`

> Bảng thuật ngữ thống nhất cho toàn bộ mã nguồn và tài liệu của project mô phỏng **`asavln`**.

---

## 1. Thuật ngữ chính

| Thuật ngữ | Giải nghĩa trong project `asavln` |
| :--- | :--- |
| **SLAM** | *Simultaneous Localization and Mapping* — bài toán robot đồng thời ước lượng vị trí và xây dựng bản đồ. |
| **FastSLAM 1.0** | Biến thể Rao-Blackwellized Particle Filter dùng tập particle cho quỹ đạo robot và EKF $2 \times 2$ độc lập cho từng landmark. |
| **Particle** | Một giả thuyết về trạng thái robot $(r, c, \theta)$, trọng số $w_i$ và từ điển landmark riêng. |
| **Best Particle** | Particle có trọng số lớn nhất ($\arg\max_i w_i$), dùng để xuất `best_particle_pose` và chiếu lên `slam_grid`. |
| **Landmark** | Đối tượng mốc (vật cản hoặc tường ngoài biên) được phát hiện bởi LiDAR khi `is_blocked == True`, ước lượng bằng mean $(\mu_r, \mu_c)$ và covariance $2 \times 2$. |
| **Data Association** | Quá trình ghép một phép đo LiDAR với landmark đã biết (ngưỡng khoảng cách `0.5`) hoặc khởi tạo landmark mới. |
| **EKF** | *Extended Kalman Filter* — bộ lọc cập nhật mean và covariance của landmark dựa trên Jacobian $H$ của mô hình range-bearing. |
| **Innovation** | Sai khác $\boldsymbol{\nu} = \mathbf{z} - \hat{\mathbf{z}}$ giữa phép đo thực tế và phép đo dự đoán. |
| **Resampling** | Quá trình tái lấy mẫu particle theo trọng số bằng *Low-variance Systematic Resampling* khi $N_{\text{eff}} < N/2$. |
| **ESS ($N_{\text{eff}}$)** | *Effective Sample Size* $= 1 / \sum_i w_i^2$, đo mức độ đa dạng của tập particle. |
| **Pose** | Tư thế robot gồm vị trí $(r, c)$ và hướng $\theta = \operatorname{atan2}(dr, dc)$. |
| **LiDAR** | Cảm biến quét tầm 1 ô (Phương án A: bị chắn bởi vật cản hoặc tường ngoài biên), trả về `range_dist`, `bearing`, `cell` và `is_blocked`. |
| **`slam_grid`** | Lưới 2D hiển thị và phục vụ BFS với 4 trạng thái: `?` (`CELL_UNKNOWN`), `" "` (`CELL_SCANNED_FREE`), `.` (`CELL_VISITED`), `#` (`CELL_OBSTACLE`). |
| **Frontier** | Ô đã đi được (`" "` hoặc `.`) nhưng có ít nhất 1 ô kề 4 hướng đang là `?` (`CELL_UNKNOWN`). |
| **Reachable Frontier** | Ô frontier có thể tiếp cận từ vị trí hiện tại bằng BFS trên `slam_grid`. |
| **Phase 1 (`explore`)** | Pha khám phá: ưu tiên bám biên trái trên `" "`, nếu hết thì BFS tới *reachable frontier* gần nhất. |
| **Phase 2 (`fill`)** | Pha tô kín: khi hết *reachable frontier*, BFS tới ô `" "` (`CELL_SCANNED_FREE`) gần nhất còn sót để robot đi qua. |
| **`CCR`** | *Colored / Cells Rate* $= \text{len(visited)} / \text{free\_count}$, đo tỷ lệ số ô robot đã đi qua so với tổng số ô trống ban đầu của `map.py`. |
| **Tick** | Một lần gọi `FastSlam1.step()` theo chu kỳ `RELOAD_TIME_MS` (`200 ms`). Mỗi ô tiêu tốn 5 tick (4 tick xoay quét $360^\circ$ + 1 tick di chuyển). |
| **Ground Truth** | Bản đồ gốc sinh bởi `map.py`, dùng để mô phỏng va chạm/LiDAR và làm mẫu số tính `CCR`. |
| **Seed** | Giá trị khởi tạo bộ sinh số ngẫu nhiên giúp tái lập chính xác cùng một bản đồ. |

---

## 2. Phân biệt nhanh các khái niệm dễ nhầm

* **Landmark Map vs `slam_grid`:** Landmark map nằm bên trong từng `Particle` (phục vụ EKF & trọng số FastSLAM 1.0); `slam_grid` là bản đồ lưới 4 trạng thái dùng để điều hướng bám biên trái/BFS và vẽ lên `SlamMapRenderer`.
* **`CELL_UNKNOWN` (`?`) vs `CELL_SCANNED_FREE` (`" "`):** `?` là ô chưa từng được LiDAR nhìn thấy; `" "` là ô đã được quét thấy trống nhưng robot chưa bước vào.
* **`tick_count` vs `step_count`:** `tick_count` đếm tổng số tick (cả xoay quét lẫn tiến ô); `step_count` chỉ đếm số ô robot đã di chuyển tới.