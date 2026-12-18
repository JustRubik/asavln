# Algorithms — FastSLAM 1.0 & Điều hướng 2 pha

> Đặc tả thuật toán SLAM và chiến lược khám phá/phủ kín cho chương trình mô phỏng robot 2D **`asavln`**.
>
> **Thuật toán SLAM:** FastSLAM 1.0 (Rao-Blackwellized Particle Filter)\
> **Cảm biến:** LiDAR 2D tầm 1 ô (bị chắn bởi vật cản/ngoài biên)\
> **Chiến lược điều hướng:** Bám biên trái kết hợp BFS 2 pha (`explore` → `fill`)\
> **Cài đặt:** Thuần Python trong `src/core/slam.py` & `src/core/helper.py` (không dùng NumPy)

---

## 1. Phạm vi

Tài liệu này mô tả chính xác các thuật toán đang được cài đặt trong mã nguồn của project `asavln`:

1. Mô hình trạng thái (pose, landmark, particle, `slam_grid`).
2. Mô hình chuyển động (quay 90° và tiến 1 ô).
3. Mô hình cảm biến LiDAR phạm vi 1 ô (Phương án A — bị chắn).
4. FastSLAM 1.0: Data Association, khởi tạo landmark, cập nhật EKF $2 \times 2$, trọng số particle, chuẩn hóa và Low-variance Systematic Resampling.
5. Chiến lược điều hướng 2 pha (`explore` → `fill`) và điều kiện dừng.
6. Chỉ số đánh giá độ phủ `CCR`.

---

## 2. Biểu diễn trạng thái

### 2.1 Pose robot & Hệ tọa độ lưới

Môi trường là lưới 2D $(r, c)$ với `0 <= r < rows`, `0 <= c < cols`, gốc `(0, 0)` ở góc trên bên trái.

* **Vị trí thực tế (`Robot.pos`):** $(r, c) \in \mathbb{Z}^2$, mặc định `(0, 0)`.
* **Vector hướng (`Robot.direction`):** $(dr, dc)$, mặc định `(0, 1)` (hướng phải / Đông).
* **Góc hướng ($\theta$):**

$$
\theta = \operatorname{atan2}(dr, dc) \in [-\pi, \pi)
$$

Do đó:

$$
dr = \sin(\theta), \quad dc = \cos(\theta)
$$

### 2.2 Landmark (`Landmark`)

Mỗi vật cản hoặc ô tường ngoài biên được quan sát bởi LiDAR là một landmark điểm 2D:

$$
\mathbf{m}_j = \begin{bmatrix} \mu_r \\ \mu_c \end{bmatrix}, \quad \boldsymbol{\Sigma}_j \in \mathbb{R}^{2\times 2}
$$

### 2.3 Particle (`Particle`)

Mỗi particle $i \in \{1, \dots, N\}$ (mặc định $N = 20$) lưu:

* Pose liên tục $(r, c, \theta)$.
* Trọng số $w_i$ (khởi tạo đồng đều $1/N$).
* Từ điển landmark riêng `landmarks: dict[int, Landmark]` và bộ đếm `next_landmark_id`.

### 2.4 Trạng thái các ô trên `slam_grid`

Khác với bản đồ landmark nội bộ của từng particle, `slam_map.grid` dùng để trực quan hóa và điều hướng BFS với 4 trạng thái tách biệt:

| Ký hiệu | Hằng số | Ý nghĩa |
| :---: | :--- | :--- |
| `?` | `CELL_UNKNOWN` | Chưa quét (chưa biết trống hay vật cản) |
| `" "` | `CELL_SCANNED_FREE` | Đã quét thấy trống, **chưa đi qua / chưa tô** |
| `.` | `CELL_VISITED` | Đã quét **và** đã đi qua / đã tô |
| `#` | `CELL_OBSTACLE` | Đã quét thấy vật cản |

---

## 3. FastSLAM 1.0

FastSLAM phân tách bài toán ước lượng đồng thời quỹ đạo $x_{1:t}$ và bản đồ landmark $m$ thành:

$$
p(x_{1:t}, m \mid z_{1:t}, u_{1:t}) = p(x_{1:t} \mid z_{1:t}, u_{1:t}) \prod_{j=1}^{M} p(m_j \mid x_{1:t}, z_{1:t}, u_{1:t})
$$

### 3.1 Mô hình chuyển động (Motion Model)

Trong `FastSlam1`, chuyển động được tách thành 2 bước rời rạc:

1. **Xoay (`_motion_rotation_update`):**

$$
\theta_i \leftarrow \operatorname{wrap\_angle}\left(\theta_i + \Delta\theta + \epsilon_{\text{rot}}\right), \quad \epsilon_{\text{rot}} \sim \mathcal{N}(0, \sigma_{\text{rot}}^2)
$$

2. **Tịnh tiến (`_motion_translation_update`):**

$$
d = \Delta s + \epsilon_{\text{trans}}, \quad \epsilon_{\text{trans}} \sim \mathcal{N}(0, \sigma_{\text{trans}}^2)
$$

$$
r_i \leftarrow r_i + d \sin(\theta_i), \quad c_i \leftarrow c_i + d \cos(\theta_i)
$$

*Mặc định trong cấu hình hiện tại:* $\sigma_{\text{trans}} = 0.0$, $\sigma_{\text{rot}} = 0.0$.

### 3.2 Mô hình quan sát LiDAR (`Robot.scan_lidar`)

Tại ô hiện tại và hướng `direction = (dr, dc)`, robot tính ô mục tiêu phía trước `target = (r + dr, c + dc)`:

* Nếu `target` nằm ngoài lưới hoặc là vật cản (`map.is_obstacle`), tia LiDAR **bị chắn và dừng lại**, chỉ trả về phép đo tại `target` (`is_blocked = True`).
* Nếu `target` trống, robot trả về `target` cùng tối đa 3 ô lân cận còn lại xung quanh `target` (trừ ô hiện tại).

Mỗi phép đo `LidarReading` gồm khoảng cách $r$ và góc tương đối $\phi$:

$$
z_r = \max(10^{-6}, r + \epsilon_r), \quad z_\phi = \operatorname{wrap\_angle}(\phi + \epsilon_\phi)
$$

với $\epsilon_r \sim \mathcal{N}(0, \sigma_r^2)$, $\epsilon_\phi \sim \mathcal{N}(0, \sigma_\phi^2)$ (mặc định bằng $0.0$). Chỉ các phép đo có `is_blocked == True` mới được đưa vào cập nhật landmark EKF.

### 3.3 Data Association (`_associate_landmark`)

Vị trí ước lượng toàn cục của phép đo trong hệ tọa độ world:

$$
\alpha = \theta_i + z_\phi, \quad \hat{r} = r_i + z_r \sin(\alpha), \quad \hat{c} = c_i + z_r \cos(\alpha)
$$

Tìm landmark $j$ có khoảng cách Euclid nhỏ nhất tới $(\hat{r}, \hat{c})$:

$$
d = \sqrt{(\hat{r} - \mu_{j,r})^2 + (\hat{c} - \mu_{j,c})^2}
$$

Nếu $d < \gamma$ với ngưỡng `DEFAULT_ASSOCIATION_THRESHOLD = 0.5`, liên kết phép đo với landmark $j$; ngược lại khởi tạo landmark mới.

### 3.4 Khởi tạo Landmark (`_init_landmark`)

* Mean ban đầu: $(\mu_r, \mu_c) = (\hat{r}, \hat{c})$.
* Covariance ban đầu:
  * Nếu $\sigma_r = \sigma_\phi = 0$: $\boldsymbol{\Sigma} = \mathbf{0}_{2\times 2}$.
  * Ngược lại, dùng nghịch đảo Jacobian $H^{-1}$:

$$
\boldsymbol{\Sigma} = H^{-1} Q (H^{-1})^T, \quad Q = \begin{bmatrix} \sigma_r^2 & 0 \\ 0 & \sigma_\phi^2 \end{bmatrix}
$$

### 3.5 Cập nhật Landmark bằng EKF (`_update_landmark_ekf`)

Với $dx_r = \mu_r - r_i$, $dx_c = \mu_c - c_i$, $q = dx_r^2 + dx_c^2$, $\hat{z}_r = \sqrt{q}$:

$$
\hat{z}_\phi = \operatorname{wrap\_angle}(\operatorname{atan2}(dx_r, dx_c) - \theta_i)
$$

$$
\boldsymbol{\nu} = \begin{bmatrix} z_r - \hat{z}_r \\ \operatorname{wrap\_angle}(z_\phi - \hat{z}_\phi) \end{bmatrix}
$$

Khi nhiễu bằng $0$, hàm trả likelihood $= 1.0$ nếu $|v_r| < 10^{-6}$ và $|v_\phi| < 10^{-6}$, ngược lại $10^{-9}$. Khi nhiễu $> 0$:

$$
H = \begin{bmatrix} dx_r / \hat{z}_r & dx_c / \hat{z}_r \\ dx_c / q & -dx_r / q \end{bmatrix}, \quad S = H \boldsymbol{\Sigma} H^T + Q
$$

$$
K = \boldsymbol{\Sigma} H^T S^{-1}
$$

$$
\boldsymbol{\mu}' = \boldsymbol{\mu} + K \boldsymbol{\nu}, \quad \boldsymbol{\Sigma}' = (I - KH)\boldsymbol{\Sigma}
$$

Sau khi cập nhật, phần tử chéo phụ được ép đối xứng: $\Sigma'_{01} = \Sigma'_{10} = \frac{1}{2}(\Sigma'_{01} + \Sigma'_{10})$.

### 3.6 Trọng số, Chuẩn hóa & Resampling

Likelihood của phép đo dùng mật độ Gaussian 2D:

$$
p(\mathbf{z}) = \max\left(10^{-12}, \frac{1}{2\pi \sqrt{\det(S)}} \exp\left(-\frac{1}{2}\boldsymbol{\nu}^T S^{-1}\boldsymbol{\nu}\right)\right)
$$

Trọng số particle được nhân với likelihood rồi chuẩn hóa về tổng $1$. Khi kích thước mẫu hiệu dụng:

$$
N_{\text{eff}} = \frac{1}{\sum_{i=1}^N w_i^2} < \frac{N}{2}
$$

thuật toán thực hiện **Low-variance Systematic Resampling**: sinh $r \sim U(0, 1/N)$ và lấy mẫu tại các mốc $U_m = r + m/N$.

### 3.7 Chọn Best Particle

Tại mỗi bước, pose và phép chiếu lên `slam_grid` được lấy từ particle có trọng số lớn nhất:

$$
i^* = \arg\max_i w_i
$$

---

## 4. Chu kỳ tại mỗi ô & Điều hướng 2 pha

### 4.1 Chu kỳ 5 tick/ô

* **Tick 1:** Quét LiDAR theo hướng đi vào ô hiện tại (giữ nguyên hướng).
* **Tick 2 – 4:** Xoay phải $90^\circ$ và quét LiDAR để hoàn tất quét $360^\circ$ (`FULL_SCAN_STEPS = 4`).
* **Tick 5:** Chọn hướng di chuyển tiếp theo, quay robot sang hướng đó, tiến 1 ô và đánh dấu `CELL_VISITED`.

### 4.2 Điều hướng 2 pha (`explore` → `fill`)

1. **Bám biên trái tại chỗ:** Luôn ưu tiên ô kề là `CELL_SCANNED_FREE` (`" "`) theo thứ tự: **Trái $(-dc, dr)$ → Thẳng $(dr, dc)$ → Phải $(dc, -dr)$ → Sau $(-dr, -dc)$**.
2. **Pha 1 (`PHASE_EXPLORE = "explore"`):** Nếu xung quanh không còn ô `" "`, chạy BFS xuyên qua `{" ", "."}` trên `slam_grid` để tìm *reachable frontier* gần nhất (ô đi được kề ít nhất 1 ô `"?"`). Khi không còn frontier đi tới được → chuyển sang Pha 2.
3. **Pha 2 (`PHASE_FILL = "fill"`):** Chạy BFS xuyên qua `{" ", "."}` để tìm ô `CELL_SCANNED_FREE` (`" "`) gần nhất còn sót để robot đi qua và tô kín. Nếu trong Pha 2 xuất hiện lại frontier mới (ví dụ khi bật nhiễu $> 0$), tự quay về Pha 1.
4. **Điều kiện dừng (`PHASE_DONE = "done"`, `status = "completed"`):** Không còn *reachable frontier* **và** không còn ô `CELL_SCANNED_FREE` có thể tiếp cận từ vị trí hiện tại.

---

## 5. Đánh giá độ phủ (`CCR`)

$$
\text{CCR} = \frac{|\text{visited}|}{\text{free\_count}}
$$

Trong đó:

* `visited`: tập các ô robot đã thực sự đặt chân tới và đánh dấu trên `slam_map.path`.
* `free_count`: tổng số ô `FREE` ban đầu của bản đồ gốc (`map.py`).