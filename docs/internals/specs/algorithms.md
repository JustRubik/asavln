# Algorithms — FastSLAM dạng lưới, Khám phá & Dẫn đường

> Đặc tả thuật toán SLAM, khám phá, phủ kín và dẫn đường quay về gốc cho đề tài **"Ứng dụng thuật toán SLAM (định vị và lập bản đồ đồng thời) cho định vị dẫn đường xe tự hành"**, đối chiếu trực tiếp với báo cáo `Bao_cao_SLAM (1).pdf`.
>
> **Thuật toán SLAM:** FastSLAM dạng lưới (Rao-Blackwellized Particle Filter + Occupancy Grid + Scan Matching)\
> **Cảm biến:** LiDAR 2D (LDS-01, 360 tia/vòng, tầm đo 0,12–3,50 m) & Encoder hai bánh vi sai\
> **Chiến lược điều hướng:** Frontier + Dijkstra (khám phá & phủ kín) $\rightarrow$ A\* + kéo căng đường (về gốc) $\rightarrow$ Pure Pursuit (bám đường)\
> **Cài đặt thực tế (Webots):** Ngôn ngữ C trong `fastslam_controller.c`

---

## 1. Phạm vi

Tài liệu này đặc tả chính xác các thuật toán được trình bày trong báo cáo `Bao_cao_SLAM (1).pdf`:

1. Mô hình động học vi sai hai bánh và mô hình quan sát LiDAR 2D.
2. Bản đồ lưới chiếm dụng (*occupancy grid*) theo biểu diễn *log-odds* và cơ chế bảo vệ tường.
3. Thuật toán FastSLAM dạng lưới với 30 hạt: dự đoán, khớp vòng quét trường khả năng (*likelihood field*), tính trọng số, lấy mẫu lại phương sai thấp và cập nhật bản đồ.
4. Chiến lược khám phá *Frontier* + *Dijkstra*, phủ kín vùng trống và tránh vật cản gần / thoát kẹt.
5. Thuật toán tìm đường quay về gốc tọa độ $(0, 0)$ bằng $A^*$ với heuristic octile và làm mượt đường đi.
6. Bộ điều khiển bám đường *Pure Pursuit*.

---

## 2. Mô hình robot & Cảm biến

### 2.1 Mô hình động học vi sai hai bánh

Robot TurtleBot3 Burger có bán kính bánh $R = 0{,}033\text{ m}$ và khoảng cách hai bánh $b = 0{,}160\text{ m}$. Gọi $\Delta s_L$, $\Delta s_R$ là quãng đường bánh trái và bánh phải đi được trong một chu kỳ:

$$
\Delta s = \frac{\Delta s_L + \Delta s_R}{2}, \quad \Delta\theta = \frac{\Delta s_R - \Delta s_L}{b}
$$

Tư thế mới $(x', y', \theta')$ của robot được cập nhật theo:

$$
x' = x + \Delta s \cdot \cos\left(\theta + \frac{\Delta\theta}{2}\right), \quad y' = y + \Delta s \cdot \sin\left(\theta + \frac{\Delta\theta}{2}\right), \quad \theta' = \theta + \Delta\theta
$$

Để điều khiển theo vận tốc tuyến tính $v$ và vận tốc góc $\omega$, tốc độ góc hai bánh được tính ngược lại:

$$
\omega_l = \frac{v - \omega b / 2}{R}, \quad \omega_r = \frac{v + \omega b / 2}{R}
$$

### 2.2 Mô hình quan sát LiDAR 2D

LiDAR LDS-01 quét $360^\circ$ (360 tia/vòng), độ phân giải góc $1^\circ$, tầm đo hợp lệ $[0{,}12;\ 3{,}50]\text{ m}$ (khi cập nhật bản đồ chỉ tin các tia trong bán kính $2{,}5\text{ m}$). Tia thứ $i$ có khoảng cách $r$ và góc $\varphi$ chạm vật cản tại:

$$
x_i = x + r \cdot \cos(\theta + \varphi), \quad y_i = y + r \cdot \sin(\theta + \varphi)
$$

*(Trong mã nguồn có cộng thêm độ lệch lắp đặt LiDAR $0{,}03\text{ m}$ về phía sau tâm robot).*

---

## 3. Bản đồ lưới chiếm dụng (*Occupancy Grid*)

Mỗi hạt giữ một bản đồ lưới *log-odds* kích thước $480 \times 480$ ô, độ phân giải $0{,}025\text{ m/ô}$ (phủ $12 \times 12\text{ m}$, tức $\pm 6\text{ m}$ quanh điểm xuất phát).

Biểu diễn *log-odds* của xác suất chiếm dụng $p$:

$$
l = \ln\left(\frac{p}{1 - p}\right), \quad l_t(c) = l_{t-1}(c) + l_{\text{đo}}(c)
$$

* **Duyệt tia Bresenham:** Các ô trống dọc theo tia (đến trước điểm chạm 1 ô) cộng $L_{\text{FREE}} = -0{,}40$; ô chứa điểm chạm cộng $L_{\text{OCC}} = +0{,}85$; tia không chạm (vô cực hoặc vượt $2{,}5\text{ m}$) chỉ đánh dấu trống.
* **Giới hạn & phân loại:** Giá trị *log-odds* bị chặn trong $[-4;\ +4]$.
  * Vật cản: $L > 0{,}6$
  * Trống: $L < -0{,}3$
  * Chưa biết: $-0{,}3 \le L \le 0{,}6$
* **Cơ chế bảo vệ tường (chống "ăn mòn"):**
  * Ô có $L > 1{,}6$ được coi là tường chắc chắn: không bao giờ bị xóa và chặn tia vẽ trống đi xuyên qua.
  * Ô có $L > 0{,}6$ chỉ nhận $20\%$ bằng chứng "trống".
* **Xử lý thân robot & tia sát tường:** Các ô nằm trọn trong thân robot được đặt là trống. Tia vô cực kẹp giữa hai tia ngắn được coi là vật cản rất gần ($< 0{,}12\text{ m}$), không vẽ trống.

---

## 4. Thuật toán FastSLAM dạng lưới

Bài toán SLAM đầy đủ được biểu diễn dưới dạng xác suất:

$$
p(x_{1:t}, m \mid z_{1:t}, u_{1:t}) = p(x_{1:t} \mid z_{1:t}, u_{1:t}) \prod_{j=1}^{M} p(m_j \mid x_{1:t}, z_{1:t})
$$

Trong bản cài đặt LiDAR 2D trên Webots, nhóm sử dụng **FastSLAM dạng lưới** với $N = 30$ hạt, cập nhật mỗi $3$ bước mô phỏng ($96\text{ ms}$). Mỗi hạt giữ một tư thế $(x, y, \theta)$ và một bản đồ lưới chiếm dụng riêng.

### 4.1 Dự đoán chuyển động

Áp dụng chuyển động đo được từ encoder kèm nhiễu ngẫu nhiên riêng cho từng hạt:

* **Nhiễu quãng đường:** $5\%$ quãng đường $+ 1\text{ mm}$.
* **Nhiễu góc:** $12\%$ góc quay $+ 0{,}002\text{ rad}$ (đặt lớn hơn vì trượt bánh xảy ra chủ yếu khi xoay).

### 4.2 Khớp vòng quét (*Scan Matching*) với Trường khả năng (*Likelihood Field*)

Trước khi tính trọng số, tư thế từng hạt được tinh chỉnh bằng cách khớp vòng quét LiDAR (dùng $1/4$ số tia) với bản đồ của chính hạt đó. Khả năng của điểm quét thứ $k$ cách bức tường gần nhất một khoảng $d_k$:

$$
p(z_k \mid x, m) = (1 - z_{\text{rand}})\exp\left(-\frac{d_k^2}{2\sigma_{\text{hit}}^2}\right) + z_{\text{rand}}
$$

với $\sigma_{\text{hit}} = 0{,}03\text{ m}$ và $z_{\text{rand}} = 0{,}10$. Hàm điểm được tối ưu bằng **leo đồi** (thử dịch tới/lui/trái/phải và xoay hai chiều): bước ban đầu $2\text{ cm}$ và $0{,}02\text{ rad}$, giảm một nửa khi không cải thiện và dừng khi bước đạt $1\text{ mm}$.

### 4.3 Tính trọng số & Lấy mẫu lại (*Resampling*)

Trọng số hạt $i$ được tích lũy ở dạng logarit:

$$
\ln w_t^{(i)} = \ln w_{t-1}^{(i)} + \gamma \sum_{k=1}^{K} \ln p\left(z_k \mid x_t^{(i)}, m^{(i)}\right)
$$

với hệ số làm mượt $\gamma < 1$ để tránh trọng số quá nhọn do các tia kề nhau không hoàn toàn độc lập. Sau khi chuẩn hóa tổng trọng số bằng $1$, tính số hạt hiệu dụng:

$$
N_{\text{eff}} = \frac{1}{\sum_{i=1}^{N} (w^{[i]})^2}
$$

Khi $N_{\text{eff}} < N/2 = 15$, thực hiện **lấy mẫu lại phương sai thấp** (*low-variance resampling*). Tư thế đầu ra để điều khiển robot là tư thế của hạt có tổng *log-likelihood* cao nhất (chỉ đổi hạt khi có hạt khác tốt hơn rõ rệt), cộng bù odometry giữa hai lần cập nhật.

---

## 5. Khám phá, Phủ kín & Quay về gốc

### 5.1 Khám phá (*Frontier + Dijkstra*) và Phủ kín

* **Frontier:** Ô trống kề ít nhất 2 ô chưa biết; gom cụm liên thông 8 hướng và bỏ các cụm ngắn hơn $0{,}20\text{ m}$.
* **Chọn đích (Dijkstra):** Tính chi phí đường đi trên toàn lưới từ robot. Ô vật cản bị cấm; ô cách tường $< R_{\text{lethal}} = 0{,}13\text{ m}$ bị phạt rất nặng; ô cách tường $< R_{\text{soft}} = 0{,}30\text{ m}$ bị phạt tuyến tính tối đa $8$; ô chưa biết phạt thêm $3$. Điểm số đích cộng thêm $0{,}15\text{ m/rad}$ lệch hướng để ưu tiên đi thẳng.
* **Lập lại đường:** Mỗi $1{,}0\text{ s}$ hoặc ngay khi ô trên đường trở thành vật cản (kiểm tra mỗi $0{,}3\text{ s}$).
* **Phủ kín:** Khi hết *frontier*, tìm các vùng trống cách quỹ đạo tâm $\ge 0{,}22\text{ m}$, liên thông 4 hướng và diện tích $\ge 0{,}04\text{ m}^2$ để đi tới.
* **Kết thúc:** Khi hết cả *frontier* lẫn vùng chưa đi qua, robot quay thêm 1 vòng xác nhận rồi chuyển sang `HOME`.


* **Đích:** $(0, 0)$ trong hệ tọa độ thế giới, hướng cuối $0\text{ rad}$.
* **Thuật toán $A^*$:** Đánh giá theo $f(n) = g(n) + h(n)$ với heuristic *octile*:

$$
h = \max(\Delta x, \Delta y) + (\sqrt{2} - 1)\cdot \min(\Delta x, \Delta y)
$$

* **Kéo căng đường (làm mượt):** Giảm hệ số phạt gần tường còn $0{,}3$, giữ nguyên vùng cấm $R_{\text{lethal}}$, nối thẳng các điểm nhìn thấy nhau sao cho mọi điểm cách tường tối thiểu $R_{\text{lethal}} + 0{,}05 = 0{,}18\text{ m}$.
* **Điều kiện tới nơi:** Cách gốc $< 0{,}03\text{ m}$, xoay về hướng $0\text{ rad}$ (sai số $< 0{,}03\text{ rad}$, tối đa $8\text{ s}$), lưu `map.pgm` và dừng (`DONE`).

### 5.3 Bám đường (*Pure Pursuit*) & Xử lý vật cản gần

Robot nhắm tới điểm trên đường cách $0{,}25\text{ m}$ với sai lệch góc $e$:

* Nếu $|e| > 0{,}9\text{ rad}$: quay tại chỗ ($\omega = \pm 1{,}2\text{ rad/s}$).
* Ngược lại:

$$
v = 0{,}15 \cos(e)\text{ (m/s)}, \quad \omega = 2{,}2\,e\text{ (rad/s)}, \quad |\omega| \le 1{,}6\text{ rad/s}
$$

* **Tránh vật cản gần:** Dùng trực tiếp dữ liệu LiDAR 32 ms. Giảm tốc khi khoảng trống phía trước $< 0{,}20\text{ m}$, dừng tiến khi $< 0{,}04\text{ m}$.
* **Thoát kẹt:** Kích hoạt khi có lệnh tiến nhưng $3\text{ s}$ đi chưa được $0{,}06\text{ m}$, hoặc $8\text{ s}$ không dịch chuyển quá $0{,}10\text{ m}$, hoặc có điểm LiDAR phía trước gần tâm hơn $0{,}12\text{ m}$. Quy trình: lùi $0{,}8\text{ s}$ ($0{,}08\text{ m/s}$) $\rightarrow$ quay về hướng thoáng nhất (tối đa $3\text{ s}$) $\rightarrow$ tiến $0{,}8\text{ s}$ ($0{,}10\text{ m/s}$). Mỗi đích thoát kẹt tối đa $2$ lần rồi đưa vào danh sách đen (bán kính $0{,}25\text{ m}$).