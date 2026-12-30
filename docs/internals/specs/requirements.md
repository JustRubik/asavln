# Requirements — Hệ thống SLAM xe tự hành (`Bao_cao_SLAM (1).pdf`)

Tài liệu yêu cầu và chỉ tiêu nghiệm thu được cập nhật, đối chiếu chéo trực tiếp với báo cáo `Bao_cao_SLAM (1).pdf`.

---

## 1. Mục tiêu & Phạm vi

* Cụ thể hóa bài toán SLAM qua kịch bản **robot hút bụi tự hành** trong nhà: tự dựng bản đồ, tự khám phá và phủ kín vùng trống, tránh vật cản và tự quay về trạm sạc tại gốc tọa độ $(0, 0)$.
* Triển khai hoàn toàn trên mô phỏng **Webots R2025a** với môi trường tĩnh $3 \times 3\text{ m}$ gồm tường bao cao $0{,}3\text{ m}$ và $9$ vách ngăn (tệp `2.wbt`).
* Giới hạn phạm vi: tư thế xuất phát biết trước, bản đồ chưa biết; chưa xét vật cản di động, bản đồ nhiều phòng hoặc robot thật.

---

## 2. Yêu cầu phần cứng mô phỏng & Tham số

* \[x\] Robot **TurtleBot3 Burger** vi sai hai bánh ($R = 0{,}033\text{ m}$, $b = 0{,}160\text{ m}$).
* \[x\] Cảm biến **LiDAR 2D LDS-01** (360 tia/vòng, tầm đo tối thiểu $0{,}12\text{ m}$, tối đa $3{,}50\text{ m}$).
* \[x\] Vận tốc giới hạn: tối đa $0{,}15\text{ m/s}$ (tuyến tính) và $1{,}6\text{ rad/s}$ (góc).
* \[x\] Bước thời gian mô phỏng $32\text{ ms}$; FastSLAM cập nhật mỗi $96\text{ ms}$.

---

## 3. Yêu cầu thuật toán FastSLAM & Lập bản đồ

* \[x\] Cài đặt **FastSLAM dạng lưới** với $30$ hạt, mỗi hạt có tư thế và bản đồ lưới *log-odds* $480 \times 480$ ô ($0{,}025\text{ m/ô}$).
* \[x\] Áp dụng *scan matching* (leo đồi trên *likelihood field*, $\sigma_{\text{hit}} = 0{,}03\text{ m}$, $z_{\text{rand}} = 0{,}10$).
* \[x\] Lấy mẫu lại phương sai thấp khi $N_{\text{eff}} < N/2 = 15$.
* \[x\] Có cơ chế bảo vệ tường ($L > 1{,}6$ không xóa và chặn tia; $L > 0{,}6$ giảm $80\%$ bằng chứng trống).
* \[x\] Không dùng vị trí thật (Supervisor) trong vòng lặp định vị và điều khiển.

---

## 4. Yêu cầu khám phá, Phủ kín & Quay về gốc

* \[x\] Tự động khám phá theo cụm *frontier* (loại cụm $< 0{,}20\text{ m}$) kết hợp *Dijkstra* có phạt gần tường.
* \[x\] Tự động chuyển sang phủ kín vùng trống chưa đi qua ($COVER\_R = 0{,}22\text{ m}$, diện tích $\ge 0{,}04\text{ m}^2$) khi hết *frontier*.
* \[x\] Phát hiện kẹt và tự động thoát kẹt (lùi, quay hướng thoáng, tiến; danh sách đen sau 2 lần).
* \[x\] Quay về gốc $(0, 0)$ bằng $A^*$ (*octile heuristic*), làm mượt đường cách tường $\ge 0{,}18\text{ m}$ và xoay về hướng $0\text{ rad}$.

---

## 5. Kết quả thực nghiệm & Tiêu chí đánh giá (Từ báo cáo PDF)

Trên bản đồ chuẩn $3 \times 3\text{ m}$ (9 vách ngăn, diện tích trống thật $\approx 8{,}39\text{ m}^2$), trong lần chạy hoàn chỉnh **$271{,}6\text{ s}$** ($29{,}25\text{ m}$):

| Tiêu chí | Odometry thô | FastSLAM | Mục tiêu / Ghi chú |
| :--- | :---: | :---: | :--- |
| **RMSE vị trí** | $0{,}88\text{ m}$ | **$0{,}013\text{ m}$** | Giảm \~65 lần |
| **Sai số vị trí trung bình** | $0{,}71\text{ m}$ | **$0{,}013\text{ m}$** | Không tích lũy theo thời gian |
| **Sai số vị trí lớn nhất** | $1{,}90\text{ m}$ | **$0{,}024\text{ m}$** | — |
| **Sai số hướng TB / Max** | $23{,}8^\circ / 45{,}6^\circ$ | **$0{,}29^\circ / 1{,}78^\circ$** | — |
| **Độ phủ bản đồ** | — | **$94{,}9\%$** | $7{,}97 / 8{,}39\text{ m}^2$ |
| **Ô vật cản lệch $\le 5\text{ cm}$** | — | **$99{,}0\%$** | $2406 / 2431$ ô (TB $1{,}00\text{ cm}$) |
| **Mặt tường thật phát hiện** | — | **$100\%$** | $975$ ô mặt tường |
| **Độ phủ quỹ đạo ($R=0{,}22\text{ m}$)** | — | **$94{,}9\%$** | Thân robot ($0{,}105\text{ m}$): $67{,}9\%$ |
| **Sai số khi về gốc (vị trí thật)** | — | **$3{,}8\text{ cm}$; $1{,}8^\circ$** | Theo FastSLAM: $3{,}0\text{ cm}$ |
| **Thời gian xử lý FastSLAM** | — | **$31{,}3\text{ ms/lần}$** | Lớn nhất $42{,}0\text{ ms}$ ($2807$ lần cập nhật, $17$ lần lấy mẫu lại) |
| **Số lần kẹt** | — | **$1$ lần** | Đã tự thoát được |