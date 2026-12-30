# Terminology — Hệ thống SLAM (`Bao_cao_SLAM (1).pdf` & `asavln`)

> Bảng thuật ngữ, ký hiệu và chữ viết tắt thống nhất, đối chiếu trực tiếp với báo cáo `Bao_cao_SLAM (1).pdf`.

---

## 1. Thuật ngữ & Chữ viết tắt chính

| Thuật ngữ / Ký hiệu | Ý nghĩa |
| :--- | :--- |
| **SLAM** | *Simultaneous Localization and Mapping* — định vị và lập bản đồ đồng thời. |
| **FastSLAM** | Thuật toán SLAM dùng bộ lọc hạt Rao-Blackwellized; trong đề tài sử dụng biến thể **FastSLAM dạng lưới** với $N = 30$ hạt. |
| **LiDAR** | *Light Detection and Ranging* — cảm biến đo khoảng cách bằng laser (trên mô phỏng dùng LDS-01 2D $360^\circ$). |
| **Encoder** | Cảm biến đo góc quay của bánh xe trái/phải. |
| **Odometry** | Ước lượng vị trí bằng cách cộng dồn chuyển động từ hai bánh xe (dễ bị trôi sai số khi trượt bánh). |
| **Occupancy Grid** | Bản đồ lưới chiếm dụng — chia không gian thành các ô vuông nhỏ ($480 \times 480$ ô, $0{,}025\text{ m/ô}$). |
| **Log-odds ($L$)** | Logarit của tỉ số giữa xác suất có và không có vật cản: $l = \ln(p / (1-p))$. |
| **Scan Matching** | Khớp vòng quét LiDAR hiện tại với bản đồ đang có của từng hạt bằng thuật toán leo đồi. |
| **Likelihood Field** | Trường khả năng — mô hình chấm điểm phép đo LiDAR dựa trên khoảng cách $d_k$ tới bức tường gần nhất. |
| **Frontier** | Ranh giới giữa vùng trống đã biết và vùng chưa biết (mục tiêu khám phá). |
| **Loop Closure** | Khép vòng — nhận diện nơi đã đi qua để xóa sai số tích lũy *(hiện chương trình chưa tích hợp riêng)*. |
| **Pure Pursuit** | Thuật toán bám đường bằng cách nhắm tới một điểm trên quỹ đạo cách robot một khoảng nhìn trước ($0{,}25\text{ m}$). |
| **RMSE** | *Root Mean Square Error* — căn trung bình bình phương sai số vị trí. |
| **$(x, y, \theta)$** | Tư thế của robot: tọa độ vị trí và góc hướng. |
| **$(v, \omega)$** | Vận tốc tiến (tuyến tính) và vận tốc góc của robot. |
| **$R, b$** | Bán kính bánh xe ($0{,}033\text{ m}$) và khoảng cách giữa hai bánh ($0{,}160\text{ m}$). |
| **$N, N_{\text{eff}}$** | Tổng số hạt ($30$) và số hạt hiệu dụng $N_{\text{eff}} = 1 / \sum (w^{[i]})^2$. |

---

## 2. Phân biệt nhanh các khái niệm

* **Odometry vs FastSLAM:** Odometry chỉ cộng dồn encoder (RMSE $0{,}88\text{ m}$, sai số lớn nhất $1{,}90\text{ m}$); FastSLAM kết hợp odometry + LiDAR + khớp vòng quét (RMSE $0{,}013\text{ m}$, sai số lớn nhất $0{,}024\text{ m}$).
* **Khám phá (*Frontier*) vs Phủ kín (*Coverage*):** Khám phá dùng Dijkstra đi tới biên giữa vùng trống và vùng chưa biết để vẽ xong bản đồ ($68{,}5\text{ s}$); phủ kín đi qua các vùng trống mà thân robot chưa tiếp cận ($COVER\_R = 0{,}22\text{ m}$).
* **Bản đồ lưới *log-odds* vs `map.pgm`:** Trong bộ nhớ, mỗi hạt lưu ma trận số thực *log-odds* bị chặn trong $[-4; +4]$; khi xuất ra `map.pgm`, bản đồ của hạt tốt nhất được quy đổi thành ảnh xám P2 (`0` = tường, `254` = trống, `205` = chưa biết).