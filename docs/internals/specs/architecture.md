# Architecture — Hệ thống mô phỏng SLAM (`fastslam_controller.c` & `asavln`)

Tài liệu này mô tả kiến trúc hệ thống thực tế theo báo cáo `Bao_cao_SLAM (1).pdf` (triển khai chính trên **Webots R2025a** bằng ngôn ngữ C).

---

## 1. Phần mềm & Môi trường

* **Nền tảng mô phỏng chính:** Webots R2025a với robot **TurtleBot3 Burger** và cảm biến **LiDAR 2D LDS-01**.
* **Bộ điều khiển chính:** `fastslam_controller.c` (ngôn ngữ C), chạy theo bước thời gian mô phỏng $32\text{ ms}$.
* **Công cụ phụ trợ / trực quan hóa:** Python (phân tích dữ liệu, vẽ biểu đồ, và mô phỏng đối chứng `asavln`).
* **Quản lý mã nguồn:** Git / GitHub.

---

## 2. Kiến trúc 5 khối chức năng của bộ điều khiển

| Khối chức năng | Thuật toán | Đầu vào | Đầu ra | Chu kỳ |
| :--- | :--- | :--- | :--- | :--- |
| **1. Định vị & Lập bản đồ** | FastSLAM dạng lưới (30 hạt) | Encoder hai bánh, LiDAR LDS-01 | Tư thế $(x, y, \theta)$, bản đồ lưới *log-odds* | $96\text{ ms}$ (mỗi 3 bước) |
| **2. Tìm vùng chưa khám phá** | Frontier + Dijkstra | Tư thế, bản đồ | Điểm đến & đường đi khám phá/phủ kín | $1{,}0\text{ s}$ (kiểm tra cản $0{,}3\text{ s}$) |
| **3. Tìm đường về gốc** | $A^*$ (octile) + kéo căng đường | Tư thế, bản đồ | Đường về gốc $(0, 0)$ | $1{,}0\text{ s}$ hoặc khi bị chắn |
| **4. Bám đường** | Pure Pursuit | Đường đi, tư thế | Vận tốc $(v, \omega)$ $\rightarrow (\omega_l, \omega_r)$ | $32\text{ ms}$ |
| **5. Xử lý vật cản gần** | Luật khoảng cách + thoát kẹt | Dữ liệu LiDAR trực tiếp | Vận tốc đã giảm / lệnh thoát kẹt | $32\text{ ms}$ |

> **Lưu ý về Supervisor:** Vị trí thật từ Supervisor của Webots **không** tham gia vào định vị hay điều khiển; nó chỉ được đọc 1 lần khi xuất phát để đồng bộ hệ trục và ghi log để chấm sai số.

---

## 3. Máy trạng thái (Finite State Machine)

Bộ điều khiển vận hành qua 7 trạng thái chính:

1. **`SPIN` (Quay quan sát):** Quay 1 vòng tại chỗ khi bắt đầu (hoặc khi hết mục tiêu để kiểm tra lại).
2. **`EXPLORE` (Khám phá):** Bám đường tới cụm *frontier* hoặc vùng trống chưa phủ kín do Dijkstra chọn.
3. **`R_BACK` / `R_TURN` / `R_FWD` (Thoát kẹt):** Lùi $\rightarrow$ quay về hướng thoáng nhất $\rightarrow$ tiến một đoạn ngắn, sau đó quay về trạng thái trước đó (`EXPLORE` hoặc `HOME`).
4. **`HOME` (Về gốc):** Bám đường $A^*$ đã làm mượt để quay về gốc $(0, 0)$. Nếu phải thoát kẹt quá $5$ lần khi về gốc thì dừng hẳn.
5. **`ALIGN` (Chỉnh hướng):** Xoay tại chỗ về hướng $0\text{ rad}$ khi cách gốc $< 0{,}03\text{ m}$.
6. **`DONE` (Hoàn thành):** Lưu bản đồ cuối `map.pgm` và dừng robot.

---

## 4. Tệp dữ liệu đầu ra (Logs & Artifacts)

Trong quá trình chạy, `fastslam_controller.c` xuất ra các tệp:

* **`pose.csv`:** Lưu chuỗi thời gian gồm quỹ đạo thật (ground truth), odometry thô và tư thế ước lượng FastSLAM (trong lần chạy chuẩn thu được 8490 mẫu).
* **`scan.csv`:** Ghi lại các vòng quét LiDAR mỗi 5 bước mô phỏng (1702 lần quét).
* **`map.pgm`:** Bản đồ lưới của hạt tốt nhất theo định dạng PGM P2 (`0` = vật cản, `254` = trống, `205` = chưa biết), xuất mỗi $30\text{ s}$ và khi kết thúc.

---

## 5. Vòng điều khiển chính (`main()`)

```text
1. Đọc vị trí xuất phát (1 lần), hiệu chuẩn chiều quét LiDAR (quay ~0.6 rad); state = SPIN
2. Lặp mỗi bước 32 ms:
   ├── Đọc encoder, cập nhật odometry
   ├── Đọc LiDAR; mỗi 3 bước (96 ms) chạy FastSLAM
   ├── Xử lý state (SPIN / EXPLORE / R_BACK-R_TURN-R_FWD / HOME / ALIGN / DONE)
   ├── Gửi (v, w) đã quy đổi ra tốc độ góc hai bánh tới động cơ
   └── Ghi pose.csv, scan.csv (mỗi 5 bước), map.pgm (mỗi 30 s)
```