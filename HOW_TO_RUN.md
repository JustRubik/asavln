# How to Run — Webots Workflow

Hướng dẫn chạy mô phỏng **FastSLAM dạng lưới** với robot **TurtleBot3 Burger** trên **Webots R2025a** (bộ điều khiển `my_controller_1.c`), đối chiếu theo báo cáo [Bao_cao_SLAM (1).pdf]("docs/internals/final/Bao_cao_SLAM (1).pdf").

---

## 1. Yêu cầu môi trường

* **Webots:** Phiên bản **R2025a** (đã cài sẵn mô hình `TurtleBot3Burger` và cảm biến `LDS-01`).
* **Trình biên dịch C:** `gcc` / `make` (Webots tự động gọi khi build controller C).
* **Python 3.x (tùy chọn):** Dùng để chạy script phân tích dữ liệu và vẽ lại biểu đồ từ các tệp log đầu ra.

---

## 2. Chạy mô phỏng trên Webots

1. **Mở dự án trong Webots:**

   * Khởi động **Webots R2025a**.
   * Chọn `File` $\rightarrow$ `Open World...` và mở tệp thế giới mô phỏng **`2.wbt`** (sàn $3 \times 3\text{ m}$ gồm tường bao cao $0{,}3\text{ m}$ và $9$ vách ngăn).

2. **Kiểm tra & Biên dịch bộ điều khiển (`fastslam_controller.c`):**

   * Trong cửa sổ *Text Editor* của Webots, mở tệp `fastslam_controller.c` nằm trong thư mục `controllers/fastslam_controller/`.
   * Nhấn **Build** (hoặc `Ctrl + B`) để biên dịch mã nguồn C. Đảm bảo không có lỗi biên dịch.
   * Trên cây cảnh (*Scene Tree*), kiểm tra nút robot `TurtleBot3Burger` đã gán `controller` là `fastslam_controller` và `supervisor` được bật (chỉ dùng để đọc vị trí xuất phát 1 lần và ghi *ground truth* chấm sai số).

3. **Chạy mô phỏng:**

   * Nhấn nút **Play** (hoặc `Ctrl + 2` để chạy nhanh / *Fast mode*) trên thanh công cụ Webots.
   * Chu trình hoạt động tự động của robot:
     1. **Khởi động & Hiệu chuẩn:** Đọc vị trí xuất phát tại $(0, 0)$, quay \~`0.6 rad` để xác định chiều quét LiDAR.
     2. **`SPIN`:** Quay 1 vòng quan sát xung quanh.
     3. **`EXPLORE`:** Tự động khám phá theo cụm *Frontier* + *Dijkstra*, sau đó phủ kín vùng trống chưa đi qua ($COVER\_R = 0{,}22\text{ m}$) và tự thoát kẹt nếu cần.
     4. **`HOME` $\rightarrow$ `ALIGN` $\rightarrow$ `DONE`:** Tìm đường ngắn nhất về gốc $(0, 0)$ bằng $A^*$ (đã kéo căng làm mượt), xoay về hướng $0\text{ rad}$, lưu bản đồ cuối và dừng.

---

## 3. Các tệp dữ liệu đầu ra

Sau khi kết thúc (hoặc trong quá trình chạy), bộ điều khiển sẽ xuất các tệp sau trong thư mục làm việc của controller:

* **`pose.csv`:** Lưu theo thời gian vị trí thật (*ground truth*), *odometry* thô và tư thế ước lượng của *FastSLAM*.
* **`scan.csv`:** Lưu dữ liệu vòng quét LiDAR mỗi $5$ bước mô phỏng.
* **`map.pgm`:** Bản đồ lưới *log-odds* của hạt tốt nhất (định dạng PGM P2: `0` = vật cản, `254` = trống, `205` = chưa biết), được cập nhật mỗi $30\text{ s}$ và khi về tới `DONE`.

---

## 4. Chạy script Python phân tích kết quả (tùy chọn)

Nếu bạn muốn chạy các công cụ Python để vẽ lại biểu đồ quỹ đạo, sai số RMSE hoặc độ phủ từ `pose.csv` và `map.pgm`:

```bash
cd <your_project_path>

# Tạo môi trường ảo (nếu chưa có .venv/)
python -m venv .venv

# Kích hoạt môi trường ảo
# Linux:
source .venv/bin/activate
# Windows (PowerShell):
.venv\Scripts\Activate.ps1

# Cài đặt thư viện cần thiết (nếu có pyproject.toml)
pip install --upgrade pip
pip install -e .

# Chạy chương trình Python
python src/main.py
```

Thoát môi trường ảo khi xong:

```bash
deactivate
```
