# Architecture

File này mô tả kiến trúc dự án

## Cấu trúc src/

Cấu trúc giả định, không là bản cuối cùng.

```text
project/
│
├── app/
│   ├── ui.py           # toàn bộ logic ui của app, bao gồm cả renderer
│   ├── map_view.py     # phần bản đồ
│   ├── result.py       # phần bản đồ kết quả thu được + chỉ số CR (colored rate)
│   └── conn.py         # connection tới core/
│
├── core/
│   ├── environment.py
│   ├── map_generator.py
│   ├── robot.py
│   ├── sensors.py
│   └── simulator.py
│
├── slam/
│   ├── fastslam.py
│   ├── particle.py
│   ├── motion_model.py
│   ├── measurement_model.py
│   ├── landmark.py
│   ├── ekf.py
│   └── data_association.py
│
├── exploration/
│   ├── explorer.py
│   └── path_planning.py
│
├── config.py
│
└── main.py
```

## Tech-stack

- PySide6
- Linux

## Mô tả chương trình

### Core

- Map(): bộ sinh bản đồ ngẫu nhiên
- Update(): update trạng thái robot
- Render(): hiển thị trạng thái robot
- Reset(): set trạng thái robot về mặc định
- Slam(): áp dụng thuật toán, bao gồm cả vẽ lại bản đồ Draw()
- Draw(): vẽ bản đồ mà robot khám phá
- Test(): áp dụng quy tắc kiểm thử

### Chi tiết

#### Map()

- Bản đồ sinh ra là ngẫu nhiên, bao gồm 3 thành phần chính: `giới hạn`, `vật cản` và `ô trống`
- Giới hạn: là phần giới hạn bản đồ sinh ra, thể hiện bởi `kích thước` và `đường biên`
    + Kích thước: quy định số ô sinh ra theo chiều rộng và chiều dài
    + Đường biên: quy định giới hạn về phần nhìn của bản đồ, là quy tắc tương đương `vật cản` ở góc nhìn của robot
- Vật cản: là phần không cho robot đi qua, đánh dấu bằng `màu đen`, quy tắc đơn giản là nếu có `ô trống` mà được `bao` bởi `vật cản` thì `ô trống` sẽ trở thành `vật cản`
- Ô trống: là phần cho phép robot đi qua, đánh dấu bằng `màu trắng`
- Màu sắc:
    + Màu trắng: phần cho robot đi qua
    + Màu đen: phần không cho robot đi qua
    + Màu xanh lá cây: phần robot `đã` đi qua

##### Quy tắc sinh bản đồ

- `Bản đồ` là tập hợp các `lưới` (`grid`), tạo thành 1 hình chữ nhật
- `Giới hạn` bao gồm `x` ô theo chiều dài và `y` ô theo chiều rộng, ví dụ

```text
+------+
|      | là 1 bản đồ dài 6 rộng 1
+------+
```

- Diện tích `vật thể` trong `bản đồ` được tính bằng cách đếm số `lưới`/`ô` của `vật thể` đó
- `Vật cản` được sinh ngẫu nhiên sao cho tổng diện tích của nó chiếm không quá `40%` bản đồ
- Kiểm tra hợp lệ: bản đồ hợp lệ nếu **số** `ô trắng` bị bao quanh bởi `ô đen` là `0`
- Các thực hiện:
    + Đầu tiên sinh bản đồ toàn các `ô trống`, tức là được đánh dấu toàn màu trắng
    + Sinh ra `vật cản`, gồm các ô đen, nằm ngẫu nhiên và rải rác khắp `bản đồ`, số `vật cản` sinh ra ở đợt này gọi là `số vật cản sơ cấp`
    + `Số vật cản sơ cấp` không được quá `20%` `tổng số ô` của bản đồ
    + Đợt 2: từ các `vật cản` ở đợt 1, tìm tất cả những `ô trắng` nằm gọn trong `ô đen`, chuyển tất cả ô này thành `ô đen`. Gọi tất cả số ô đen ở đợt này là `số vật cản thứ cấp`, số `vật cản` này không được vượt quá `40%` `tổng số ô` của bản đồ
    + Xóa bỏ bản đồ và sinh bản đồ mới, nếu như bước trước thất bại, sau đó lặp lại đúng quy trình


#### Update()

##### Về robot

- Hướng: robot sẽ có 1 hướng chính
- Di chuyển: robot di chuyển theo `hướng`
- Phạm vi di chuyển: mỗi bước di chuyển, di chuyển theo `hướng` đúng 1 ô
- 
