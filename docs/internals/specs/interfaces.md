# Interfaces

Giao diện, cách giao tiếp giữa các thành phần trong `project`

## Convention

### PySide6

- Các thành phần được khai báo dưới dạng 1 `dict`, gồm tên của thành phần là tên của `dict`, tên các thành phần con và giá trị của nó.

```text
button = {
    "buttonA": 10,
    "buttonB": 2.5,
    "buttonC": "hello world"
}

# Lấy button
button["buttonA"]
```
