# Cánh tay robot 5-DOF (+ tay kẹp) điều khiển qua Wi-Fi

Code MicroPython cho cánh tay robot 5 bậc tự do tích hợp ngàm kẹp dùng ESP32-S3, mạch mở rộng PCA9685, màn hình OLED 1.3" SH1106 và công tắc dừng khẩn cấp.

## Tính năng
- ESP32-S3 tự phát Wi-Fi (Access Point) và chạy Web/WebSocket Server ở cổng 80.
- Điều khiển 6 kênh RC Servo (5 khớp + 1 tay kẹp) bằng thanh trượt trên trình duyệt điện thoại/máy tính, có 3 mức tốc độ (Chậm / Vừa / Nhanh).
- Lưu vĩnh viễn danh sách bước vào Flash (`/steps.json`) và chạy tự động theo chế độ Lần lượt hoặc Cùng lúc.
- Quỹ đạo hình thang giới hạn vận tốc – gia tốc (phanh mềm) và lệch pha PWM giúp cánh tay chạy êm, chống sụt áp.
- Dừng khẩn cấp tức thì bằng công tắc bập bênh phần cứng (`GPIO 1`) hoặc nút trên Web, đồng bộ hiển thị lên màn hình OLED 1.3" SH1106.

## Sơ đồ chân

| Linh kiện | Chân ESP32-S3 |
|---|---|
| PCA9685 SDA, SCL (`I2C0`, 400 kHz) | GPIO 7, GPIO 6 |
| OLED 1.3" SH1106 SDA, SCL (`I2C1`, 200 kHz) | GPIO 4, GPIO 5 |
| Công tắc bập bênh E-Stop (`PULL_UP`) | GPIO 1 (chân còn lại nối GND) |
| Nguồn logic VCC (PCA9685 & OLED) | 3V3 (chung 1 chân) |
| Nguồn tổ ong DC 5V – 10A | Chân 5V ESP32-S3 & cọc V+ PCA9685 (chung GND) |

## Cách dùng
1. Nạp firmware MicroPython cho ESP32-S3.
2. Chép đủ 5 file `boot.py`, `pca9685.py`, `sh1106.py`, `main.py`, `index.html` vào ESP32-S3 (bằng Thonny hoặc `mpremote`).
3. Khởi động lại ESP32-S3, kết nối điện thoại/máy tính vào Wi-Fi `RobotArm_5DOF` (mật khẩu `12345678`).
4. Mở trình duyệt và truy cập địa chỉ `http://192.168.4.1`.
