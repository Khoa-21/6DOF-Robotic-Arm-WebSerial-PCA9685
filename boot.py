# ========================================================
#   boot.py — Khởi động WiFi Access Point cho ESP32-S3
# ========================================================
import network
import time

# Tắt Station mode (kết nối WiFi ngoài)
sta = network.WLAN(network.STA_IF)
sta.active(False)

# Bật Access Point (ESP32 tự phát WiFi)
ap = network.WLAN(network.AP_IF)
ap.active(True)

# Cấu hình tên WiFi và mật khẩu (tự động chuẩn WPA2)
ap.config(essid="RobotArm_5DOF", password="12345678")

# Đợi WiFi sẵn sàng
while not ap.active():
    time.sleep(0.1)

# ESP32 mặc định sẽ phát tại IP: 192.168.4.1
ip_esp = ap.ifconfig()[0]

print("=" * 50)
print("  KHOI TAO WIFI THANH CONG!")
print(f"  Ten WiFi : RobotArm_5DOF")
print(f"  Mat khau : 12345678")
print(f"  Dia chi IP: http://{ip_esp}")
print("=" * 50)