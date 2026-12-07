# ========================================================
#   main.py — Điều khiển Robot 5DOF (+ Tay Kẹp) qua WiFi WebSocket
# ========================================================
# File chính chạy trên ESP32-S3 (MicroPython).
#
# Luồng hoạt động:
#   1. boot.py phát WiFi → điện thoại/máy tính kết nối
#   2. main.py khởi động:
#      a) Web Server (HTTP port 80) phục vụ giao diện index.html
#      b) WebSocket Server (ws://192.168.4.1/ws) nhận lệnh real-time
#      c) Vòng lặp điều khiển servo nội suy có giới hạn vận tốc - gia tốc (50Hz/20ms)
#      d) Tác vụ cập nhật màn hình OLED 1.3" bất đồng bộ từng trang (không gây khựng)
#
# Giao thức WebSocket:
#   - Lệnh 1 khớp:    "S1:090"               → Thanh 1 (Đế Xoay) quay tới 90°
#   - Lệnh đồng bộ:   "P:90,110,80,90,90,60" → Cập nhật đồng thời cả 6 khớp
#   - Lệnh tốc độ:    "SPD:TB"               → Chọn mức tốc độ (CHAM / TB / NHANH)
#   - Dừng khẩn cấp:  "STOP" / "RESUME"      → Khóa cứng tại chỗ / Mở khóa điều khiển tiếp
#   - Đồng bộ lúc mở: "INIT_ANGLES:..."      → Đồng bộ góc thanh trượt lên OLED (không quay servo)
#   - Lưu bước:       "SAVE_STEPS:[...]"     → Lưu vĩnh viễn danh sách bước vào Flash (/steps.json)
#
# Phần cứng nối dây ESP32-S3:
#   [PCA9685 - I2C0 (400kHz)]
#     ESP32-S3 GPIO 7 (SDA)  → Shield SDA
#     ESP32-S3 GPIO 6 (SCL)  → Shield SCL
#     ESP32-S3 3V3           → Shield 5V (logic 3.3V cho chip PCA9685)
#     ESP32-S3 GND           → Shield GND (Mass chung)
#     Shield Domino          → Nguồn ngoài 5V (cấp riêng cho servo)
#   [OLED 1.3" SH1106 (1.30" IIC V2.2) - I2C1 (200kHz)]
#     ESP32-S3 GPIO 4 (SDA)  → OLED SDA (chân 4)
#     ESP32-S3 GPIO 5 (SCL)  → OLED SCK (chân 3)
#     ESP32-S3 3V3           → OLED VCC (chân 1)
#     ESP32-S3 GND           → OLED GND (chân 2)
#   [Công tắc bập bênh ON/OFF (Hardware E-Stop)]
#     ESP32-S3 GPIO 1        → 1 chân công tắc (dùng trở kéo lên PULL_UP nội)
#     ESP32-S3 GND           → Chân còn lại của công tắc
# ========================================================

import machine
import time
import math
import uasyncio as asyncio
import json
import gc

from pca9685 import PCA9685
try:
    import sh1106
except ImportError:
    sh1106 = None


# ================================================================
#   PHẦN 1: CẤU HÌNH PHẦN CỨNG
# ================================================================

# --- Chân I2C trên ESP32-S3 ---
# Bus I2C 0: Điều khiển Servo Shield PCA9685
PIN_SDA = 7   # GPIO 7 nối vào SDA của Shield PCA9685
PIN_SCL = 6   # GPIO 6 nối vào SCL của Shield PCA9685

# Bus I2C 1: Điều khiển màn hình OLED 1.3" SH1106
OLED_SDA = 4  # GPIO 4 nối vào SDA của màn hình OLED
OLED_SCL = 5  # GPIO 5 nối vào SCK/SCL của màn hình OLED

# --- Số lượng khớp robot ---
SO_KENH = 6

# --- Ánh xạ kênh PCA9685 ---
# Thanh trượt 1 (Đế Xoay)     → Kênh 5 trên PCA9685
# Thanh trượt 2 (Khớp Vai)    → Kênh 4 trên PCA9685 (đảo chiều)
# Thanh trượt 3 (Khớp Khuỷu)  → Kênh 3 trên PCA9685
# Thanh trượt 4 (Cổ Tay Xoay) → Kênh 2 trên PCA9685
# Thanh trượt 5 (Cổ Tay Gập)  → Kênh 1 trên PCA9685
# Thanh trượt 6 (Tay Kẹp)     → Kênh 0 trên PCA9685
kenhPCA = [5, 4, 3, 2, 1, 0]

# --- Cấu hình đảo chiều ---
# Khớp Vai (index 1) quay ngược → gửi (180 - góc) để đúng chiều
daoChieu = [False, True, False, False, False, False]

# --- Giới hạn góc tối đa an toàn ---
# Khớp Vai: 180° (đã mở rộng hết dải 0-180°)
# Tay Kẹp:  tối đa 123° (chống kẹt nhông)
gocMax = [180, 180, 180, 180, 180, 123]

# --- Dải xung RC servo (micro-giây) ---
# Mỗi servo có dải xung riêng:
#   - Tiêu chuẩn: 500µs (0°) → 2500µs (180°)
#   - Cổ Tay Xoay: 400µs → 2600µs (cần hành trình rộng hơn)
servoMinUs = [500, 500, 500, 400, 500, 500]
servoMaxUs = [2500, 2500, 2500, 2600, 2500, 2500]


# ================================================================
#   PHẦN 2: BIẾN TRẠNG THÁI & LƯU TRỮ FLASH (BƯỚC CHẠY TỰ ĐỘNG)
# ================================================================

FILE_STEPS = "/steps.json"
DEFAULT_WEB_ANGLES = [90, 90, 90, 90, 90, 60]


def _chuan_hoa_buoc(buoc):
    """Chuẩn hóa 1 bước bất kỳ (list hoặc dict) về list 6 góc an toàn."""
    kq = []
    for i in range(SO_KENH):
        if isinstance(buoc, dict):
            val = buoc.get(str(i + 1), buoc.get(i + 1, DEFAULT_WEB_ANGLES[i]))
        elif isinstance(buoc, (list, tuple)) and i < len(buoc):
            val = buoc[i]
        else:
            val = DEFAULT_WEB_ANGLES[i]
        try:
            g = int(round(float(val)))
        except Exception:
            g = DEFAULT_WEB_ANGLES[i]
        kq.append(max(0, min(gocMax[i], g)))
    return kq


def doc_cac_buoc():
    """Đọc danh sách bước tự động đã lưu vĩnh viễn trên Flash."""
    try:
        with open(FILE_STEPS, "r") as f:
            data = json.load(f)
        if isinstance(data, list):
            return [_chuan_hoa_buoc(b) for b in data]
    except Exception:
        pass
    return []


def luu_cac_buoc(danh_sach):
    """Lưu danh sách bước tự động xuống Flash ESP32."""
    global saved_steps
    saved_steps = [_chuan_hoa_buoc(b) for b in danh_sach]
    try:
        with open(FILE_STEPS, "w") as f:
            json.dump(saved_steps, f)
    except Exception as e:
        print(f"Lỗi lưu bước vào Flash: {e}")
    return saved_steps


saved_steps = doc_cac_buoc()

# Góc hiện tại, góc mục tiêu và vận tốc tức thời (nội suy có giới hạn gia tốc)
gocHienTai = [90.0] * SO_KENH  # Vị trí lệnh hiện tại (độ)
gocMucTieu = [90.0] * SO_KENH  # Vị trí mục tiêu (độ)
vanToc     = [0.0] * SO_KENH   # Vận tốc lệnh hiện tại (độ/giây)
daKhoiDong = [False] * SO_KENH # Chưa cấp xung khi mới bật nguồn (giữ an toàn)

# Giới hạn vận tốc & gia tốc cơ sở cho từng khớp (tài liệu MG996/SG90):
#   [Đế xoay, Khớp vai, Khớp khuỷu, Cổ tay xoay, Cổ tay gập, Tay kẹp]
V_MAX_CO_SO = (45.0, 30.0, 35.0, 60.0, 60.0, 70.0)     # độ/giây
A_MAX_CO_SO = (100.0, 60.0, 75.0, 140.0, 140.0, 150.0) # độ/giây²

# Hệ số nhân cho 3 nút tốc độ trên Web:
#   1 = CHẬM  (0.7x vMax, 0.6x aMax) — siêu êm, giảm tải cho vai & khuỷu
#   2 = VỪA   (1.2x vMax, 1.2x aMax) — lướt mượt, đầm tay, cân bằng
#   3 = NHANH (2.2x vMax, 2.4x aMax) — bám sát tay kéo nhưng vẫn hãm mềm chống giật
cheDoTocDo = 2   # Mặc định: Vừa
HE_SO_TOC_DO = {
    1: (0.7, 0.6),
    2: (1.2, 1.2),
    3: (2.2, 2.4),
}

# Thời điểm cập nhật lần trước (tính bằng ms)
thoiGianTruoc = 0

# Danh sách các WebSocket client đang kết nối
ws_clients = []

# Đèn LED trên board ESP32-S3 (thường là GPIO 48 hoặc GPIO 2)
try:
    led = machine.Pin(48, machine.Pin.OUT)  # ESP32-S3-N16R8 dùng GPIO 48
except:
    led = machine.Pin(2, machine.Pin.OUT)   # Fallback GPIO 2

# --- CÔNG TẮC BẬP BÊNH ON/OFF PHẦN CỨNG (GPIO 1) & DỪNG KHẨN CẤP WEB ---
# Đóng mạch (nối GND → mức 0): Khóa an toàn toàn hệ thống (ưu tiên cao hơn Web)
# Ngắt mạch (hở mạch → mức 1): Mở khóa cho phép điều khiển bình thường
PIN_SWITCH = 1
switch_lock = machine.Pin(PIN_SWITCH, machine.Pin.IN, machine.Pin.PULL_UP)
is_locked = False
web_stopped = False


# ================================================================
#   PHẦN 3: KHỞI TẠO PHẦN CỨNG PCA9685
# ================================================================

# Khởi tạo I2C tốc độ cao (400kHz Fast Mode)
i2c = machine.I2C(0, sda=machine.Pin(PIN_SDA), scl=machine.Pin(PIN_SCL), freq=400_000)

pwm = None
pca_ok = False

try:
    thiet_bi = i2c.scan()
    print(f"Thiết bị I2C tìm thấy: {[hex(x) for x in thiet_bi]}")

    if 0x40 not in thiet_bi:
        print("CẢNH BÁO: Không tìm thấy PCA9685 tại địa chỉ 0x40! Kiểm tra dây nối & nguồn servo.")
    else:
        pwm = PCA9685(i2c, dia_chi=0x40)
        pwm.dat_tan_so(50)  # 50Hz cho servo
        pwm.tat_tat_ca()    # Tắt tất cả 16 kênh → đứng yên khi vừa cắm nguồn
        time.sleep_ms(100)
        pca_ok = True
        print("PCA9685 khởi tạo OK — Tất cả kênh đã tắt xung")
except Exception as e:
    print(f"LỖI khởi tạo PCA9685 (vẫn tiếp tục bật OLED & Web): {e}")
    pwm = None
    pca_ok = False

# --- Khởi tạo màn hình OLED 1.3" (SH1106 trên bus I2C 1 riêng) ---
oled = None
oled_last_snapshot = None
oled_force = True

if sh1106 is not None:
    try:
        time.sleep_ms(50)  # Chờ màn hình OLED ổn định nguồn sau khi bật điện
        i2c_oled = machine.I2C(1, sda=machine.Pin(OLED_SDA), scl=machine.Pin(OLED_SCL), freq=200_000)
        thiet_bi_oled = i2c_oled.scan()
        print(f"Thiết bị I2C1 (OLED) tìm thấy: {[hex(x) for x in thiet_bi_oled]}")
        for addr_oled in (0x3C, 0x3D):
            if addr_oled in thiet_bi_oled:
                oled = sh1106.SH1106_I2C(128, 64, i2c_oled, addr=addr_oled)
                print(f"OLED SH1106 khởi tạo OK tại {hex(addr_oled)}")
                break
    except Exception as e:
        print(f"Lỗi khởi tạo OLED I2C1: {e}")
        oled = None

if oled is None:
    print("Thông báo: Không thấy màn hình OLED (hệ thống vẫn chạy bình thường).")


def tao_snapshot_oled():
    goc_ht = tuple(
        round(180.0 - gocHienTai[i]) if daoChieu[i] else round(gocHienTai[i])
        for i in range(SO_KENH)
    )
    return (goc_ht, is_locked, web_stopped, cheDoTocDo, pca_ok)


def ve_buffer_oled(snapshot):
    """Vẽ nội dung vào RAM buffer của OLED (không chạm tới I2C)."""
    goc_ht, lock_hw, stop_web, spd, ok_pca = snapshot
    ten_spd = "CHAM" if spd == 1 else "VUA" if spd == 2 else "NHANH"
    if not ok_pca:
        dong_tt = "TT:LOI PCA9685!"
    elif lock_hw:
        dong_tt = "TT:KHOA CONG TAC"
    elif stop_web:
        dong_tt = "TT:DUNG KHAN CAP"
    else:
        dong_tt = f"TT:OK [{ten_spd}]"

    oled.fill(0)
    oled.text("AP:RobotArm_5DOF", 0, 0)
    oled.text("IP: 192.168.4.1", 0, 11)
    oled.text(dong_tt, 0, 22)
    oled.hline(0, 31, 128, 1)
    oled.text(f"S1:{goc_ht[0]:03d}  S2:{goc_ht[1]:03d}", 0, 34)
    oled.text(f"S3:{goc_ht[2]:03d}  S4:{goc_ht[3]:03d}", 0, 45)
    oled.text(f"S5:{goc_ht[4]:03d}  S6:{goc_ht[5]:03d}", 0, 56)


def cap_nhat_oled_ngay():
    """Đánh dấu màn hình OLED cần cập nhật ngay."""
    global oled_force
    oled_force = True


# Hiển thị màn hình khởi động ban đầu
if oled is not None:
    try:
        oled_last_snapshot = tao_snapshot_oled()
        ve_buffer_oled(oled_last_snapshot)
        oled.show()
    except Exception as e:
        print(f"Lỗi ghi OLED khởi động: {e}")


# ================================================================
#   PHẦN 4: HÀM ĐIỀU KHIỂN SERVO
# ================================================================

def us_to_ticks(xung_us):
    """Chuyển đổi độ rộng xung (µs) sang số tick PCA9685 (làm tròn gần nhất)."""
    return round(xung_us * 4096.0 / 20000.0)


def dat_goc_pca(idx, goc):
    """
    Đặt góc (hỗ trợ số thực float) cho 1 servo thông qua PCA9685.
    Dùng nội suy thực trực tiếp sang tick giúp chuyển động mượt từng tick 1.
    """
    global pca_ok
    if pwm is None or not pca_ok:
        return

    goc_f = max(0.0, min(180.0, float(goc)))
    xung = servoMinUs[idx] + (servoMaxUs[idx] - servoMinUs[idx]) * goc_f / 180.0
    ticks = us_to_ticks(xung)

    kenh = kenhPCA[idx]
    on_tick = kenh * 250
    try:
        pwm.dat_pwm(kenh, on_tick, on_tick + ticks)
    except Exception as e:
        print(f"Lỗi gửi I2C tới PCA9685: {e}")
        pca_ok = False
        cap_nhat_oled_ngay()


# ================================================================
#   PHẦN 5: XỬ LÝ LỆNH TỪ WEB
# ================================================================

def lay_goc_hien_tai_chuoi():
    return ",".join(
        str(round(180.0 - gocHienTai[i]) if daoChieu[i] else round(gocHienTai[i])) if daKhoiDong[i] else ""
        for i in range(SO_KENH)
    )


def dat_muc_tieu_kenh(idx, goc):
    """Đặt góc mục tiêu an toàn (có đảo chiều & khởi động mềm) cho 1 khớp."""
    goc_an_toan = max(0, min(gocMax[idx], int(goc)))
    goc_thuc_te = float(180 - goc_an_toan if daoChieu[idx] else goc_an_toan)
    gocMucTieu[idx] = goc_thuc_te

    if not daKhoiDong[idx]:
        gocHienTai[idx] = goc_thuc_te
        vanToc[idx] = 0.0
        dat_goc_pca(idx, goc_thuc_te)
        daKhoiDong[idx] = True


def xu_ly_lenh(lenh):
    """
    Phân tích và thực thi lệnh nhận được từ WebSocket:
        "INIT_ANGLES:..."       → Đồng bộ 6 góc thanh trượt lên OLED lúc mới mở Web (không quay servo)
        "SAVE_STEPS:[...]"      → Lưu vĩnh viễn danh sách bước tự động vào Flash (/steps.json)
        "STOP" / "RESUME"       → Dừng khẩn cấp (reset vận tốc=0) / Mở khóa điều khiển Web
        "SPD:CHAM|TB|NHANH"     → Chọn mức tốc độ
        "P:90,110,80,90,90,60"  → Cập nhật đồng bộ cả 6 khớp cùng lúc
        "S1:090"                → Thanh 1 (Đế Xoay) quay tới 90°
    """
    global cheDoTocDo, web_stopped

    lenh = lenh.strip()
    if len(lenh) == 0:
        return None

    lenh_upper = lenh.upper()

    # ----- ĐỒNG BỘ HIỂN THỊ TỪ WEB XUỐNG OLED KHI MỚI MỞ WEB (KHÔNG QUAY SERVO) -----
    if lenh_upper.startswith("INIT_ANGLES:"):
        try:
            parts = [int(x.strip()) for x in lenh[12:].split(",") if x.strip() != ""]
            if len(parts) == SO_KENH:
                for i in range(SO_KENH):
                    if not daKhoiDong[i]:
                        g = max(0, min(gocMax[i], parts[i]))
                        g_tt = float(180 - g if daoChieu[i] else g)
                        gocHienTai[i] = g_tt
                        gocMucTieu[i] = g_tt
                cap_nhat_oled_ngay()
        except Exception as e:
            print(f"Lỗi INIT_ANGLES: {e}")
        return None

    # ----- LỆNH LƯU DANH SÁCH BƯỚC TỰ ĐỘNG XUỐNG FLASH -----
    if lenh_upper.startswith("SAVE_STEPS:"):
        try:
            raw_json = lenh[11:].strip()
            data = json.loads(raw_json)
            if isinstance(data, list):
                ds = luu_cac_buoc(data)
                return f"OK_STEPS:{len(ds)}"
        except Exception as e:
            print(f"Lỗi parse SAVE_STEPS: {e}")
        return None

    # ----- LỆNH DỪNG KHẨN CẤP / MỞ KHÓA TỪ WEB -----
    if lenh_upper == "STOP":
        web_stopped = True
        for i in range(SO_KENH):
            gocMucTieu[i] = gocHienTai[i]
            vanToc[i] = 0.0
        cap_nhat_oled_ngay()
        return f"OK_STOP:{lay_goc_hien_tai_chuoi()}"

    if lenh_upper == "RESUME":
        web_stopped = False
        cap_nhat_oled_ngay()
        if is_locked:
            return f"E_STOP_ON:{lay_goc_hien_tai_chuoi()}"
        return "OK_RESUME"

    # ----- LỆNH TỐC ĐỘ: SPD:CHAM / SPD:TB / SPD:NHANH -----
    if lenh_upper.startswith("SPD:"):
        gia_tri = lenh_upper[4:].strip()
        ket_qua = None

        if gia_tri in ("CHAM", "1"):
            cheDoTocDo = 1
            ket_qua = "OK_SPD:CHAM"
        elif gia_tri in ("TB", "VUA", "2"):
            cheDoTocDo = 2
            ket_qua = "OK_SPD:TB"
        elif gia_tri in ("NHANH", "3"):
            cheDoTocDo = 3
            ket_qua = "OK_SPD:NHANH"
        else:
            try:
                s = int(gia_tri)
                if s <= 35:
                    cheDoTocDo = 1
                    ket_qua = "OK_SPD:CHAM"
                elif s <= 80:
                    cheDoTocDo = 2
                    ket_qua = "OK_SPD:TB"
                else:
                    cheDoTocDo = 3
                    ket_qua = "OK_SPD:NHANH"
            except ValueError:
                return None

        cap_nhat_oled_ngay()
        return ket_qua

    # ----- LỆNH ĐỒNG BỘ 6 GÓC CÙNG LÚC: P:90,110,80,90,90,60 -----
    if lenh_upper.startswith("P:"):
        if is_locked:
            return f"E_STOP_ON:{lay_goc_hien_tai_chuoi()}"
        if web_stopped:
            return "WEB_STOP_ACTIVE"
        try:
            parts = [int(x.strip()) for x in lenh[2:].split(",") if x.strip() != ""]
            if len(parts) == SO_KENH:
                for i in range(SO_KENH):
                    dat_muc_tieu_kenh(i, parts[i])
                led.value(not led.value())
        except ValueError:
            return None
        return None

    # ----- LỆNH GÓC 1 SERVO: S<kênh>:<góc> -----
    if lenh_upper[0] == 'S':
        if is_locked:
            return f"E_STOP_ON:{lay_goc_hien_tai_chuoi()}"
        if web_stopped:
            return "WEB_STOP_ACTIVE"

    kenh = -1
    goc = -1

    if (lenh_upper[0] == 'S') and ':' in lenh:
        vi_tri = lenh.index(':')
        try:
            kenh = int(lenh[1:vi_tri])
            goc = int(lenh[vi_tri + 1:])
        except ValueError:
            return None
    elif (lenh_upper[0] == 'S') and len(lenh) >= 3:
        try:
            kenh = int(lenh[1])
            goc = int(lenh[2:])
        except ValueError:
            return None

    if 1 <= kenh <= SO_KENH:
        dat_muc_tieu_kenh(kenh - 1, goc)
        led.value(not led.value())

    return None


# ================================================================
#   PHẦN 6: BỘ TẠO QUỸ ĐẠO CÓ GIỚI HẠN VẬN TỐC & GIA TỐC (50Hz / 20ms)
# ================================================================

def cap_nhat_theo_toc_do():
    """
    Nội suy quỹ đạo hình thang (tăng tốc / chạy đều / giảm tốc mềm) tại 50Hz (20ms):
        - Dùng vMax, aMax riêng cho từng khớp, nhân theo mức tốc độ CHẬM/VỪA/NHANH
        - Công thức phanh mềm: vStop = sqrt(2 * aMax * |error|)
        - Đổi chiều mượt (giảm tốc về 0 trước khi quay ngược) thay vì giật cục
    """
    global thoiGianTruoc

    now = time.ticks_ms()
    if thoiGianTruoc == 0:
        thoiGianTruoc = now
        return

    diff_ms = time.ticks_diff(now, thoiGianTruoc)
    if diff_ms < 20:
        return

    thoiGianTruoc = now
    dt = max(0.015, min(0.040, diff_ms * 0.001))

    hs_v, hs_a = HE_SO_TOC_DO.get(cheDoTocDo, (1.2, 1.2))

    for i in range(SO_KENH):
        if not daKhoiDong[i]:
            continue

        muc_tieu = gocMucTieu[i]
        error = muc_tieu - gocHienTai[i]
        if error == 0.0 and vanToc[i] == 0.0:
            continue

        vmax = V_MAX_CO_SO[i] * hs_v
        amax = A_MAX_CO_SO[i] * hs_a

        v_stop = math.sqrt(2.0 * amax * abs(error))
        v_ref = min(vmax, v_stop)
        if error < 0.0:
            v_ref = -v_ref

        max_dv = amax * dt
        dv = v_ref - vanToc[i]
        if dv > max_dv:
            dv = max_dv
        elif dv < -max_dv:
            dv = -max_dv
        vanToc[i] += dv

        next_goc = gocHienTai[i] + vanToc[i] * dt
        if (error > 0.0 and next_goc >= muc_tieu and vanToc[i] > 0.0) or (
            error < 0.0 and next_goc <= muc_tieu and vanToc[i] < 0.0
        ):
            next_goc = muc_tieu
            vanToc[i] = 0.0
        elif abs(muc_tieu - next_goc) < 0.25 and abs(vanToc[i]) < 1.0:
            next_goc = muc_tieu
            vanToc[i] = 0.0

        gocHienTai[i] = next_goc
        dat_goc_pca(i, gocHienTai[i])


# ================================================================
#   PHẦN 7: WEBSOCKET SERVER (NHẸ, KHÔNG THƯ VIỆN NGOÀI)
# ================================================================

import hashlib
import binascii
import struct


def websocket_key_hash(key):
    """
    Tính toán WebSocket Accept Key theo chuẩn RFC 6455.
    
    Trình duyệt gửi header "Sec-WebSocket-Key" khi muốn nâng cấp
    kết nối HTTP → WebSocket. Server phải trả về SHA-1 hash của:
        key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
    mã hóa Base64 để xác nhận.
    """
    GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
    combined = key.strip() + GUID
    sha1 = hashlib.sha1(combined.encode()).digest()
    return binascii.b2a_base64(sha1).decode().strip()


def ws_encode_frame(data, opcode=0x01):
    """
    Mã hóa dữ liệu thành WebSocket frame để gửi cho trình duyệt.
    
    Cấu trúc frame WebSocket:
        Byte 0: FIN(1 bit) + RSV(3 bit) + Opcode(4 bit)
        Byte 1: MASK(1 bit) + Payload Length(7 bit)
        [Extended Length nếu > 125 byte]
        Payload data
    
    Opcode: 0x01 = Text, 0x02 = Binary, 0x08 = Close, 0x09 = Ping
    """
    payload = data.encode() if isinstance(data, str) else data
    length = len(payload)
    
    header = bytes([0x80 | opcode])  # FIN=1, opcode
    
    if length < 126:
        header += bytes([length])
    elif length < 65536:
        header += bytes([126]) + struct.pack(">H", length)
    else:
        header += bytes([127]) + struct.pack(">Q", length)
    
    return header + payload


async def ws_read_frame(reader):
    """
    Đọc trọn vẹn đúng 1 frame WebSocket từ luồng TCP bằng readexactly().
    Đảm bảo không bao giờ rơi lệnh khi nhiều frame đến sát nhau.
    """
    try:
        hdr = await reader.readexactly(2)
    except EOFError:
        return None, None

    opcode = hdr[0] & 0x0F
    masked = (hdr[1] >> 7) & 1
    length = hdr[1] & 0x7F

    if length == 126:
        length = struct.unpack(">H", await reader.readexactly(2))[0]
    elif length == 127:
        length = struct.unpack(">Q", await reader.readexactly(8))[0]

    mask = await reader.readexactly(4) if masked else None
    payload = bytearray(await reader.readexactly(length)) if length > 0 else bytearray()

    if mask:
        for i in range(len(payload)):
            payload[i] ^= mask[i % 4]

    if opcode == 0x01:
        return opcode, bytes(payload).decode()
    return opcode, bytes(payload)


async def handle_websocket(reader, writer):
    """Xử lý kết nối WebSocket từ trình duyệt (đọc từng frame chuẩn xác)."""
    addr = writer.get_extra_info('peername')
    print(f"WebSocket client kết nối: {addr}")
    ws_clients.append(writer)

    try:
        while True:
            opcode, data = await ws_read_frame(reader)
            if opcode is None or opcode == 0x08:  # Đóng kết nối
                break
            elif opcode == 0x09:  # Ping → trả lời Pong
                pong = ws_encode_frame(data if isinstance(data, bytes) else data.encode(), 0x0A)
                writer.write(pong)
                await writer.drain()
            elif opcode == 0x01:  # Text data = lệnh điều khiển
                for dong in data.split('\n'):
                    dong = dong.strip()
                    if dong:
                        phan_hoi = xu_ly_lenh(dong)
                        if phan_hoi:
                            frame = ws_encode_frame(phan_hoi)
                            writer.write(frame)
                            await writer.drain()

    except Exception as e:
        print(f"WebSocket lỗi: {e}")

    finally:
        if writer in ws_clients:
            ws_clients.remove(writer)
        try:
            writer.close()
            await writer.wait_closed()
        except:
            pass
        print(f"WebSocket client ngắt kết nối: {addr}")


# ================================================================
#   PHẦN 8: HTTP WEB SERVER (PHỤC VỤ GIAO DIỆN)
# ================================================================

# Nội dung trang web sẽ được đọc từ file index.html
# lưu trên flash của ESP32-S3
WEB_FILE = "/index.html"


async def handle_http(reader, writer):
    """
    Xử lý request HTTP từ trình duyệt.
    
    Có 2 loại request:
        1. GET / → Trả về trang web index.html
        2. GET /ws (với Upgrade: websocket) → Nâng cấp lên WebSocket
    """
    try:
        # Đọc dòng đầu tiên: "GET / HTTP/1.1"
        line = await asyncio.wait_for(reader.readline(), timeout=5)
        if not line:
            writer.close()
            return
        
        request_line = line.decode().strip()
        method, path, *_ = request_line.split(' ')
        
        # Đọc tất cả headers
        headers = {}
        while True:
            hl = await asyncio.wait_for(reader.readline(), timeout=5)
            if hl is None or hl == b'\r\n' or hl == b'\n':
                break
            hl_str = hl.decode().strip()
            if ':' in hl_str:
                k, v = hl_str.split(':', 1)
                headers[k.strip().lower()] = v.strip()
        
        # ----- NÂNG CẤP LÊN WEBSOCKET -----
        if path == '/ws' and headers.get('upgrade', '').lower() == 'websocket':
            ws_key = headers.get('sec-websocket-key', '')
            accept_key = websocket_key_hash(ws_key)
            
            response = (
                "HTTP/1.1 101 Switching Protocols\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Accept: {accept_key}\r\n"
                "\r\n"
            )
            writer.write(response.encode())
            await writer.drain()
            
            # Gửi tin nhắn chào mừng, danh sách bước tự động và trạng thái khóa
            writer.write(ws_encode_frame("PCA9685_OK"))
            writer.write(ws_encode_frame(f"SYNC_STEPS:{json.dumps(saved_steps)}"))
            if is_locked:
                writer.write(ws_encode_frame(f"E_STOP_ON:{lay_goc_hien_tai_chuoi()}"))
            if web_stopped:
                writer.write(ws_encode_frame(f"OK_STOP:{lay_goc_hien_tai_chuoi()}"))
            await writer.drain()
            
            # Chuyển sang xử lý WebSocket
            await handle_websocket(reader, writer)
            return
        
        # ----- TRẢ VỀ TRANG WEB -----
        if path == '/' or path == '/index.html':
            try:
                import os
                file_size = os.stat(WEB_FILE)[6]
                
                header = (
                    "HTTP/1.1 200 OK\r\n"
                    "Content-Type: text/html; charset=utf-8\r\n"
                    f"Content-Length: {file_size}\r\n"
                    "Connection: close\r\n"
                    "\r\n"
                )
                writer.write(header.encode())
                await writer.drain()

                with open(WEB_FILE, 'rb') as f:
                    while True:
                        chunk = f.read(1024)
                        if not chunk:
                            break
                        writer.write(chunk)
                        await writer.drain()
            except OSError:
                body = "<h1>Loi: Khong tim thay index.html</h1>"
                response = f"HTTP/1.1 404 Not Found\r\nContent-Length: {len(body)}\r\n\r\n{body}"
                writer.write(response.encode())
                await writer.drain()
        
        # ----- FAVICON (trình duyệt tự hỏi) -----
        elif path == '/favicon.ico':
            writer.write(b"HTTP/1.1 204 No Content\r\n\r\n")
        
        else:
            body = "Not Found"
            writer.write(f"HTTP/1.1 404 Not Found\r\nContent-Length: {len(body)}\r\n\r\n{body}".encode())
        
        await writer.drain()
    
    except Exception as e:
        print(f"HTTP lỗi: {e}")
    
    finally:
        try:
            writer.close()
            await writer.wait_closed()
        except:
            pass


# ================================================================
#   PHẦN 9: VÒNG LẶP CHÍNH (ASYNCIO)
# ================================================================

async def tac_vu_oled():
    """Cập nhật màn hình OLED bất đồng bộ từng trang nhỏ để không làm khựng servo."""
    global oled_last_snapshot, oled_force
    if oled is None:
        return

    while True:
        snapshot = tao_snapshot_oled()
        if oled_force or snapshot != oled_last_snapshot:
            oled_force = False
            oled_last_snapshot = snapshot
            try:
                ve_buffer_oled(snapshot)
                for page in range(oled.pages):
                    oled.show_page(page)
                    await asyncio.sleep_ms(3)
            except Exception as e:
                print(f"Lỗi ghi OLED: {e}")
        await asyncio.sleep_ms(80)


async def vong_lap_servo():
    """
    Vòng lặp cập nhật servo chạy song song với WebSocket:
        - Giám sát công tắc bập bênh phần cứng (GPIO 1) mỗi ~50ms
        - Cập nhật servo đồng bộ chu kỳ 20ms (50Hz)
    """
    global is_locked
    dem_quet_switch = 0

    while True:
        dem_quet_switch += 1
        if dem_quet_switch >= 10:
            dem_quet_switch = 0
            trang_thai = switch_lock.value()

            # Mức 0 = Công tắc đóng (nối GND) -> KHÓA AN TOÀN
            if trang_thai == 0 and not is_locked:
                is_locked = True
                for i in range(SO_KENH):
                    gocMucTieu[i] = gocHienTai[i]
                    vanToc[i] = 0.0
                print("🛑 [E-STOP] CÔNG TẮC ĐÃ KHÓA AN TOÀN!")
                cap_nhat_oled_ngay()
                msg = ws_encode_frame(f"E_STOP_ON:{lay_goc_hien_tai_chuoi()}")
                for client in list(ws_clients):
                    try:
                        client.write(msg)
                        await client.drain()
                    except:
                        pass

            # Mức 1 = Công tắc mở (hở mạch) -> MỞ KHÓA
            elif trang_thai == 1 and is_locked:
                is_locked = False
                print("✓ [READY] CÔNG TẮC ĐÃ MỞ — CHO PHÉP ĐIỀU KHIỂN")
                cap_nhat_oled_ngay()
                msg = ws_encode_frame("E_STOP_OFF")
                for client in list(ws_clients):
                    try:
                        client.write(msg)
                        await client.drain()
                    except:
                        pass

        cap_nhat_theo_toc_do()
        await asyncio.sleep_ms(5)


async def main():
    """Hàm khởi động chính: HTTP/WebSocket + Vòng lặp servo + OLED bất đồng bộ."""
    print("\n" + "=" * 50)
    print("  KHỞI ĐỘNG HỆ THỐNG ĐIỀU KHIỂN ROBOT 5DOF (+ TAY KẸP)")
    print("=" * 50)
    print(f"  Web Server: http://192.168.4.1")
    print(f"  WebSocket:  ws://192.168.4.1/ws")
    print(f"  PCA  I2C0: SDA={PIN_SDA}, SCL={PIN_SCL}, 400kHz")
    print(f"  OLED I2C1: SDA={OLED_SDA}, SCL={OLED_SCL}, 200kHz")
    print(f"  Switch   : GPIO {PIN_SWITCH}")
    print(f"  Tốc độ mặc định: {'CHẬM' if cheDoTocDo==1 else 'VỪA' if cheDoTocDo==2 else 'NHANH'}")
    print("=" * 50)
    
    server = await asyncio.start_server(handle_http, "0.0.0.0", 80)
    print("HTTP Server đang lắng nghe trên port 80...")
    
    asyncio.create_task(vong_lap_servo())
    asyncio.create_task(tac_vu_oled())
    print("Vòng lặp servo và OLED đã khởi động!")
    print("\nSẵn sàng! Kết nối WiFi 'RobotArm_5DOF' rồi mở http://192.168.4.1\n")
    
    while True:
        await asyncio.sleep(1)
        gc.collect()


# Điểm khởi chạy
try:
    asyncio.run(main())
except KeyboardInterrupt:
    print("\nĐã dừng chương trình.")
finally:
    if pwm is not None and pca_ok:
        try:
            pwm.tat_tat_ca()
        except Exception:
            pass
    print("Đã tắt tất cả servo.")
