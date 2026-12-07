# ========================================================
#   pca9685.py — Driver PCA9685 thuần MicroPython
# ========================================================
# Giao tiếp trực tiếp với chip PCA9685 qua I2C,
# KHÔNG cần thư viện bên ngoài.
#
# Chip PCA9685 có 16 kênh PWM, mỗi kênh có bộ đếm 12-bit
# (0 → 4095 tick). Với tần số 50Hz (chu kỳ 20ms):
#   - Mỗi tick = 20000µs / 4096 ≈ 4.88µs
#   - Servo cần xung 500-2500µs → tương đương ~102-512 tick
#
# Thanh ghi quan trọng:
#   MODE1   (0x00): Chế độ hoạt động (Sleep/Normal/AutoIncrement)
#   PRESCALE(0xFE): Bộ chia tần số PWM
#   LEDn_ON_L/H (0x06+4*ch): Tick bắt đầu xung HIGH
#   LEDn_OFF_L/H(0x08+4*ch): Tick kết thúc xung HIGH (chuyển LOW)
# ========================================================

from machine import I2C
import time


class PCA9685:
    """Driver điều khiển chip PCA9685 qua giao tiếp I2C."""

    # Địa chỉ các thanh ghi trên chip PCA9685
    _MODE1      = 0x00   # Thanh ghi chế độ 1
    _PRESCALE   = 0xFE   # Thanh ghi chia tần số
    _LED0_ON_L  = 0x06   # Thanh ghi đầu tiên của kênh 0
    _ALL_ON_L   = 0xFA   # Thanh ghi điều khiển TẤT CẢ kênh cùng lúc

    def __init__(self, i2c, dia_chi=0x40):
        """
        Khởi tạo driver PCA9685.
        
        Tham số:
            i2c     : Đối tượng machine.I2C đã khởi tạo
            dia_chi : Địa chỉ I2C của PCA9685 (mặc định 0x40)
        """
        self.i2c = i2c
        self.dia_chi = dia_chi
        
        # Đặt chip về chế độ bình thường (không ngủ)
        self._ghi_byte(self._MODE1, 0x00)
        time.sleep_ms(5)

    # ---- HÀM ĐỌC/GHI THANH GHI I2C ----
    
    def _ghi_byte(self, thanh_ghi, gia_tri):
        """Ghi 1 byte vào thanh ghi của PCA9685."""
        self.i2c.writeto_mem(self.dia_chi, thanh_ghi, bytes([gia_tri]))

    def _doc_byte(self, thanh_ghi):
        """Đọc 1 byte từ thanh ghi của PCA9685."""
        return self.i2c.readfrom_mem(self.dia_chi, thanh_ghi, 1)[0]

    # ---- CẤU HÌNH TẦN SỐ PWM ----
    
    def dat_tan_so(self, tan_so_hz):
        """
        Đặt tần số PWM cho TẤT CẢ 16 kênh.
        
        Servo tiêu chuẩn cần 50Hz (chu kỳ 20ms).
        
        Công thức tính prescale:
            prescale = round(25MHz / (4096 × freq)) - 1
            
        Ví dụ: freq=50Hz → prescale = round(25000000/(4096×50)) - 1 = 121
        
        Tham số:
            tan_so_hz : Tần số mong muốn (Hz), ví dụ 50 cho servo
        """
        # Tính giá trị prescale từ tần số mong muốn
        # Thạch anh nội bộ PCA9685 = 25MHz
        prescale = round(25_000_000 / (4096 * tan_so_hz)) - 1
        
        # Phải đặt chip vào chế độ SLEEP trước khi thay đổi prescale
        mode1_cu = self._doc_byte(self._MODE1)
        self._ghi_byte(self._MODE1, (mode1_cu & 0x7F) | 0x10)  # Bật bit SLEEP
        
        # Ghi giá trị prescale
        self._ghi_byte(self._PRESCALE, prescale)
        
        # Thoát chế độ SLEEP, bật lại AutoIncrement
        self._ghi_byte(self._MODE1, mode1_cu & 0xEF)  # Tắt bit SLEEP
        time.sleep_ms(1)
        self._ghi_byte(self._MODE1, mode1_cu | 0xA0)  # Bật RESTART + AI
        time.sleep_ms(1)

    # ---- ĐIỀU KHIỂN PWM TỪNG KÊNH ----
    
    def dat_pwm(self, kenh, on_tick, off_tick):
        """
        Đặt giá trị PWM cho 1 kênh cụ thể.
        
        Mỗi chu kỳ PWM có 4096 tick (0-4095).
        - on_tick  : Tick bắt đầu xung HIGH (0-4095)
        - off_tick : Tick chuyển sang LOW  (0-4095, hoặc 4096 = FULL OFF)
        
        Kỹ thuật Phase Staggering:
            Đặt on_tick khác nhau cho mỗi kênh để phân tán
            thời điểm bật xung, tránh tất cả servo kéo dòng cùng lúc.
            Ví dụ: Kênh 0 → on=0, Kênh 1 → on=250, Kênh 2 → on=500...
        
        Tham số:
            kenh     : Số kênh (0-15)
            on_tick  : Tick bắt đầu HIGH (0-4095)
            off_tick : Tick bắt đầu LOW  (0-4096)
        """
        # Mỗi kênh chiếm 4 thanh ghi liên tiếp:
        #   LED_ON_L, LED_ON_H, LED_OFF_L, LED_OFF_H
        dia_chi_thanh_ghi = self._LED0_ON_L + 4 * kenh
        
        # Ghi 4 byte: ON_L, ON_H, OFF_L, OFF_H
        du_lieu = bytes([
            on_tick  & 0xFF,         # ON_L  (8 bit thấp)
            (on_tick  >> 8) & 0x0F,  # ON_H  (4 bit cao)
            off_tick & 0xFF,         # OFF_L (8 bit thấp)
            (off_tick >> 8) & 0x0F   # OFF_H (4 bit cao)
        ])
        self.i2c.writeto_mem(self.dia_chi, dia_chi_thanh_ghi, du_lieu)

    def tat_kenh(self, kenh):
        """
        Tắt hoàn toàn xung PWM trên 1 kênh (servo mất lực).
        
        Đặt bit 12 của OFF = 1 (giá trị 4096) → FULL OFF.
        Đây là tính năng đặc biệt của PCA9685:
        khi OFF_H bit 4 = 1, kênh đó luôn ở mức LOW.
        
        Tham số:
            kenh : Số kênh cần tắt (0-15)
        """
        self.dat_pwm(kenh, 0, 4096)

    def tat_tat_ca(self):
        """
        Tắt xung PWM trên TẤT CẢ 16 kênh cùng lúc.
        
        Dùng thanh ghi ALL_LED (0xFA-0xFD) để tắt đồng thời,
        nhanh hơn so với tắt từng kênh một.
        """
        du_lieu = bytes([0x00, 0x00, 0x00, 0x10])  # OFF bit 12 = 1
        self.i2c.writeto_mem(self.dia_chi, self._ALL_ON_L, du_lieu)
