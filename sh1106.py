# ========================================================
#   sh1106.py — Driver màn hình OLED SH1106 1.3 inch I2C
# ========================================================
# Dùng cho màn hình OLED 1.30" IIC V2.2 (128x64) chip SH1106.
# Đặc điểm khác SSD1306:
#   - Ghi dữ liệu theo từng trang (Page Addressing Mode 0xB0..0xB7)
#   - RAM nội bộ rộng 132 cột → vùng hiển thị lệch +2 cột (col_offset=2)
#   - Kích bơm điện áp nội bằng lệnh 0xAD, 0x8B
# ========================================================

import framebuf
import time


class SH1106_I2C(framebuf.FrameBuffer):
    """Driver điều khiển màn hình OLED SH1106 (128x64) qua giao tiếp I2C."""

    def __init__(self, width, height, i2c, addr=0x3C, external_vcc=False, col_offset=2):
        self.width = width
        self.height = height
        self.i2c = i2c
        self.addr = addr
        self.external_vcc = external_vcc
        self.col_offset = col_offset
        self.pages = self.height // 8
        self.buffer = bytearray(self.pages * self.width)
        self.cmd_buf = bytearray(2)
        self.page_buf = bytearray(1 + self.width)
        self.page_buf[0] = 0x40  # Co=0, D/C#=1 (gửi dữ liệu hiển thị)
        super().__init__(self.buffer, self.width, self.height, framebuf.MONO_VLSB)
        self.init_display()

    def write_cmd(self, cmd):
        self.cmd_buf[0] = 0x80  # Co=1, D/C#=0 (gửi 1 byte lệnh)
        self.cmd_buf[1] = cmd
        self.i2c.writeto(self.addr, self.cmd_buf)

    def init_display(self):
        for cmd in (
            0xAE,                   # Tắt màn hình khi cấu hình
            0xD5, 0x80,             # Tần số chia xung nhịp hiển thị
            0xA8, self.height - 1,  # Tỷ lệ quét dòng (63 cho 64px)
            0xD3, 0x00,             # Độ lệch hiển thị = 0
            0x40,                   # Dòng bắt đầu = 0
            0xAD, 0x8A if self.external_vcc else 0x8B,  # Bơm điện áp nội DC-DC ON
            0xA1,                   # Lật ngang chuẩn (chân cắm hướng lên trên)
            0xC8,                   # Quét dọc chuẩn (COM63 → COM0)
            0xDA, 0x12,             # Cấu hình chân COM cho 128x64
            0x81, 0xCF,             # Độ tương phản cao rõ nét
            0xD9, 0x22 if self.external_vcc else 0xF1,  # Chu kỳ pre-charge
            0xDB, 0x40,             # Mức điện áp VCOMH
            0xA4,                   # Hiển thị theo nội dung RAM (tắt chế độ trắng xóa)
            0xA6,                   # Chế độ nền đen chữ sáng (không đảo màu)
            0xAF,                   # Bật màn hình
        ):
            self.write_cmd(cmd)
        time.sleep_ms(10)
        self.fill(0)
        self.show()

    def poweroff(self):
        self.write_cmd(0xAE)

    def poweron(self):
        self.write_cmd(0xAF)

    def contrast(self, contrast):
        self.write_cmd(0x81)
        self.write_cmd(contrast)

    def invert(self, invert):
        self.write_cmd(0xA6 | (invert & 1))

    def show_page(self, page):
        """Gửi 1 trang (128 byte = 8 hàng pixel) ra màn hình OLED."""
        low_col = self.col_offset & 0x0F
        high_col = 0x10 | ((self.col_offset >> 4) & 0x0F)
        self.write_cmd(0xB0 | page)
        self.write_cmd(low_col)
        self.write_cmd(high_col)
        start = page * self.width
        self.page_buf[1:] = memoryview(self.buffer)[start : start + self.width]
        self.i2c.writeto(self.addr, self.page_buf)

    def show(self):
        for page in range(self.pages):
            self.show_page(page)
