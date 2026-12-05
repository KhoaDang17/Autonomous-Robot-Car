# Autonomous Robot Car — Simple Version (`SimpleAutonomousDrive`)

Phiên bản **đơn giản hóa, dễ đọc, dễ hiểu và dễ thuyết trình** cho xe robot tự hành 4 bánh Mecanum (ESP32-C6 + Arduino Uno + 3x HC-SR04 + RPLiDAR C1 + Grove Gyro IMU).

> Muốn xem lại bản tối ưu nâng cao (FreeRTOS + ISR + VFH-lite 72 cung), chỉ cần chuyển về nhánh `AutonomousDriveLiDARAndUltrasonic`.

---

## 1. Cấu trúc code cực gọn (chỉ 3 file chính!)

```text
Autonomous-Robot-Car/
├── platformio.ini               # Cấu hình build cho ESP32-C6 và Arduino Uno
├── include/Config.h             # Toàn bộ chân cắm, tốc độ và ngưỡng khoảng cách
├── lib/MecanumCar_v2/           # Thư viện phần cứng điều khiển mạch STC8 (4 động cơ)
└── src/
    ├── ESP32_Brain/main.cpp     # Bộ não ESP32-C6: 3 siêu âm + LiDAR 4 hướng + if/else tránh vật cản
    └── Arduino_Driver/main.cpp  # Bộ lái Uno: 4 bánh Mecanum + Gyro Z giữ thẳng + Watchdog 600ms
```

---

## 2. Nguyên lý hoạt động tóm gọn

### Arduino Uno (`src/Arduino_Driver/main.cpp`)
- Nhận lệnh chữ đơn giản qua UART (`SoftwareSerial D7/D4 @ 19200`) hoặc trực tiếp từ USB Serial Monitor:
  - `F,<pwm>` / `B,<pwm>` : Tiến / Lùi thẳng (tự giữ hướng bằng Gyro Z)
  - `L,<pwm>` / `R,<pwm>` : Trượt ngang Trái / Phải bằng bánh Mecanum (tự giữ hướng bằng Gyro Z)
  - `TL,<pwm>` / `TR,<pwm>` : Xoay tại chỗ Trái / Phải
  - `S` : Dừng xe | `Z` : Reset góc Gyro về `0°`
- Có **Watchdog 600 ms**: nếu mất kết nối ESP32 quá 0.6 giây thì tự động dừng 4 bánh.

### FireBeetle 2 ESP32-C6 (`src/ESP32_Brain/main.cpp`)
Chạy tuần tự trong `loop()` (không FreeRTOS, không ngắt ISR):
1. **`updateLidar()`**: Đọc RPLiDAR C1 (`UART0 @ 460800`) và gom thành **4 hướng**: Trước (`-35°..+35°`), Trái (`-120°..-35°`), Phải (`+35°..+120°`), Sau.
2. **`updateUltrasonic()`**: Cứ mỗi `35 ms` đọc lần lượt 1 trong 3 cảm biến HC-SR04 bằng `pulseIn(..., 10000)` kết hợp **lọc trung vị 3 mẫu (Median-3)** để chống nhiễu đột biến và không làm tràn bộ đệm LiDAR.
3. **`updateAvoidance()`**:
   - Trừ khoảng cách từ tâm LiDAR ra mép cản xe (`16 / 12 / 9 / 8 cm`).
   - **Hợp nhất cảm biến** bằng `min(Siêu âm, LiDAR)` (lấy khoảng cách gần hơn cho an toàn).
   - **Tránh vật cản bằng `if / else`**:
     - Trước `< 20 cm`: lùi ngắn (nếu sau trống) hoặc xoay về bên rộng hơn.
     - Trước `< 50 cm`: trượt ngang Mecanum nếu bên rộng hơn thoáng (`> 35 cm`), ngược lại xoay tại chỗ.
     - Sát tường trái/phải `< 18 cm`: trượt nhẹ ra xa tường.
     - Đường thoáng: tiến thẳng (`F`).

---

## 3. Nạp code & Phím tắt điều khiển

```bash
# Nạp cho Arduino Uno (giữ xe đứng yên ~1s sau khi bật để cân bằng Gyro)
pio run -e uno -t upload

# Nạp cho FireBeetle 2 ESP32-C6
pio run -e firebeetle2_esp32c6 -t upload

# Mở Serial Monitor xem log & bấm phím điều khiển
pio device monitor -b 115200
```

Phím tắt trên Serial Monitor của ESP32-C6:
- `p` : Tạm dừng / Chạy tiếp
- `s` : Dừng ngay lập tức
- `g` : Cho xe chạy lại
- `l` : Bật / Tắt LiDAR (dùng để so sánh **Đa cảm biến** vs **Chỉ siêu âm** cho Milestone 6)
- `z` : Đặt lại góc Gyro Yaw trên Arduino Uno về `0°`
