# Autonomous Robot Car — Simple Version (`SimpleAutonomousDrive`)

Phiên bản **chạy tự hành thuần, gọn nhẹ, dễ hiểu** cho xe robot 4 bánh Mecanum (ESP32-C6 + Arduino Uno + 3x HC-SR04 + RPLiDAR C1 + Grove Gyro IMU).

> Muốn xem lại bản nâng cao (FreeRTOS + ISR + VFH-lite 72 cung), chuyển về nhánh `AutonomousDriveLiDARAndUltrasonic`.

---

## 1. Cấu trúc code (chỉ 3 file chính)

```text
Autonomous-Robot-Car/
├── platformio.ini               # Cấu hình build cho ESP32-C6 và Arduino Uno
├── include/Config.h             # Chân cắm, tốc độ và ngưỡng khoảng cách
├── lib/MecanumCar_v2/           # Thư viện phần cứng điều khiển mạch STC8 (4 động cơ)
└── src/
    ├── ESP32_Brain/main.cpp     # Bộ não ESP32-C6: 3 siêu âm (Median-3) + LiDAR 4 hướng + if/else
    └── Arduino_Driver/main.cpp  # Bộ lái Uno: 4 bánh Mecanum + Gyro Z giữ thẳng + Watchdog 600ms
```

---

## 2. Nguyên lý hoạt động

### Arduino Uno (`src/Arduino_Driver/main.cpp`)
- Nhận lệnh từ ESP32-C6 qua UART (`SoftwareSerial D7/D4 @ 19200`):
  - `F,<pwm>` / `B,<pwm>` : Tiến / Lùi thẳng (tự giữ hướng bằng Gyro Z)
  - `L,<pwm>` / `R,<pwm>` : Trượt ngang Trái / Phải (tự giữ hướng bằng Gyro Z)
  - `TL,<pwm>` / `TR,<pwm>` : Xoay tại chỗ Trái / Phải
  - `S` : Dừng xe
- **Watchdog 600 ms**: mất tín hiệu từ ESP32 quá 0.6 giây thì tự động dừng 4 bánh.

### FireBeetle 2 ESP32-C6 (`src/ESP32_Brain/main.cpp`)
Chạy tuần tự trong `loop()`:
1. **`updateLidar()`**: Đọc RPLiDAR C1 (`UART0 @ 460800`) và gom thành **4 hướng** (`Trước / Trái / Phải / Sau`).
2. **`updateUltrasonic()`**: Mỗi `35 ms` đọc lần lượt 1 trong 3 cảm biến HC-SR04 bằng `pulseIn(..., 10000)` kết hợp **lọc trung vị 3 mẫu (Median-3)** để chống nhiễu đột biến.
3. **`updateAvoidance()`**:
   - Quy đổi LiDAR từ tâm xe ra mép cản (`16 / 12 / 9 / 8 cm`), rồi gộp bằng `min(Siêu âm, LiDAR)`.
   - Tránh vật cản bằng `if / else`:
     - Trước `< 20 cm`: lùi ngắn (nếu sau trống) hoặc xoay về bên rộng hơn.
     - Trước `< 50 cm`: trượt ngang Mecanum nếu bên rộng hơn thoáng (`> 35 cm`), ngược lại xoay tại chỗ.
     - Sát tường trái/phải `< 18 cm`: trượt nhẹ ra xa tường.
     - Đường thoáng: tiến thẳng (`F`).

---

## 3. Nạp code

```bash
# Nạp cho Arduino Uno (giữ xe đứng yên ~1s sau khi cấp nguồn để cân bằng Gyro)
pio run -e uno -t upload

# Nạp cho FireBeetle 2 ESP32-C6
pio run -e firebeetle2_esp32c6 -t upload
```
