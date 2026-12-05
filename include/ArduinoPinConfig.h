// ============================================================================
// TỔNG QUAN FILE (include/ArduinoPinConfig.h):
// File cấu hình tập trung toàn bộ CHÂN CẮM (pinout) và THAM SỐ ĐIỀU KHIỂN
// dành riêng cho bo mạch Arduino Uno (phần "tay chân" điều khiển 4 bánh Mecanum
// và đọc cảm biến góc IMU 9-DOF).
//
// Tại sao tách ra file riêng như thế này?
// -> Khi cần đổi chân cắm, hiệu chỉnh tốc độ xe, hay tinh chỉnh hệ số PID/IMU,
//    bạn chỉ cần sửa ở duy nhất 1 file này mà không phải đi tìm sửa rải rác
//    trong hàng trăm dòng code ở nhiều file .cpp khác nhau.
// ============================================================================

// Include Guard (bộ bảo vệ chống nạp trùng file header trong C/C++):
// #ifndef = "if not defined" (nếu tên ARDUINO_PIN_CONFIG_H chưa được định nghĩa)
// thì mới cho phép biên dịch nội dung bên trong và định nghĩa tên đó ở dòng tiếp theo.
// Điều này tránh lỗi "định nghĩa lại" nếu nhiều file cùng #include "ArduinoPinConfig.h".
#ifndef ARDUINO_PIN_CONFIG_H
#define ARDUINO_PIN_CONFIG_H

// Nạp thư viện chuẩn Arduino để dùng các kiểu dữ liệu và hàm cơ bản (uint8_t, millis()...)
#include <Arduino.h>

// ============================================================================
// 1. SERIAL MONITOR CONFIGURATION (ARDUINO UNO)
// (Tiếng Việt) 1. CẤU HÌNH CỔNG SERIAL MONITOR TRÊN ARDUINO UNO
// ============================================================================
// #define là chỉ thị tiền xử lý (macro): trước khi biên dịch, trình biên dịch sẽ
// thay thế mọi chữ ARDUINO_SERIAL_BAUD trong code thành số 115200.
// Đây là tốc độ truyền (115200 bit/giây) giữa Arduino Uno và máy tính qua cáp USB.
#define ARDUINO_SERIAL_BAUD      115200

// ============================================================================
// 2. STC8 MOTOR DRIVER SHIELD (SOFTWARE I2C)
// (Tiếng Việt) 2. MẠCH MỞ RỘNG ĐIỀU KHIỂN ĐỘNG CƠ STC8 (DÙNG I2C PHẦN MỀM)
// ============================================================================
// Tại sao dùng Software I2C (I2C mô phỏng bằng code) trên D3 và D5?
// -> Vì mạch shield Keyestudio thiết kế cố định nối chip điều khiển motor STC8
//    vào chân D3 và D5, để dành lại I2C phần cứng (A4/A5) cho cảm biến IMU 9-DOF.
#define CAR_I2C_SDA_PIN          3      // Software I2C Data pin (D3)  | Chân truyền dữ liệu (SDA) của I2C phần mềm nối vào D3
#define CAR_I2C_SCL_PIN          5      // Software I2C Clock pin (D5) | Chân xung nhịp đồng hồ (SCL) của I2C phần mềm nối vào D5

// ============================================================================
// 3. OPEN-LOOP DISTANCE CALIBRATION CONSTANTS (NO ENCODERS)
// (Tiếng Việt) 3. HẰNG SỐ HIỆU CHUẨN QUÃNG ĐƯỜNG VÒNG HỞ (XE KHÔNG CÓ ENCODER)
// ============================================================================
// Linear/strafe distances (cm) are converted to motor run durations (ms) using
// reference speeds measured at CALIBRATION_REF_PWM while IMU holds heading.
// (Tiếng Việt) Vì xe không gắn cảm biến đếm vòng bánh xe (encoder), nên khi muốn
// chạy đúng X cm (ở chế độ test/demo), code sẽ đổi quãng đường (cm) thành thời gian
// chạy (ms) dựa trên vận tốc đo thực tế ở mức xung PWM chuẩn, kết hợp IMU giữ thẳng hướng.

// Mức xung PWM tham chiếu (từ 0 đến 255) dùng khi đo vận tốc thực tế của xe
#define CALIBRATION_REF_PWM      100
// Vùng chết (deadzone) của động cơ: nếu gửi PWM nhỏ hơn 25 thì động cơ không đủ lực
// thắng ma sát tĩnh để quay (chỉ kêu rè rè). Code sẽ bù/cắt theo ngưỡng này.
#define MOTOR_PWM_DEADZONE       25

// Hậu tố 'f' sau số thập phân (ví dụ 25.0f) báo cho C++ đây là kiểu float (32-bit),
// nhẹ và nhanh hơn kiểu double trên vi điều khiển.
#define FORWARD_SPEED_CM_PER_SEC 25.0f  // Forward/backward speed (cm/s) at CALIBRATION_REF_PWM | Tốc độ tiến/lùi đo được (~25 cm/giây) ở PWM=100
#define STRAFE_SPEED_CM_PER_SEC  20.0f  // Left/right strafe speed (cm/s) at CALIBRATION_REF_PWM | Tốc độ trượt ngang trái/phải (~20 cm/giây, chậm hơn tiến vì con lăn bánh Mecanum có ma sát ngang)
#define ROTATE_SPEED_DEG_PER_SEC 90.0f  // Open-loop fallback rotation speed (deg/s) | Tốc độ xoay dự phòng (90 độ/giây) chỉ dùng khi cảm biến IMU bị hỏng/mất kết nối

// ============================================================================
// 4. GROVE IMU 9-DOF (ICM20600 + AK09918 ON UNO HARDWARE I2C: A4 SDA / A5 SCL)
// (Tiếng Việt) 4. CẢM BIẾN GÓC IMU 9 BẬC TỰ DO (GẮN CỔNG I2C PHẦN CỨNG A4/A5)
// Gồm 2 chip trên cùng 1 bo mạch:
//   - ICM20600: Con quay hồi chuyển (Gyroscope) + Gia tốc kế (Accelerometer)
//   - AK09918 : La bàn từ trường 3 trục (Magnetometer)
// ============================================================================
#define IMU_USE_MAGNETOMETER     1      // 1 = fuse AK09918 compass to stop long-term drift | 1 = bật gộp dữ liệu la bàn AK09918 để chống trôi góc Gyro theo thời gian (0 = tắt la bàn)
#define MAG_CALIBRATED           0      // Set to 1 AFTER running MODE_IMU_CALIBRATE and pasting values below | 0 = chưa hiệu chuẩn la bàn (tạm chưa gộp la bàn); đổi thành 1 SAU KHI xoay xe 360 độ ở chế độ hiệu chuẩn và dán 5 thông số bên dưới vào

// Sign convention: +yaw and +gyro_z must be Counter-Clockwise (turning LEFT).
// If rotating the car left by hand decreases gyro_z or mag_yaw, flip the sign to -1.0f.
// (Tiếng Việt) Quy ước dấu góc xoay trong toàn hệ thống (theo chuẩn toán học/ROS):
//   Góc dương (+yaw, +gyro_z) = xoay NGƯỢC CHIỀU KIM ĐỒNG HỒ (rẽ TRÁI).
//   Góc âm   (-yaw, -gyro_z) = xoay CÙNG CHIỀU KIM ĐỒNG HỒ (rẽ PHẢI).
// Nếu xoay tay xe sang trái mà số đo giảm (âm), đổi 1.0f thành -1.0f để đảo chiều lại cho đúng.
#define IMU_GYRO_Z_SIGN          1.0f
#define IMU_MAG_YAW_SIGN         1.0f

// Số mẫu đọc liên tiếp lúc mới bật nguồn khi xe đứng yên (300 mẫu * 5ms ≈ 1.5 giây)
// để tính trung bình sai số tĩnh (bias) của con quay hồi chuyển rồi trừ đi.
#define IMU_GYRO_CALIB_SAMPLES   300    // Stationary samples averaged on boot (~1.5 s)
// Ngưỡng vùng chết cho Gyro Z: nếu tốc độ xoay nhỏ hơn 0.3 độ/giây thì coi như bằng 0
// để tránh hiện tượng góc bị tự trôi dần do nhiễu điện tử lúc xe đứng yên.
#define IMU_GYRO_DEADBAND_DPS    0.3f   // Ignore tiny stationary gyro noise below 0.3 deg/s

// 2D Hard-Iron & Scale calibration values for AK09918 (paste from MODE_IMU_CALIBRATE)
// (Tiếng Việt) Thông số hiệu chuẩn la bàn 2D (khử méo từ trường do sắt thép & nam châm trên khung xe):
//   - OFFSET_X/Y : Tâm lệch của vòng tròn từ trường (Hard-Iron offset, đơn vị microTesla uT)
//   - RADIUS_X/Y : Bán kính 2 trục X/Y để nắn hình elip về hình tròn chuẩn (Soft-Iron scale)
//   - REF_FIELD  : Độ lớn từ trường chuẩn xung quanh xe (~40 uT tùy khu vực)
#define MAG_OFFSET_X_UT          0.0f
#define MAG_OFFSET_Y_UT          0.0f
#define MAG_RADIUS_X_UT          40.0f
#define MAG_RADIUS_Y_UT          40.0f
#define MAG_REF_FIELD_UT         40.0f
// Ngưỡng phát hiện nhiễu từ trường mạnh (từ động cơ DC, bàn sắt, loa...):
// Nếu độ lớn từ trường đo được lệch quá 25% so với mức chuẩn REF_FIELD thì TẠM BỎ QUA la bàn
// và chỉ tin vào Gyro để xe không bị quay loạn.
#define MAG_ANOMALY_RATIO        0.25f  // Reject compass if |B_xy - B_ref| > 25% of B_ref

// Complementary filter weight: 98% short-term Gyro Z + 2% long-term Magnetometer
// (Tiếng Việt) Trọng số bộ lọc bù (Complementary Filter):
// Lấy 98% từ Gyro Z (rất mượt và nhạy trong ngắn hạn nhưng dễ trôi lâu dài)
// + 2% từ La bàn (hơi nhiễu trong ngắn hạn nhưng không bao giờ trôi lâu dài).
#define IMU_COMP_ALPHA           0.98f

// ============================================================================
// 5. CLOSED-LOOP MOTION CONTROL (100 HZ PD HEADING HOLD & ANGLE ROTATION)
// (Tiếng Việt) 5. ĐIỀU KHIỂN CHUYỂN ĐỘNG VÒNG KÍN (TẦN SỐ 100 HZ)
// Vòng kín (Closed-loop) nghĩa là: vừa chạy vừa đọc cảm biến IMU phản hồi để tự
// sửa sai góc liên tục 100 lần mỗi giây, thay vì chạy "mù".
// ============================================================================
// Hậu tố 'UL' = Unsigned Long (số nguyên không dấu 32-bit), tránh tràn số khi tính thời gian bằng micros()/millis().
// 10000 micro-giây = 10 mili-giây => tần số vòng lặp = 1000ms / 10ms = 100 Hz.
#define CONTROL_LOOP_PERIOD_US   10000UL // 10 ms = 100 Hz control loop
// Hệ số P (Proportional - tỷ lệ) cho bộ điều khiển giữ hướng thẳng:
// Xe càng lệch nhiều độ so với hướng mục tiêu thì lực bẻ lái sửa sai càng mạnh (3.0 PWM mỗi độ lệch).
#define HEADING_HOLD_KP          3.0f    // Proportional gain for holding straight heading
// Hệ số D (Derivative - đạo hàm/giảm chấn) dùng tốc độ xoay Gyro Z:
// Giúp hãm đà xoay lại khi xe gần về đúng hướng, tránh bị vẫy đuôi lắc qua lắc lại (overshoot).
#define HEADING_HOLD_KD          0.2f    // Derivative damping gain using Gyro Z rate
// Giới hạn tối đa lực bẻ lái sửa hướng (tối đa ±60 PWM) để tránh bẻ lái quá gắt làm giật xe.
#define HEADING_HOLD_MAX_CORR    60      // Maximum steering omega correction (+/- PWM)

// Các tham số cho lệnh xoay tại chỗ theo đúng góc yêu cầu (ví dụ xoay đúng +90 độ):
#define ROTATE_KP                2.5f    // Proportional gain for in-place closed-loop turns | Hệ số P xoay tại chỗ: còn xa góc đích thì xoay nhanh, càng gần góc đích càng chậm lại cho chính xác
#define ROTATE_MIN_PWM           55      // Minimum PWM needed to overcome static friction | Mức PWM tối thiểu khi xoay tại chỗ (dưới 55 bánh Mecanum bị kẹt ma sát không nhúc nhích được)
#define ROTATE_TOLERANCE_DEG     1.5f    // Stop turning within +/- 1.5 degrees of target | Sai số cho phép: cứ vào trong khoảng ±1.5 độ so với góc đích là coi như đã tới
#define ROTATE_SETTLE_TICKS      3       // Require 3 consecutive settled ticks (30 ms) | Phải nằm yên trong vùng sai số 3 chu kỳ liên tiếp (3 * 10ms = 30ms) mới xác nhận hoàn thành, tránh dừng non khi còn quán tính
#define ROTATE_TIMEOUT_MS        4500UL  // Safety timeout for any single turn | Thời gian chờ tối đa 4.5 giây: nếu bánh xe bị kẹt vào chân bàn không xoay tới đích được thì tự hủy lệnh cho an toàn

// ============================================================================
// 6. INTER-MCU UART LINK (SOFTWARESERIAL D7/D4 <-> ESP32-C6 GPIO 5/4)
// (Tiếng Việt) 6. ĐƯỜNG TRUYỀN UART GIỮA 2 VI ĐIỀU KHIỂN (UNO <-> ESP32-C6)
// ============================================================================
// Wiring (avoids Hardware Serial D0/D1 USB-chip conflict on Arduino Uno):
//   Arduino Uno D7 (RX) <- ESP32-C6 GPIO 5 (TX)  [direct]
//   Arduino Uno D4 (TX) -> ESP32-C6 GPIO 4 (RX)  [via 5V -> 3.3V divider]
//   Arduino Uno GND     -- ESP32-C6 GND
// (Tiếng Việt) Tại sao phải dùng SoftwareSerial trên chân D7/D4 thay vì D0/D1?
// -> Trên Arduino Uno, chân D0/D1 nối trực tiếp với chip USB nạp code. Nếu cắm ESP32 vào
//    D0/D1 sẽ bị xung đột tín hiệu, không nạp code hay bật Serial Monitor debug được.
// Sơ đồ dây:
//   - Uno D7 (Nhận RX) nối thẳng với ESP32 GPIO 5 (Phát TX) vì tín hiệu 3.3V của ESP32 đủ để Uno 5V đọc hiểu là mức HIGH.
//   - Uno D4 (Phát TX) nối qua mạch cầu phân áp 5V -> 3.3V vào ESP32 GPIO 4 (Nhận RX) để bảo vệ chân ESP32 không bị cháy do quá áp 5V.
//   - Nối chung mass (GND) giữa hai bo để có cùng mức điện áp chuẩn 0V.
#define UNO_ESP_RX_PIN           7
#define UNO_ESP_TX_PIN           4

// Watchdog (chó canh an toàn) đường truyền UART:
// Nếu quá 600ms không nhận được lệnh vận tốc mới từ ESP32 (ví dụ ESP32 bị treo, sụt nguồn hay tuột dây),
// Arduino Uno sẽ TỰ ĐỘNG PHANH DỪNG 4 BÁNH để xe không chạy mất kiểm soát đâm vào tường!
#define UART_COMMAND_TIMEOUT_MS  600UL   // Stop motors if ESP32 stops sending velocity commands
// Chu kỳ gửi gói tin trạng thái ST,... từ Uno ngược lên ESP32: mỗi 200ms gửi 1 lần (= 5 lần/giây = 5 Hz).
#define UART_STATUS_PERIOD_MS    200UL   // Send ST,<mode>,<yaw>,<imu>,<rx>,<raw> at 5 Hz

// Kết thúc khối Include Guard #ifndef ARDUINO_PIN_CONFIG_H ở đầu file
#endif // ARDUINO_PIN_CONFIG_H
