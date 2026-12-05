// ============================================================================
// TỔNG QUAN FILE (include/RobotProtocol.h):
// Đây là file "HỢP ĐỒNG GIAO TIẾP" dùng chung cho CẢ HAI BO MẠCH
// (FireBeetle 2 ESP32-C6 và Arduino Uno).
//
// Tại sao cần 1 file chung như thế này?
// -> Để bên gửi (ESP32) và bên nhận (Uno) dùng chính xác cùng 1 tốc độ baud,
//    cùng 1 ký tự mã trạng thái ('I', 'V', 'R') và cùng 1 cú pháp bản tin ASCII,
//    tránh tình trạng "ông nói gà bà hiểu vịt".
// ============================================================================

// Include Guard: đảm bảo file này chỉ được nạp 1 lần duy nhất mỗi khi biên dịch
#ifndef ROBOT_PROTOCOL_H
#define ROBOT_PROTOCOL_H

// Nạp thư viện chuẩn Arduino
#include <Arduino.h>

// ============================================================================
// INTER-MCU UART PROTOCOL (FireBeetle 2 ESP32-C6 <-> Arduino Uno)
// (Tiếng Việt) GIAO THỨC UART GIỮA 2 VI ĐIỀU KHIỂN (ESP32-C6 <-> ARDUINO UNO)
// ============================================================================
// Wiring:
//   ESP32-C6 GPIO 5 (TX) -> Arduino Uno D7 (SoftwareSerial RX) [direct]
//   ESP32-C6 GPIO 4 (RX) <- Arduino Uno D4 (SoftwareSerial TX) [5V -> 3.3V divider]
//   ESP32-C6 GND         -- Arduino Uno GND
//
// Line-oriented ASCII protocol terminated with '\n' at 19200 bps
// (19200 bps is required for reliable SoftwareSerial RX on 16 MHz Arduino Uno):
//
//   ESP32-C6 -> Arduino Uno:
//     V,<vx>,<vy>,<omega>,<hold>\n   Continuous velocity (-255..255).
//                                    hold=1 locks IMU heading when omega==0.
//     R,<delta_deg>,<pwm>\n          Non-blocking closed-loop IMU rotation
//                                    (+deg = CCW left, -deg = CW right).
//     S\n                            Immediate stop & cancel active motion.
//     Z\n                            Reset IMU yaw to 0.0 deg.
//     H\n                            Heartbeat / request status snapshot.
//
//   Arduino Uno -> ESP32-C6:
//     RDY,<imu_ready>\n              Sent once after boot + gyro calibration.
//     ST,<mode>,<yaw>,<imu>,<rx>,<raw>\n  Periodic status (mode: I/V/R).
//     DONE,R,<yaw_deg>\n             Sent when a closed-loop R turn completes.
//
// (Tiếng Việt) Giải thích chi tiết giao thức văn bản từng dòng (kết thúc bằng ký tự xuống dòng '\n'):
// Tại sao dùng chữ ASCII phân tách bằng dấu phẩy (kiểu CSV) thay vì nhị phân?
// -> Rất dễ đọc trực tiếp trên Serial Monitor khi gỡ lỗi, dễ kiểm tra sai sót và nhẹ cho Arduino Uno.
//
// 1. Lệnh ESP32-C6 gửi xuống Arduino Uno:
//    - V,<vx>,<vy>,<omega>,<hold>\n : Lệnh chạy liên tục theo 3 trục Mecanum (-255..255):
//        * vx    : Tiến (+)/Lùi (-)
//        * vy    : Trượt ngang Phải (+)/Trái (-)
//        * omega : Xoay ngược kim đồng hồ - Trái (+)/Cùng kim đồng hồ - Phải (-)
//        * hold  : 1 = bật bộ giữ hướng IMU tự sửa lái cho thẳng khi omega==0; 0 = tắt giữ hướng
//    - R,<delta_deg>,<pwm>\n        : Lệnh xoay tại chỗ đúng góc <delta_deg> (độ) với tốc độ tối đa <pwm>
//                                     (+độ = xoay trái, -độ = xoay phải), không làm treo vòng lặp (non-blocking).
//    - S\n                          : Phanh dừng xe ngay lập tức và hủy mọi lệnh đang chạy.
//    - Z\n                          : Đặt lại góc quay IMU hiện tại về mốc 0.0 độ.
//    - H\n                          : Gói "nhịp tim" (Heartbeat) hỏi thăm & yêu cầu Uno gửi lại trạng thái ngay.
//
// 2. Phản hồi Arduino Uno gửi ngược lên ESP32-C6:
//    - RDY,<imu_ready>\n            : Báo Uno đã khởi động & cân bằng Gyro xong (<imu_ready>: 1=tốt, 0=lỗi).
//    - ST,<mode>,<yaw>,<imu>,<rx>,<raw>\n : Gói trạng thái định kỳ 5 lần/giây:
//        * mode : 'I' (Đứng yên), 'V' (Đang chạy vận tốc), 'R' (Đang xoay góc)
//        * yaw  : Góc quay hiện tại của xe (độ)
//        * imu  : 1 nếu IMU đang hoạt động tốt, 0 nếu không
//        * rx   : Số lệnh hợp lệ Uno đã nhận được (dùng để kiểm tra xem dây UART có truyền thông suốt không)
//        * raw  : Số byte thô Uno đã nhận được (dùng chẩn đoán nếu sai baud hoặc nhiễu dây)
//    - DONE,R,<yaw_deg>\n           : Báo hiệu Uno đã xoay xong lệnh 'R', kèm góc yaw sau khi xoay.
// ============================================================================

// Tốc độ truyền UART chung giữa 2 mạch = 19200 bit/giây (UL = Unsigned Long)
#define INTER_MCU_UART_BAUD      19200UL

// Driver motion mode codes reported in ST,<mode>,...
// (Tiếng Việt) Các mã ký tự đơn (kiểu char, đặt trong dấu nháy đơn ' ') biểu diễn trạng thái hoạt động của Uno
#define DRIVER_MODE_IDLE         'I' // Idle     : Xe đang dừng yên
#define DRIVER_MODE_VELOCITY     'V' // Velocity : Xe đang chạy theo lệnh vận tốc liên tục V,...
#define DRIVER_MODE_ROTATING     'R' // Rotating : Xe đang thực hiện lệnh xoay tại chỗ theo IMU R,...

// 2D LiDAR (RPLiDAR C1) summary clearances (cm) for quick telemetry & legacy compatibility
// (Tiếng Việt) Cấu trúc dữ liệu (struct) gom 5 biến liên quan với nhau thành 1 nhóm duy nhất,
// lưu khoảng cách trống gần nhất ở 4 phía (trước/trái/phải/sau, đơn vị cm) rút gọn từ LiDAR
// để in log nhanh gọn và tương thích với phần hiển thị cũ.
struct LidarSectorData {
    float front_cm; // Khoảng cách vật cản gần nhất phía trước (cm)
    float left_cm;  // Khoảng cách vật cản gần nhất bên trái (cm)
    float right_cm; // Khoảng cách vật cản gần nhất bên phải (cm)
    float rear_cm;  // Khoảng cách vật cản gần nhất phía sau (cm)
    bool  is_valid; // Cờ đúng/sai (true/false): true nếu dữ liệu LiDAR đang còn mới và hợp lệ
};

// Kết thúc khối Include Guard #ifndef ROBOT_PROTOCOL_H
#endif // ROBOT_PROTOCOL_H
