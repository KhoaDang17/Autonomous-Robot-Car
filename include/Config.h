// ============================================================================
// include/Config.h - Bảng cấu hình chung cho cả ESP32-C6 và Arduino Uno
// Mọi chân cắm, tốc độ và ngưỡng khoảng cách đều tập trung tại đây để dễ sửa.
// ============================================================================
#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ----------------------------------------------------------------------------
// 1. GIAO TIẾP UART GIỮA ESP32-C6 VÀ ARDUINO UNO
//    ESP32 GPIO 5 (TX) -> Uno D7 (RX) [nối thẳng]
//    ESP32 GPIO 4 (RX) <- Uno D4 (TX) [qua cầu phân áp 5V -> 3.3V]
// ----------------------------------------------------------------------------
#define USB_BAUD              115200UL
#define LINK_BAUD             19200UL

#define ESP_LINK_RX_PIN       4
#define ESP_LINK_TX_PIN       5
#define UNO_LINK_RX_PIN       7
#define UNO_LINK_TX_PIN       4

// ----------------------------------------------------------------------------
// 2. CHÂN CẮM ARDUINO UNO (MOTOR SHIELD + GYRO IMU)
// ----------------------------------------------------------------------------
#define CAR_SDA_PIN           3       // Software I2C cho mạch STC8 (0x30)
#define CAR_SCL_PIN           5

#define GYRO_Z_SIGN           1.0f    // Đổi thành -1.0f nếu quay trái bị âm góc
#define HEADING_KP            3.0f    // Hệ số giữ thẳng (lệch 1 độ -> bù 3 PWM)
#define HEADING_MAX_CORR      50      // Giới hạn lực bù lái tối đa (±50 PWM)
#define UNO_WATCHDOG_MS       600UL   // Mất tín hiệu ESP32 quá 600ms -> tự dừng

// ----------------------------------------------------------------------------
// 3. CHÂN CẮM ESP32-C6 (RPLIDAR C1 + 3 SIÊU ÂM HC-SR04)
// ----------------------------------------------------------------------------
#define LIDAR_RX_PIN          17      // Dây vàng (TX) của RPLiDAR C1
#define LIDAR_TX_PIN          16      // Dây xanh lá (RX) của RPLiDAR C1
#define LIDAR_BAUD            460800UL
#define LIDAR_ANGLE_OFFSET    0.0f    // Bù góc nếu mũi tên LiDAR không chỉ thẳng trước

// 3 cảm biến siêu âm hình thang phía trước: Trái (-60°), Giữa (0°), Phải (+60°)
#define US_LEFT_TRIG          3
#define US_LEFT_ECHO          2
#define US_CENTER_TRIG        18
#define US_CENTER_ECHO        6
#define US_RIGHT_TRIG         19
#define US_RIGHT_ECHO         20

// Khoảng cách từ tâm LiDAR ra 4 mép xe (cm) để quy đổi về khoảng cách từ cản xe
#define LIDAR_OFFSET_FRONT_CM 16.0f
#define LIDAR_OFFSET_LEFT_CM  12.0f
#define LIDAR_OFFSET_RIGHT_CM 9.0f
#define LIDAR_OFFSET_REAR_CM  8.0f

// ----------------------------------------------------------------------------
// 4. NGƯỠNG TRÁNH VẬT CẢN (TÍNH TỪ MÉP THÂN XE, ĐƠN VỊ: CM) & TỐC ĐỘ (PWM)
// ----------------------------------------------------------------------------
#define DIST_DANGER_CM        20.0f   // < 20 cm: quá gần -> lùi & xoay ngay
#define DIST_AVOID_CM         50.0f   // < 50 cm: bắt đầu né sang phía rộng hơn
#define DIST_SIDE_CM          18.0f   // < 18 cm: quá sát tường bên hông -> né nhẹ
#define DIST_REAR_SAFE_CM     20.0f   // > 20 cm sau đuôi mới cho phép lùi

#define SPEED_FORWARD         95      // Tốc độ chạy thẳng (0..255)
#define SPEED_STRAFE          100     // Tốc độ trượt ngang Mecanum
#define SPEED_TURN            85      // Tốc độ xoay tại chỗ
#define SPEED_BACK            85      // Tốc độ lùi ngắn

#endif // CONFIG_H
