/*
 * ============================================================================
 * TỔNG QUAN FILE: UltrasonicSensor.h (Header mảng 3 cảm biến siêu âm HC-SR04)
 * ============================================================================
 * Vai trò trên bộ não ESP32-C6 (Brain):
 *   - Đọc 3 cảm biến siêu âm HC-SR04 lắp theo hình thang phía mũi xe (/-\):
 *       + Trái  (-60 độ), Giữa (0 độ), Phải (+60 độ).
 *   - Bổ sung điểm mù mà LiDAR 2D không nhìn thấy tốt: vật liệu trong suốt (cửa kính,
 *     chai nhựa), vật liệu đen bóng hấp thụ laser, và vật cản thấp ngay sát cản trước.
 *   - Kỹ thuật cốt lõi:
 *       1) Dùng ngắt ngoài phần cứng ISR nằm trong RAM nhanh (IRAM_ATTR) đo cạnh lên/xuống
 *          của chân ECHO -> TUYỆT ĐỐI KHÔNG dùng pulseIn() gây treo CPU 25-30 ms mỗi lần đo
 *          (nếu treo CPU sẽ làm tràn bộ đệm UART 460800 bps của RPLiDAR C1!).
 *       2) Phát xung luân phiên (round-robin) theo thứ tự Trái -> Phải -> Giữa cách nhau 35 ms
 *          để chống nhiễu xuyên âm (acoustic crosstalk) giữa các cảm biến.
 *       3) Lọc trung vị 3 mẫu (3-sample median filter) để loại bỏ nhiễu xung gai (spike).
 *       4) Bảo vệ dữ liệu đa luồng FreeRTOS bằng spinlock và cung cấp cờ dừng khẩn cấp trực tiếp.
 * ============================================================================
 */

// Include Guard: ngăn file header bị nạp trùng nhiều lần trong cùng quá trình biên dịch.
#ifndef ULTRASONIC_SENSOR_H
#define ULTRASONIC_SENSOR_H

// Nạp thư viện lõi Arduino (kiểu uint8_t, bool, v.v.).
#include <Arduino.h>
// Nạp cấu hình chân GPIO và các hằng số siêu âm (NUM_ULTRASONIC_SENSORS, SAFE_FRONT_DISTANCE_CM, ...).
#include "ESP32PinConfig.h"

// Non-blocking, interrupt-driven distance measurements from the 3 front
// trapezoid (/-\) HC-SR04 sensors:
//   - index 0 (Left)   : -60 deg (TRIG=3,  ECHO=2)
//   - index 1 (Center) :   0 deg (TRIG=18, ECHO=6)
//   - index 2 (Right)  : +60 deg (TRIG=19, ECHO=20)
/*
 * Cấu trúc dữ liệu: UltrasonicArrayData
 * - TẠI SAO CẦN: Đóng gói toàn bộ kết quả đo đã lọc nhiễu của cả 3 cảm biến siêu âm kèm dấu thời gian,
 *   trạng thái độ tươi (freshness) và cờ báo nguy hiểm khẩn cấp vào một "ảnh chụp" (snapshot) nhất quán
 *   để các module tránh vật cản và kết hợp cảm biến (Sensor Fusion) đọc an toàn.
 * - HOẠT ĐỘNG: Hàm getUltrasonicData() khóa spinlock, sao chép dữ liệu mới nhất từ 3 kênh cảm biến vào
 *   struct này rồi tính thêm cờ emergency_close trước khi trả về.
 */
struct UltrasonicArrayData {
    // Khoảng cách đã lọc của cảm biến Trái (-60 độ), đơn vị cm (tiện cho in log / ngưỡng cm).
    float         left_cm;
    // Khoảng cách đã lọc của cảm biến Giữa (0 độ - thẳng trước mũi xe), đơn vị cm.
    float         center_cm;
    // Khoảng cách đã lọc của cảm biến Phải (+60 độ), đơn vị cm.
    float         right_cm;
    // Mảng lưu khoảng cách đã lọc của cả 3 cảm biến theo đơn vị milimet (mm) — đồng bộ đơn vị với LiDAR
    // để ghép bản đồ (Sensor Fusion) thuận tiện. Kích thước mảng = NUM_ULTRASONIC_SENSORS (3).
    float         dist_mm[NUM_ULTRASONIC_SENSORS];         // Filtered distance (mm)
    // Mảng lưu mốc thời gian millis() của lần đo hoàn thành (hoặc timeout) gần nhất cho từng cảm biến.
    unsigned long last_update_ms[NUM_ULTRASONIC_SENSORS];  // millis() of last completed echo/timeout
    // Mảng cờ boolean cho biết dữ liệu của từng cảm biến còn "tươi" (mới cập nhật trong giới hạn ULTRASONIC_FRESH_MAX_AGE_MS)
    // hay đã quá cũ (ví dụ cảm biến bị tuột dây không trả echo).
    bool          fresh[NUM_ULTRASONIC_SENSORS];           // True if updated within ULTRASONIC_FRESH_MAX_AGE_MS
    // Cờ bỏ qua độ trễ (bypass) để phanh khẩn cấp ngay lập tức khi vật cản ở quá sát cản trước (< D_EMERGENCY_MM),
    // không cần chờ vòng quét LiDAR 100 ms.
    bool          emergency_close;                         // Direct safety bypass flag (< D_EMERGENCY_MM)
};

// Configure TRIG/ECHO pins, attach CHANGE interrupts (IRAM_ATTR) on all 3 ECHO
// pins, and reset the 3-sample median filter buffers. NEVER uses pulseIn().
// Khởi tạo 3 cảm biến siêu âm: cấu hình chân TRIG làm OUTPUT, ECHO làm INPUT, gắn ngắt ngoài CHANGE (cả cạnh lên và xuống)
// chạy trong IRAM cho cả 3 chân ECHO và reset bộ đệm lọc trung vị 3 mẫu. TUYỆT ĐỐI không dùng pulseIn().
void initUltrasonicSensors();

// Reset sliding median filter history and freshness flags (e.g., after rotating).
// Xóa lịch sử bộ lọc trung vị và đặt lại cờ độ tươi (fresh) về false.
// TẠI SAO CẦN: Khi xe vừa quay thân tại chỗ (ví dụ xoay 90 độ), các mẫu cũ trước khi quay không còn khớp
// với cảnh vật phía trước nữa; gọi hàm này giúp bộ lọc không bị "dính" bóng ma vật cản cũ.
void resetUltrasonicFilter();

// Non-blocking round-robin scheduler (35 ms inter-ping spacing, L -> R -> C).
// Call frequently (e.g., every 10 ms from controlTask) to process completed ISR
// echo captures, enforce echo timeouts, and trigger the next sensor.
// Bộ lập lịch phát xung xoay vòng không chặn (mỗi cảm biến cách nhau 35 ms theo thứ tự Trái -> Phải -> Giữa).
// Phải gọi đều đặn (ví dụ mỗi 10 ms trong controlTask) để:
//   (1) Thu hoạch kết quả xung ECHO mà ISR vừa đo xong hoặc xử lý timeout nếu không có vật cản phản xạ;
//   (2) Kích xung TRIG 10 us cho cảm biến tiếp theo khi đủ khoảng nghỉ 35 ms.
void updateUltrasonicSensors();

// Return the latest denoised & timestamp-checked ultrasonic snapshot (thread-safe).
// Trả về bản sao mới nhất của dữ liệu 3 cảm biến (đã lọc trung vị và kiểm tra độ tươi),
// an toàn đa luồng (thread-safe) nhờ dùng spinlock FreeRTOS.
UltrasonicArrayData getUltrasonicData();

// Convenience wrapper: returns true if distance_cm is valid (> 0) and < threshold_cm.
// Hàm tiện ích kiểm tra nhanh xem khoảng cách đo được có hợp lệ (> 0) và nhỏ hơn ngưỡng phát hiện vật cản không.
// Cú pháp C++: "threshold_cm = SAFE_FRONT_DISTANCE_CM" là tham số mặc định nếu người gọi không truyền ngưỡng riêng.
bool isObstacleDetected(float distance_cm, float threshold_cm = SAFE_FRONT_DISTANCE_CM);

// Project radial distance from sensor_index onto robot-frame 2D coordinates (cm):
//   x_cm : lateral offset (+right, -left)
//   y_cm : forward distance straight ahead
// Chiếu khoảng cách xuyên tâm (radial distance) từ cảm biến số sensor_index lên hệ tọa độ 2D của thân robot (đơn vị cm):
//   - x_cm : độ lệch ngang (+ bên phải, - bên trái)
//   - y_cm : khoảng cách thẳng về phía trước mũi xe
// Lưu ý cú pháp C++: "float& x_cm, float& y_cm" là tham chiếu (pass-by-reference), cho phép hàm ghi trực tiếp
// 2 giá trị kết quả (x_cm và y_cm) ngược ra biến của nơi gọi hàm mà không cần tạo struct phụ.
void projectUltrasonicTo2D(uint8_t sensor_index, float distance_cm, float& x_cm, float& y_cm);

// Kết thúc khối Include Guard #ifndef ULTRASONIC_SENSOR_H.
#endif // ULTRASONIC_SENSOR_H
