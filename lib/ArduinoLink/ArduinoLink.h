/*
 * ============================================================================
 * TỔNG QUAN FILE: ArduinoLink.h (Header giao tiếp UART giữa ESP32-C6 và Arduino Uno)
 * ============================================================================
 * Vai trò trên bộ não ESP32-C6 (Brain):
 *   - Trong kiến trúc 2 vi điều khiển của xe tự hành:
 *       + ESP32-C6 đóng vai trò "Bộ não" (đọc LiDAR, siêu âm, tính toán tránh vật cản).
 *       + Arduino Uno đóng vai trò "Trình điều khiển động cơ + IMU" (băm xung PWM cho
 *         4 bánh Mecanum và đọc cảm biến góc xoay Grove IMU).
 *   - File header này khai báo cấu trúc dữ liệu (ArduinoTelemetry) và các hàm công khai
 *     để ESP32-C6 giao tiếp với Arduino Uno qua cổng nối tiếp phần cứng UART1 (Serial1):
 *       + Gửi lệnh điều khiển dạng văn bản ASCII kết thúc bằng '\n':
 *           * V,<vx>,<vy>,<omega>,<hold> : Chạy theo vận tốc liên tục (Mecanum + giữ hướng IMU)
 *           * R,<delta_deg>,<pwm>        : Quay tại chỗ một góc đóng vòng theo IMU
 *           * S                          : Dừng khẩn cấp ngay lập tức
 *           * Z                          : Đặt lại góc yaw IMU về 0 độ
 *           * H                          : Gửi nhịp tim (heartbeat) hỏi trạng thái Uno
 *       + Nhận và phân tích gói phản hồi từ Uno theo kiểu non-blocking (không treo CPU):
 *           * RDY  : Uno vừa khởi động xong
 *           * ST   : Gói trạng thái định kỳ (chế độ, góc yaw, IMU, số gói nhận, byte thô)
 *           * DONE : Báo đã hoàn thành lệnh quay R
 * ============================================================================
 */

// Include Guard (bảo vệ chống nạp trùng file header):
// Nếu hằng ARDUINO_LINK_H chưa được định nghĩa, trình biên dịch sẽ định nghĩa nó và đọc phần bên dưới.
// Nếu file này bị #include nhiều lần trong cùng một đơn vị biên dịch, lần sau sẽ bị bỏ qua để tránh lỗi khai báo trùng.
#ifndef ARDUINO_LINK_H
#define ARDUINO_LINK_H

// Nạp thư viện lõi Arduino (cung cấp kiểu uint8_t, bool, Serial1, millis(), v.v.).
#include <Arduino.h>
// Nạp cấu hình chân GPIO của ESP32-C6 (chứa ARDUINO_UART_RX_PIN, ARDUINO_UART_TX_PIN, baud rate...).
#include "ESP32PinConfig.h"
// Nạp các hằng số giao thức dùng chung giữa ESP32-C6 và Uno (như DRIVER_MODE_IDLE = 'I').
#include "RobotProtocol.h"

/*
 * Cấu trúc dữ liệu: ArduinoTelemetry
 * - TẠI SAO CẦN: ESP32-C6 cần biết Arduino Uno có đang sống không, động cơ đang ở chế độ nào,
 *   góc quay thân xe (yaw) hiện tại là bao nhiêu và đường truyền UART có bị đứt dây hay không.
 *   Gom toàn bộ các thông số này vào một struct giúp truyền đi gọn gàng giữa các module.
 * - HOẠT ĐỘNG: Hàm pollArduinoLink() liên tục cập nhật biến nội bộ kiểu ArduinoTelemetry mỗi khi
 *   nhận được dòng văn bản hợp lệ từ Uno; các task khác gọi getArduinoTelemetry() để lấy bản sao mới nhất.
 */
struct ArduinoTelemetry {
    // Kiểu bool (true/false): true nếu Uno có phản hồi trong vòng 1000 ms gần nhất (đường truyền còn sống).
    bool          link_alive;     // True if Uno has replied within the last 1000 ms
    // true ngay sau khi ESP32 nhận được ít nhất 1 gói RDY hoặc ST từ Uno (chứng tỏ Uno đã chạy xong setup).
    bool          driver_ready;   // True once RDY or ST has been received from Uno
    // true nếu Uno báo cảm biến con quay hồi chuyển / IMU Grove khởi tạo thành công.
    bool          imu_ready;      // True if Uno reports Grove IMU ready
    // Kiểu char (1 ký tự ASCII): lưu chế độ hoạt động hiện tại của Uno ('I'=đứng yên, 'V'=chạy vận tốc, 'R'=đang quay góc).
    char          driver_mode;    // DRIVER_MODE_IDLE ('I'), VELOCITY ('V'), ROTATING ('R')
    // Kiểu float (số thực dấu phẩy động 32-bit): góc hướng mũi xe (yaw, đơn vị độ) do IMU trên Uno tính toán.
    float         yaw_deg;        // Latest fused IMU yaw reported by Uno (deg)
    // Kiểu unsigned long (số nguyên không dấu 32-bit trên ESP32): tổng số lệnh hợp lệ Uno đã nhận được từ ESP32.
    unsigned long rx_count;       // Total valid commands Arduino Uno has received from ESP32
    // Tổng số byte thô (kể cả nhiễu) mà chân RX của Uno đã nhận; nếu bằng 0 chứng tỏ đứt dây/sai chân/sai baud.
    unsigned long raw_bytes;      // Total raw UART bytes seen on Uno RX (0 = wire/pin issue)
    // Thời điểm millis() (tính bằng mili-giây từ lúc ESP32 khởi động) của gói tin hợp lệ gần nhất từ Uno.
    unsigned long last_rx_ms;     // millis() of most recent valid packet from Uno
};

// Initialize UART1 (Serial1) on ESP32-C6 (RX=GPIO 4, TX=GPIO 5) at 115200 bps.
// Keeps UART0 (Serial0 native RX=17, TX=16) free for RPLiDAR C1.
// Khởi tạo cổng UART1 (Serial1) trên ESP32-C6 (RX=GPIO 4, TX=GPIO 5) tốc độ 115200 bps để nói chuyện với Uno.
// TẠI SAO: Dành riêng cổng UART0 phần cứng (RX=17, TX=16) cho cảm biến RPLiDAR C1 tốc độ cao 460800 bps.
// HOẠT ĐỘNG: Reset Serial1, cấu hình chân RX/TX, xả sạch byte rác ban đầu và đưa các biến trạng thái về mặc định.
void initArduinoLink();

// Non-blocking parser for telemetry lines arriving from Arduino Uno.
// Hàm đọc và giải mã phản hồi từ Arduino Uno theo kiểu KHÔNG CHẶN (non-blocking).
// TẠI SAO: Nếu dùng readStringUntil() sẽ gây treo CPU chờ '\n', làm trễ vòng lặp điều khiển xe.
// HOẠT ĐỘNG: Chỉ đọc các byte đã sẵn có trong bộ đệm Serial1, ghép vào mảng rx_buf đến khi gặp '\n' rồi phân tích;
// đồng thời kiểm tra timeout 1000 ms để đánh dấu link_alive = false nếu mất kết nối.
void pollArduinoLink();

// Send continuous velocity command V,<vx>,<vy>,<omega>,<hold>\n.
// Gửi lệnh điều khiển vận tốc liên tục dạng "V,<vx>,<vy>,<omega>,<hold>\n" sang Arduino Uno.
// TẠI SAO: Cho phép xe Mecanum đi tiến/lùi (vx), đi ngang trái/phải (vy), xoay thân (omega) đồng thời.
// Lưu ý cú pháp C++: "bool hold_heading = true" là tham số mặc định — nếu người gọi bỏ qua tham số thứ 4,
// trình biên dịch tự hiểu hold_heading = true (bật chế độ khóa hướng bằng IMU giúp xe đi thẳng không bị lệch).
void sendVelocityCmd(int vx, int vy, int omega, bool hold_heading = true);

// Send non-blocking closed-loop IMU rotation command R,<delta_deg>,<pwm>\n.
// (+delta_deg = CCW left, -delta_deg = CW right).
// Gửi lệnh quay tại chỗ một góc tương đối dạng "R,<delta_deg>,<pwm>\n" sang Uno (không chặn ESP32).
// TẠI SAO: Để Uno tự dùng vòng phản hồi kín IMU quay chính xác đúng góc yêu cầu rồi báo "DONE,R,<yaw>".
// Quy ước dấu: +delta_deg là quay ngược chiều kim đồng hồ (rẽ trái), -delta_deg là quay cùng chiều kim đồng hồ (rẽ phải).
// Tham số pwm có kiểu uint8_t (số nguyên không dấu 8-bit, giá trị 0..255) quy định tốc độ quay động cơ.
void sendRotateCmd(float delta_deg, uint8_t pwm);

// Send immediate stop command S\n.
// Gửi lệnh dừng khẩn cấp "S\n" yêu cầu Arduino Uno ngắt công suất toàn bộ 4 động cơ ngay lập tức.
void sendStopCmd();

// Send IMU yaw reset command Z\n.
// Gửi lệnh "Z\n" yêu cầu Arduino Uno đặt mốc góc hướng IMU (yaw) hiện tại về 0 độ.
void sendZeroYawCmd();

// Send heartbeat / status query H\n.
// Gửi lệnh "H\n" (heartbeat) để hỏi trạng thái Uno và giữ cho cơ chế watchdog trên Uno biết ESP32 còn sống.
void sendHeartbeatCmd();

// Return latest parsed telemetry from Arduino Uno.
// Trả về bản sao (copy by value) của struct ArduinoTelemetry chứa thông tin trạng thái mới nhất từ Uno.
ArduinoTelemetry getArduinoTelemetry();

// Return true once when Arduino Uno reports DONE,R,<yaw> for the active rotation.
// Kiểm tra và "tiêu thụ" (consume) cờ hoàn thành phép quay:
// TẠI SAO: Tránh việc logic điều khiển xử lý lặp lại 1 lần quay xong nhiều lần ở các chu kỳ loop tiếp theo.
// HOẠT ĐỘNG: Nếu Uno đã gửi "DONE,R,<yaw>", hàm trả về true đúng 1 lần rồi tự xóa cờ về false.
bool consumeRotateDone();

// Kết thúc khối Include Guard #ifndef ARDUINO_LINK_H ở đầu file.
#endif // ARDUINO_LINK_H
