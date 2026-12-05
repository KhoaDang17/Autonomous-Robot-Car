/*
 * ============================================================================
 * TỔNG QUAN FILE: LidarSensor.h (Header driver cảm biến laser 360° RPLiDAR C1)
 * ============================================================================
 * Vai trò trên bộ não ESP32-C6 (Brain):
 *   - Khai báo giao diện, cấu trúc dữ liệu và các hàm tiện ích cho driver cảm biến
 *     SLAMTEC RPLiDAR C1 kết nối qua cổng phần cứng UART0 (Serial0: RX=GPIO17, TX=GPIO16)
 *     ở tốc độ cực cao 460800 bps (~25 KB/giây luồng nhị phân liên tục).
 *   - Các tính năng kiến trúc cốt lõi của driver này:
 *       1) Giải mã luồng nhị phân 5 byte/điểm của RPLiDAR C1 thành mảng 72 sector
 *          (mỗi sector rộng 5°, phủ trọn vòng tròn 360° từ -180° đến +175°), dùng bộ nhớ
 *          tĩnh hoàn toàn (zero heap allocation, không cấp phát động malloc/new).
 *       2) Bộ đệm kép (double-buffering) kết hợp thuật toán giữ vật thể mảnh (chân ghế
 *          đen/inox chỉ dính 1 tia laser) nhờ đối chiếu sector lân cận và lưu lịch sử
 *          vòng quét trước (temporal persistence), đồng thời lọc bỏ nhiễu bụi đơn lẻ.
 *       3) Cơ chế máy trạng thái khởi động/khám sức khỏe và watchdog tự động khôi phục
 *          khi LiDAR bị treo hoặc vào trạng thái Protection Stop.
 *       4) Bảo vệ dữ liệu chia sẻ giữa lidarTask (ưu tiên cao nhất) và controlTask bằng
 *          spinlock FreeRTOS siêu nhẹ (portMUX_TYPE).
 * ============================================================================
 */

// Include Guard: đảm bảo file header chỉ được biên dịch 1 lần duy nhất cho mỗi đơn vị biên dịch.
#ifndef LIDAR_SENSOR_H
#define LIDAR_SENSOR_H

// Nạp thư viện lõi Arduino (kiểu uint8_t, uint16_t, uint32_t, bool...).
#include <Arduino.h>
// Nạp cấu hình chân UART0 và các hằng số LiDAR (LIDAR_NUM_SECTORS = 72, LIDAR_SECTOR_WIDTH_DEG = 5.0f...).
#include "ESP32PinConfig.h"
// Nạp các hằng số giao thức robot dùng chung.
#include "RobotProtocol.h"

// Driver state machine status for diagnostics & telemetry
/*
 * Kiểu liệt kê: LidarDriverState (kiểu nền uint8_t = 1 byte tiết kiệm RAM)
 * - TẠI SAO CẦN: Cho phép hệ thống giám sát, màn hình log/telemetry biết chính xác driver LiDAR
 *   đang ở giai đoạn nào (đang kiểm tra sức khỏe, đang reset, đang quay lấy đà hay đã phát dữ liệu ổn định).
 * - HOẠT ĐỘNG: Máy trạng thái nội bộ bên trong LidarSensor.cpp cập nhật biến diag.state mỗi khi chuyển pha.
 *   Cú pháp C++11 "enum LidarDriverState : uint8_t" ép trình biên dịch dùng đúng 1 byte thay vì int 4 byte.
 */
enum LidarDriverState : uint8_t {
    // 0: Vừa khởi tạo UART0 / đang gửi lệnh STOP để làm sạch trạng thái trước khi bắt đầu.
    LIDAR_STATE_INIT = 0,
    // 1: Đang gửi lệnh GET_HEALTH (0xA5 0x52) và chờ LiDAR báo tình trạng phần cứng.
    LIDAR_STATE_HEALTH_CHECK,
    // 2: Phát hiện lỗi hoặc Protection Stop -> đang gửi lệnh RESET mềm (0xA5 0x40) và chờ 600 ms.
    LIDAR_STATE_RESETTING,
    // 3: Sức khỏe tốt -> đang gửi lệnh SCAN (0xA5 0x20) và chờ nhận bộ mô tả phản hồi 7 byte.
    LIDAR_STATE_STARTING_SCAN,
    // 4: Đã nhận mô tả SCAN -> mô-tơ quang học của LiDAR đang tăng tốc lên ~10 Hz (chờ gói đo đầu tiên).
    LIDAR_STATE_SPINNING_UP,
    // 5: Hoạt động bình thường — đang nhận đều đặn các vòng quét 360° hợp lệ.
    LIDAR_STATE_STREAMING,
    // 6: Đã dừng quét theo yêu cầu chủ động (gọi stopLidarSensor()).
    LIDAR_STATE_STOPPED,
    // 7: Bị timeout/lỗi giao tiếp -> đang trong pha chờ backoff để tự động khôi phục (recovery).
    LIDAR_STATE_ERROR
};

// Double-buffered 360-degree polar sector scan (static memory, zero heap allocation).
// Sector index i in [0, LIDAR_NUM_SECTORS - 1]:
//   center angle = (i - LIDAR_CENTER_SECTOR_IDX) * LIDAR_SECTOR_WIDTH_DEG
//   i = 0  -> -180 deg (rear)
//   i = 18 ->  -90 deg (left)
//   i = 24 ->  -60 deg (front-left)
//   i = 36 ->    0 deg (dead ahead)
//   i = 48 ->  +60 deg (front-right)
//   i = 54 ->  +90 deg (right)
//   i = 71 -> +175 deg (rear-right)
/*
 * Cấu trúc dữ liệu: LidarPolarScan
 * - TẠI SAO CẦN: Thay vì lưu hàng trăm điểm (góc, khoảng cách) rời rạc khó xử lý cho thuật toán tránh vật cản,
 *   driver gom toàn bộ vòng quét 360° vào đúng 72 ô góc cố định (mỗi ô 5°, chiếm chỉ 72 * 4 = 288 byte RAM tĩnh).
 *   Quy ước góc theo thân robot: 0° là thẳng phía trước (sector 36), góc âm là bên trái, góc dương là bên phải.
 * - HOẠT ĐỘNG: Driver ghi ngầm vào bộ đệm sau (back buffer), khi quay đủ 1 vòng 360° thì đẩy đồng bộ sang
 *   bộ đệm trước (front buffer kiểu LidarPolarScan) dưới spinlock để các task khác sao chép bằng getLidarScanSnapshot().
 */
struct LidarPolarScan {
    // Mảng 72 khoảng cách đại diện cho 72 sector (đơn vị mm):
    //   - Nếu sector có >= 2 tia phản xạ: lưu giá trị nhỏ THỨ HAI (chống nhiễu bụi 1 điểm).
    //   - Nếu sector chỉ có 1 tia (vật mảnh như chân ghế): giữ lại nếu được xác nhận bởi sector kề hoặc vòng quét trước.
    //   - Nếu không có vật cản: mang giá trị trần LIDAR_MAX_AVOID_MM (4000 mm).
    float         sector_mm[LIDAR_NUM_SECTORS];  // 2nd-smallest valid distance (mm), or LIDAR_MAX_AVOID_MM
    // Số điểm hợp lệ (qua lọc chất lượng và dải khoảng cách) tích lũy được trong vòng quét 360° gần nhất (kiểu uint16_t: 0..65535).
    uint16_t      valid_points;                  // Filtered valid points accumulated in last 360 deg scan
    // Tổng số gói 5 byte đúng bit kiểm tra (kể cả điểm khoảng cách 0 hoặc ngoài tầm) trong vòng quét gần nhất.
    uint16_t      raw_points;                    // Total valid-checksum packets in last 360 deg scan
    // Tần số quay thực đo của đầu LiDAR tính theo vòng/giây (Hz), với RPLiDAR C1 bình thường khoảng ~10.0 Hz (100 ms/vòng).
    float         scan_hz;                       // Measured revolution rate (typically ~10.0 Hz)
    // Thời điểm millis() lúc vòng quét này hoàn thành và được xuất bản (dùng để kiểm tra dữ liệu còn tươi không).
    unsigned long last_scan_ms;                  // millis() when this scan finished
    // true nếu đã có dữ liệu vòng quét và tuổi dữ liệu nhỏ hơn LIDAR_SCAN_FRESH_MAX_AGE_MS; ngược lại false.
    bool          is_valid;                      // True if scan is populated and fresher than LIDAR_SCAN_FRESH_MAX_AGE_MS
};

/*
 * Cấu trúc dữ liệu: LidarDiagnostics
 * - TẠI SAO CẦN: Gom toàn bộ các bộ đếm chẩn đoán sức khỏe và chất lượng đường truyền UART của LiDAR
 *   để gỡ lỗi phần cứng (xem có bị nhiễu dây gây resync, sụt nguồn gây recovery, hay lỗi mô-tơ không).
 * - HOẠT ĐỘNG: Được cập nhật bên trong LidarSensor.cpp và đọc an toàn qua getLidarDiagnostics().
 */
struct LidarDiagnostics {
    // Trạng thái hiện tại của máy trạng thái driver LiDAR.
    LidarDriverState state;
    // Mã sức khỏe trả về từ lệnh GET_HEALTH: 0 = Tốt (Good), 1 = Cảnh báo (Warning), 2 = Dừng bảo vệ (Protection Stop).
    uint8_t          health_status;     // 0=Good, 1=Warning, 2=Protection Stop
    // Mã lỗi phần cứng 16-bit đi kèm khi health_status != 0 (xem datasheet RPLiDAR C1).
    uint16_t         health_error_code;
    // Tổng số vòng quét 360° hoàn chỉnh đã xuất bản thành công kể từ lúc khởi động (kiểu uint32_t không dấu 32-bit).
    uint32_t         scan_count;
    // Số lần cửa sổ trượt 5 byte bị lệch khung và phải dịch từng byte để tái đồng bộ (resync); tăng nhanh chứng tỏ nhiễu UART.
    uint32_t         resync_count;
    // Số lần watchdog phải kích hoạt quy trình tự khôi phục vì LiDAR treo/mất gói tin.
    uint32_t         recovery_count;
    // Tần số quay đo được gần nhất (Hz).
    float            scan_hz;
    // Số điểm hợp lệ của vòng quét gần nhất.
    uint16_t         last_valid_points;
};

// Convert robot-relative angle [-180, +180) deg (0=front, -Left, +Right) to sector index [0..71].
/*
 * Hàm inline: lidarAngleToSector(float angle_deg)
 * - TẠI SAO CẦN: Quy đổi nhanh một góc liên tục theo hệ tọa độ robot [-180°, +180°) (0°=trước, âm=trái, dương=phải)
 *   thành chỉ số nguyên của sector [0..71] tương ứng.
 * - TẠI SAO DÙNG "inline": Hàm nhỏ và được gọi hàng nghìn lần mỗi giây (mỗi điểm laser 1 lần). Từ khóa "inline"
 *   cho phép định nghĩa trực tiếp trong file .h và gợi ý trình biên dịch chèn thẳng mã máy vào chỗ gọi, bỏ chi phí gọi hàm.
 * - HOẠT ĐỘNG:
 *     + Cộng 180° để dịch miền [-180, +180) về [0, 360).
 *     + Cộng thêm nửa độ rộng sector (+2.5°) để làm tròn gần nhất (ví dụ góc trong [-2.5°, +2.5°) đều rơi vào sector 36 = 0°).
 *     + Chuẩn hóa vòng tròn về [0, 360) bằng 2 vòng while, rồi chia cho 5° để lấy chỉ số nguyên [0..71].
 */
inline int lidarAngleToSector(float angle_deg) {
    // Dịch gốc -180° về 0 và cộng nửa bề rộng sector (2.5°) để tâm mỗi sector nằm đúng bội số của 5°.
    float shifted = angle_deg + 180.0f + (LIDAR_SECTOR_WIDTH_DEG * 0.5f);
    // Đưa góc âm về miền [0, 360) bằng cách cộng lặp 360°.
    while (shifted < 0.0f)    shifted += 360.0f;
    // Đưa góc >= 360° (ví dụ góc +178° + 182.5° = 360.5° quay về 0.5° -> sector 0 ở phía sau -180°) về [0, 360).
    while (shifted >= 360.0f) shifted -= 360.0f;
    // Chia cho 5.0f và ép sang int (cắt phần thập phân) để ra chỉ số sector từ 0 đến 71.
    int idx = static_cast<int>(shifted / LIDAR_SECTOR_WIDTH_DEG);
    // Kiểm tra bảo vệ phòng sai số dấu phẩy động ở biên: nếu vượt ngoài [0..71] thì quay về sector 0.
    if (idx < 0 || idx >= LIDAR_NUM_SECTORS) {
        idx = 0;
    }
    return idx;
}

// Convert sector index [0..71] to its center angle in [-180, +175] deg.
/*
 * Hàm inline: lidarSectorToAngleDeg(int sector_idx)
 * - TẠI SAO CẦN: Phép biến đổi ngược của lidarAngleToSector — đổi chỉ số sector [0..71] sang góc tâm (độ)
 *   để thuật toán tránh vật cản biết hướng di chuyển tương ứng với từng sector.
 * - HOẠT ĐỘNG: Trừ đi chỉ số tâm phía trước (LIDAR_CENTER_SECTOR_IDX = 36) rồi nhân với 5°/sector:
 *   ví dụ sector 36 -> 0°, sector 24 -> -60°, sector 48 -> +60°.
 */
inline float lidarSectorToAngleDeg(int sector_idx) {
    return static_cast<float>(sector_idx - LIDAR_CENTER_SECTOR_IDX) * LIDAR_SECTOR_WIDTH_DEG;
}

// Initialize UART0 (Serial0: RX=GPIO17, TX=GPIO16 @ 460800 bps, 4096-byte RX buffer)
// and prime the RPLiDAR C1 startup handshake state machine.
// Khởi tạo cổng UART0 phần cứng ở 460800 bps với bộ đệm nhận lớn 4096 byte (tránh tràn byte khi đang chạy đa luồng)
// và đưa máy trạng thái bắt tay RPLiDAR C1 về bước đầu tiên (FSM_STOP_SEND).
void initLidarSensor();

// Non-blocking driver step: call continuously from the highest-priority FreeRTOS lidarTask.
// Returns true if bytes were actively processed (caller can yield lightly or continue).
// Một bước thực thi KHÔNG CHẶN của driver LiDAR: gọi liên tục trong FreeRTOS task lidarTask (ưu tiên cao nhất).
// Trả về true nếu trong lượt gọi này có byte dữ liệu thực sự được đọc/xử lý (giúp lidarTask quyết định có nên
// tiếp tục hút dữ liệu ngay hay nhường CPU 1 tick bằng vTaskDelay để khỏi đói các task khác).
bool pollLidarSensor();

// Request RPLiDAR C1 to stop scanning & spin down motor (sends STOP 0xA5 0x25).
// Đặt yêu cầu dừng quét và hạ tốc mô-tơ RPLiDAR C1 (an toàn đa luồng: chỉ bật cờ, lidarTask sẽ tự gửi lệnh STOP 0xA5 0x25).
void stopLidarSensor();

// Restart scanning sequence if previously stopped.
// Đặt yêu cầu khởi động lại chuỗi quét nếu trước đó đã gọi stopLidarSensor() (an toàn đa luồng).
void startLidarSensor();

// Thread-safe copy of the latest published 72-sector polar scan snapshot.
// Sao chép an toàn đa luồng (dưới spinlock) bản đồ 72 sector mới nhất vào biến tham chiếu "out",
// đồng thời tự động đánh dấu out.is_valid = false nếu vòng quét đã quá hạn độ tươi.
void getLidarScanSnapshot(LidarPolarScan& out);

// Thread-safe copy of driver diagnostics for telemetry logging.
// Trả về bản sao an toàn đa luồng của toàn bộ thông tin chẩn đoán LidarDiagnostics để in log/telemetry.
LidarDiagnostics getLidarDiagnostics();

// Human-readable name for LidarDriverState.
// Đổi giá trị enum LidarDriverState sang chuỗi ký tự dễ đọc (như "OK", "SPINUP", "RECOVER") để hiển thị log.
// Trả về "const char*" (con trỏ tới chuỗi hằng nằm trong Flash, không thể sửa đổi và không tốn RAM động).
const char* lidarStateToString(LidarDriverState state);

// Kết thúc khối Include Guard #ifndef LIDAR_SENSOR_H.
#endif // LIDAR_SENSOR_H
