/*
 * ============================================================================
 * TỔNG QUAN FILE: NavigationLogic.h (Thư viện Điều hướng Tự hành — Bộ não ESP32-C6)
 * ============================================================================
 * Vai trò trong hệ thống xe robot tự hành Mecanum:
 * - File header (.h) này khai báo "giao diện công khai" (API, các kiểu dữ liệu
 *   enum và struct) cho toàn bộ bộ não điều hướng tự hành cài đặt trong
 *   NavigationLogic.cpp.
 * - Các khối chức năng chính mà module NavigationLogic đảm nhiệm:
 *   1. Hợp nhất cảm biến (Sensor Fusion) kiểu "lấy giá trị nhỏ nhất an toàn"
 *      (Conservative Minimum Fusion) giữa RPLiDAR C1 360° (72 cung, mỗi cung 5°,
 *      đặt ở độ cao ~26 cm) và 3 cảm biến siêu âm HC-SR04 (đặt ở độ cao ~2.5 cm
 *      để bắt gầm ghế/chân bàn thấp mà LiDAR quét vọt qua đầu).
 *   2. Hộp va chạm chữ nhật bất đối xứng (Asymmetric Rectangular Swept Footprint):
 *      chiếu các tia phía trước sang tọa độ Đề-các (x, y) để phát hiện vật mỏng
 *      (chân ghế) có thể cọ vào góc bánh Mecanum lệch tâm (trái 120 mm, phải 90 mm).
 *   3. Làm phồng vật cản bất đối xứng (Asymmetric C-Space Obstacle Inflation):
 *      mở rộng góc vật cản theo đúng bề rộng thật lệch trái/phải của khung xe +
 *      lề an toàn 45 mm để coi robot như một "điểm" đi lọt qua khe trống.
 *   4. Tìm thung lũng trống VFH-lite (Vector Field Histogram rút gọn): tìm khe
 *      trống tốt nhất phía trước (góc nhìn 240°) hoặc toàn vòng 360° để tránh mượt.
 *   5. Máy trạng thái hữu hạn (FSM - Finite State Machine) điều khiển hành vi:
 *      đi thẳng giữ hướng IMU, lái tránh mượt kết hợp chạy ngang Mecanum (strafe)
 *      + xoay nhẹ, né hông (side strafe nudge), dừng tính góc xoay IMU, lùi khẩn
 *      cấp, thoát ngõ cụt (dead-end escape), kèm bộ nhớ chống dao động (hysteresis
 *      & anti-oscillation memory).
 * ============================================================================
 */

// Include Guard (khóa chống nạp trùng file header):
// #ifndef nghĩa là "nếu chưa định nghĩa macro NAVIGATION_LOGIC_H" thì mới biên dịch phần bên trong.
// Giúp tránh lỗi "redefinition" (định nghĩa lại enum/struct/hàm) khi nhiều file .cpp cùng #include file này.
#ifndef NAVIGATION_LOGIC_H
#define NAVIGATION_LOGIC_H

// Nạp thư viện lõi Arduino (cung cấp các kiểu chuẩn như uint8_t, millis(), constrain()...)
#include <Arduino.h>
// Nạp file cấu hình chân cắm, kích thước hình học xe và các ngưỡng khoảng cách (mm, PWM, ms)
#include "ESP32PinConfig.h"
// Nạp giao thức truyền thông UART giữa ESP32-C6 và Arduino Uno (các lệnh vận tốc, xoay, chế độ driver)
#include "RobotProtocol.h"
// Nạp kiểu dữ liệu UltrasonicArrayData và hàm quản lý 3 cảm biến siêu âm HC-SR04
#include "UltrasonicSensor.h"
// Nạp kiểu dữ liệu LidarPolarScan, số cung LIDAR_NUM_SECTORS (72) và hàm quy đổi góc <-> cung
#include "LidarSensor.h"

/*
 * ============================================================================
 * ENUM NavState: CÁC TRẠNG THÁI CỦA MÁY TRẠNG THÁI ĐIỀU HƯỚNG (NAVIGATION FSM)
 * ============================================================================
 * Tại sao cần enum này?
 * - Thay vì dùng hàng loạt biến bool rời rạc (isBackingUp, isTurning, isPaused...)
 *   dễ gây xung đột logic, ta gom toàn bộ hành vi của xe vào một máy trạng thái
 *   hữu hạn (FSM): tại một thời điểm xe CHỈ Ở ĐÚNG MỘT TRẠNG THÁI duy nhất.
 * Cú pháp C++:
 * - `enum NavState : uint8_t` khai báo kiểu liệt kê có kích thước nền đúng 1 byte
 *   (uint8_t: số nguyên không dấu 8-bit, giá trị 0..255) để tiết kiệm RAM trên MCU.
 * - Các giá trị sau nếu không gán số sẽ tự động tăng dần +1 (0, 1, 2, ..., 8).
 */
enum NavState : uint8_t {
    // 0: Xe đang tạm dừng (nhấn phím 'p' hoặc 's' từ PC); liên tục gửi lệnh STOP để giữ an toàn.
    NAV_PAUSED = 0,
    // 1: Trạng thái khởi động: chờ Arduino Uno boot xong & hiệu chuẩn xong cảm biến góc IMU (hoặc hết timeout 4 giây).
    NAV_WAIT_DRIVER,
    // 2: Đường trước & 2 bên đều thoáng: chạy thẳng tốc độ hành trình (CRUISE) kết hợp IMU giữ thẳng hướng.
    NAV_CRUISE_FORWARD,
    // 3: Có vật cản trong vùng tránh (36..96 cm tính từ tâm LiDAR): chạy tránh mượt theo VFH-lite (vừa tiến, vừa trượt ngang Mecanum, vừa bẻ lái).
    NAV_AVOID_SMOOTH,
    // 4: Phía trước thoáng nhưng 1 bên hông quá sát tường/vật cản: trượt ngang (strafe) Mecanum sang phía ngược lại để tách xa hông.
    NAV_SIDE_STRAFE_NUDGE,
    // 5: Phía trước bị chặn gần (< 36 cm từ tâm LiDAR) hoặc không có khe đi thẳng: dừng hẳn ổn định 120 ms rồi quét 360° quyết định góc xoay.
    NAV_DECIDE_TURN,
    // 6: Đã gửi lệnh xoay tại chỗ theo góc IMU sang Arduino Uno và đang chờ Uno báo hoàn thành (DONE,R) hoặc hết timeout.
    NAV_ROTATING,
    // 7: Vật cản cực sát vùng khẩn cấp (< 30 cm từ tâm LiDAR hoặc siêu âm báo < 15 cm từ cản trước): phanh rồi lùi có kiểm soát (nếu phía sau an toàn).
    NAV_EMERGENCY_BACKUP,
    // 8: Bị kẹt ngõ cụt (bị vây kín hoặc đã xoay liên tiếp quá 3 lần mà vẫn bí): lùi dài hơn rồi quay đầu (U-turn) về hướng thoáng nhất 360°.
    NAV_DEADEND_ESCAPE
};

/*
 * ============================================================================
 * ENUM AvoidanceState: MỨC ĐỘ NGUY HIỂM TỪ BỘ HOẠCH ĐỊNH TRÁNH VẬT CẢN VFH-LITE
 * ============================================================================
 * Tại sao cần tách riêng AvoidanceState với NavState?
 * - AvoidanceState là kết quả phân tích tức thời của thuật toán VFH-lite ở khung
 *   hình cảm biến hiện tại (đường thoáng / cần lái tránh / phải dừng xoay / khẩn cấp).
 * - Còn NavState là trạng thái hành vi có nhớ thời gian của toàn bộ xe (ví dụ đang
 *   ở giữa pha lùi 450 ms hoặc đang chờ Uno xoay xong).
 */
enum AvoidanceState : uint8_t {
    // 0: Phía trước hoàn toàn thoáng (>= D_AVOID_MM = 960 mm), có thể đi thẳng bình thường.
    AVOID_CLEAR = 0,
    // 1: Có vật cản trong vùng cảnh báo nhưng tìm được khe trống phía trước -> lái tránh mượt liên tục.
    AVOID_STEERING,
    // 2: Quá sát (< D_STOP_MM = 360 mm) hoặc khe trống lệch quá gắt (> 72°) -> phải dừng lại để xoay tại chỗ.
    AVOID_DANGER_STOP,
    // 3: Cực kỳ nguy hiểm (< D_EMERGENCY_MM = 300 mm hoặc siêu âm báo khẩn cấp) -> cần phanh gấp & lùi khẩn cấp.
    AVOID_EMERGENCY
};

/*
 * ============================================================================
 * STRUCT AvoidanceCmd: LỆNH VẬN TỐC ĐẦU RA CỦA BỘ TRÁNH VẬT CẢN VFH-LITE
 * ============================================================================
 * Tại sao cần struct này?
 * - Trong C++, hàm chỉ trả về được 1 giá trị; dùng `struct` (cấu trúc gom nhiều
 *   trường dữ liệu khác kiểu lại thành một gói) giúp hàm `computeVfhAvoidanceCmd()`
 *   trả về đầy đủ bộ 3 vận tốc Mecanum (vx, vy, wz) cùng trạng thái & góc mục tiêu.
 */
// Output velocity command struct from the VFH-lite obstacle avoidance planner
struct AvoidanceCmd {
    // Vận tốc tịnh tiến trục dọc: dương (+) là tiến tới trước, âm (-) là lùi lại (đơn vị PWM -255..255).
    float          vx;            // Forward (+)/Backward (-) PWM (-255..255)
    // Vận tốc trượt ngang (chỉ xe bánh Mecanum mới có): dương (+) là trượt sang PHẢI, âm (-) là trượt sang TRÁI (-255..255).
    float          vy;            // Strafe Right (+)/Left (-) PWM (-255..255)
    // Vận tốc góc xoay quanh tâm xe: dương (+) là xoay TRÁI ngược chiều kim đồng hồ (CCW), âm (-) là xoay PHẢI cùng chiều kim đồng hồ (CW).
    float          wz;            // Rotate CCW Left (+)/CW Right (-) PWM (-255..255)
    // Mức độ nguy hiểm / chế độ tránh mà bộ VFH-lite vừa đánh giá được.
    AvoidanceState state;
    // Góc hướng tâm khe trống được chọn trong hệ tọa độ LiDAR [-180°, +180°): âm là bên trái, 0° là thẳng trước, dương là bên phải.
    float          target_deg;    // Selected free-gap heading in [-180, +180) deg
    // Cờ báo có tìm thấy khe trống hợp lệ (đủ rộng sau khi làm phồng thân xe) hay không (true = có, false = không).
    bool           gap_found;
    // Cờ gửi sang Arduino Uno: true = bật vòng PID IMU giữ thẳng góc hướng hiện tại (chống xe trôi lệch khi chạy thẳng/chạy ngang); false = cho phép xoay tự do theo wz.
    bool           hold_heading;
};

/*
 * ============================================================================
 * STRUCT PerceptionInput: BẢN CHỤP ĐẦU VÀO CẢM BIẾN HỢP NHẤT (PERCEPTION SNAPSHOT)
 * ============================================================================
 * Tại sao cần struct này?
 * - Gom toàn bộ dữ liệu "mắt nhìn" của robot tại một chu kỳ điều khiển 100 Hz
 *   (gồm 3 siêu âm HC-SR04 + mảng quét 72 cung LiDAR) vào 1 gói duy nhất rồi
 *   truyền bằng tham chiếu hằng (`const PerceptionInput&`) vào `updateNavigation()`.
 */
// Unified perception snapshot (3x ISR HC-SR04 + 72-sector RPLiDAR C1 polar scan)
struct PerceptionInput {
    // Dữ liệu đã lọc trung vị từ 3 cảm biến siêu âm HC-SR04 (trái -60°, giữa 0°, phải +60°) đọc bằng ngắt ngoài ISR.
    UltrasonicArrayData us;
    // Bản chụp quét 360° từ RPLiDAR C1 đã gom vào 72 cung (mỗi cung 5°, khoảng cách tính bằng mm từ tâm LiDAR).
    LidarPolarScan      lidar;
};

/*
 * ============================================================================
 * STRUCT NavDebugSnapshot: GÓI DỮ LIỆU CHẨN ĐOÁN (TELEMETRY) ĐỂ IN RA PC
 * ============================================================================
 * Tại sao cần struct này?
 * - Nhiệm vụ `controlTask` (100 Hz) chạy xong một bước điều hướng sẽ đóng gói
 *   mọi con số quan trọng (trạng thái, khoảng trống 4 phía, góc khe, lệnh PWM...)
 *   vào struct này và chia sẻ an toàn cho `telemetryTask` (10 Hz) in ra USB Serial
 *   mà không làm chậm vòng lặp điều khiển thời gian thực.
 */
struct NavDebugSnapshot {
    // Trạng thái FSM hiện tại của hệ điều hướng (VD: NAV_CRUISE_FORWARD, NAV_ROTATING...).
    NavState       state;
    // Mức độ tránh vật cản hiện tại do VFH-lite tính toán.
    AvoidanceState avoid_state;
    // Khoảng trống hiệu dụng (đã hợp nhất LiDAR + US và TRỪ phần thân xe) tính từ MÉP TRÁI xe (đơn vị cm).
    float          eff_left_cm;
    // Khoảng trống hiệu dụng tính từ MÉP CẢN TRƯỚC xe (đơn vị cm).
    float          eff_center_cm;
    // Khoảng trống hiệu dụng tính từ MÉP PHẢI xe (đơn vị cm).
    float          eff_right_cm;
    // Khoảng trống hiệu dụng tính từ MÉP SAU xe (đơn vị cm).
    float          eff_rear_cm;
    // Khoảng cách thô (đã lọc trung vị) của siêu âm TRÁI (cm).
    float          us_left_cm;
    // Khoảng cách thô (đã lọc trung vị) của siêu âm GIỮA (cm).
    float          us_center_cm;
    // Khoảng cách thô (đã lọc trung vị) của siêu âm PHẢI (cm).
    float          us_right_cm;
    // Khoảng cách gần nhất phía trước riêng của LiDAR (đã trừ LIDAR_TO_FRONT_MM = 160 mm, quy ra cm).
    float          lidar_front_cm;
    // Góc hướng khe trống mục tiêu mà VFH-lite chọn (độ, âm = trái, dương = phải).
    float          target_gap_deg;
    // Lệnh PWM tiến/lùi gần nhất đã gửi xuống Arduino Uno.
    int            cmd_vx;
    // Lệnh PWM trượt ngang gần nhất đã gửi xuống Arduino Uno.
    int            cmd_vy;
    // Lệnh PWM xoay quanh trục gần nhất đã gửi xuống Arduino Uno.
    int            cmd_omega;
    // Góc xoay IMU mục tiêu gần nhất (độ) khi xe ở trạng thái NAV_ROTATING (dương = trái CCW, âm = phải CW).
    float          cmd_rot_deg;
    // Số lần xoay liên tiếp chưa được reset (dùng để phát hiện bị kẹt ngõ cụt nếu >= 3 lần).
    uint8_t        consecutive_turns;
    // Cờ cho biết khung hình này có thực sự sử dụng dữ liệu LiDAR hay không (bật fusion && scan hợp lệ).
    bool           lidar_used;
    // Cờ báo siêu âm phát hiện vật cực sát ngưỡng khẩn cấp (bypass trực tiếp để phanh ngay).
    bool           us_emergency;
    // Cờ báo trạng thái `nav_state` vừa thay đổi so với chu kỳ trước đó (true nếu mới chuyển trạng thái).
    bool           state_changed;
};

// ============================================================================
// CÁC HÀM CÔNG KHAI (PUBLIC API) CỦA MODULE ĐIỀU HƯỚNG
// ============================================================================

// Khởi tạo lại toàn bộ trạng thái nội bộ của bộ điều hướng & các mảng 72 cung (bắt đầu ở NAV_WAIT_DRIVER).
// Initialize the autonomous navigation & VFH-lite state machine (starts in NAV_WAIT_DRIVER).
void initNavigation();

// Tạm dừng (paused = true -> lập tức gửi lệnh STOP và vào NAV_PAUSED) hoặc tiếp tục chạy tự hành (paused = false).
// Pause or resume autonomous driving (sends immediate STOP when paused).
void setNavigationPaused(bool paused);
// Kiểm tra xem bộ điều hướng hiện có đang ở trạng thái tạm dừng NAV_PAUSED hay không (trả về true/false).
bool isNavigationPaused();

// Bật hoặc tắt việc hợp nhất cảm biến RPLiDAR C1 (rất hữu ích khi nhấn phím 'l' để so sánh thực nghiệm chỉ chạy siêu âm vs đa cảm biến).
// Enable or disable RPLiDAR C1 sensor fusion (useful for Milestone 6 US-only vs Multisensor benchmark).
void setLidarFusionEnabled(bool enabled);
// Kiểm tra xem chế độ hợp nhất LiDAR hiện đang bật (true) hay tắt (false).
bool isLidarFusionEnabled();

// Hàm bước nhảy chính của máy trạng thái điều hướng + hợp nhất cảm biến + tránh vật cản VFH-lite.
// Được gọi đều đặn ở tần số 100 Hz (mỗi 10 ms) bởi controlTask: không cấp phát bộ nhớ động (no heap/malloc), không dùng delay() gây treo.
// Tham số `const PerceptionInput& input`: truyền tham chiếu hằng (không tốn công copy cả mảng lớn và đảm bảo hàm không sửa dữ liệu đầu vào).
// Advance the non-blocking multisensor fusion + VFH-lite avoidance state machine.
// Zero dynamic memory allocation, zero blocking delay() calls.
NavDebugSnapshot updateNavigation(const PerceptionInput& input);

// Sao chép an toàn (có khóa spinlock) mảng 72 cung khoảng cách (mm) đã hợp nhất gần nhất ra mảng `out_mm` để in bản đồ radar ASCII ra USB Serial.
// Copy the most recent fused 72-sector distance array (mm) for optional ASCII radar diagnostics.
void getLastFusedSectorsMm(float out_mm[LIDAR_NUM_SECTORS]);

// Chuyển giá trị enum `NavState` thành chuỗi ký tự ngắn dễ đọc (`const char*`, VD: "CRUISE", "VFH_AVOID", "ROTATING") để in log.
// Human-readable name for NavState.
const char* navStateToString(NavState state);

// Kết thúc khối Include Guard tương ứng với #ifndef NAVIGATION_LOGIC_H ở đầu file.
#endif // NAVIGATION_LOGIC_H
