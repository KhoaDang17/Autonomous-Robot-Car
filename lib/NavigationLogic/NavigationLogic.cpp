/*
 * ============================================================================
 * TỔNG QUAN FILE: NavigationLogic.cpp (Cài đặt Thuật toán Điều hướng Tự hành)
 * ============================================================================
 * Vai trò trong bộ não ESP32-C6 của xe robot Mecanum tự hành:
 * - File này cài đặt toàn bộ "trí thông minh điều hướng" (Autonomous Navigation
 *   Engine) chạy ở tần số 100 Hz trong `controlTask`, KHÔNG cấp phát bộ nhớ động
 *   (zero malloc/new -> không bao giờ phân mảnh RAM) và KHÔNG dùng `delay()` gây treo.
 * - Quy trình xử lý trong mỗi chu kỳ 10 ms gồm 4 tầng (Tiers):
 *   * Tầng 1 — Tiền xử lý & Hộp va chạm chữ nhật bất đối xứng:
 *     - Xe thật có tâm quay LiDAR lệch so với tâm hình học thân xe:
 *       Mép trước +160 mm, Mép sau -80 mm, Mép trái -120 mm, Mép phải +90 mm.
 *     - Chiếu các tia LiDAR phía trước [-85°, +85°] sang tọa độ Đề-các (x, y) để
 *       kiểm tra hộp va chạm chữ nhật [-160 mm trái, +130 mm phải], đảm bảo không
 *       bỏ lọt chân ghế mỏng có thể quệt vào góc bánh Mecanum.
 *   * Tầng 2 — Làm phồng vật cản bất đối xứng (Asymmetric C-Space Inflation) &
 *     Hợp nhất cảm biến lấy giá trị nhỏ nhất an toàn (Conservative Minimum Fusion):
 *     - Mỗi vật cản gần được làm phồng góc sang PHẢI theo bề rộng hông TRÁI (165 mm)
 *       và sang TRÁI theo bề rộng hông PHẢI (135 mm) bằng công thức hình học `arcsin(r/d)`.
 *     - Quy đổi số đo 3 siêu âm HC-SR04 (đặt thấp 2.5 cm, lệch trước/hông) về chung
 *       hệ tọa độ tâm LiDAR rồi lấy `min(LiDAR, US)` để bắt cả chân ghế thấp lẫn vật cao.
 *   * Tầng 3 — Tìm thung lũng trống VFH-lite (Vector Field Histogram rút gọn):
 *     - Quét cung trước 240° [-120°, +120°] tìm khe trống rộng >= 2 cung (10°), kẹp
 *       hướng đi an toàn vào gần 0° trong khe rộng (wide-valley clamping), có độ trễ
 *       (hysteresis) chống lắc trái-phải.
 *     - Khi chạy trong vùng tránh [36..96 cm], tính đồng thời vận tốc tiến `vx`, trượt
 *       ngang Mecanum `vy` và xoay nhẹ `wz` (chú ý đảo dấu vì LiDAR dương = Phải, còn
 *       IMU/Mecanum dương = Trái CCW).
 *     - Khi bị chặn hẳn, quét toàn vòng 360° (xử lý nối vòng qua ranh giới -180°/+180°)
 *       để chọn góc xoay IMU tối ưu nhất.
 *   * Tầng 4 — Máy trạng thái điều hướng FSM (9 trạng thái):
 *     - Điều phối mượt mà giữa đi thẳng (`NAV_CRUISE_FORWARD`), lái tránh (`NAV_AVOID_SMOOTH`),
 *       né hông (`NAV_SIDE_STRAFE_NUDGE`), dừng chọn góc (`NAV_DECIDE_TURN`), chờ xoay IMU
 *       (`NAV_ROTATING`), lùi khẩn cấp (`NAV_EMERGENCY_BACKUP`) và thoát ngõ cụt
 *       (`NAV_DEADEND_ESCAPE`) kèm bộ nhớ chống lặp xoay (`NAV_TURN_MEMORY_MS`).
 * ============================================================================
 */

// Nạp file khai báo giao diện công khai (enum, struct, prototype hàm) của chính module này
#include "NavigationLogic.h"
// Nạp module giao tiếp UART1 với Arduino Uno (cung cấp sendVelocityCmd, sendRotateCmd, sendStopCmd...)
#include "ArduinoLink.h"
// Nạp thư viện toán học C chuẩn: cung cấp sinf, cosf, asinf, fabsf, ceilf, fminf, fmaxf, lroundf (hậu tố 'f' = tính trực tiếp trên float 32-bit, nhanh hơn double trên MCU)
#include <math.h>
// Nạp thư viện thao tác bộ nhớ C chuẩn: cung cấp `memcpy()` để sao chép nhanh cả mảng 72 số float
#include <string.h>

// ============================================================================
// TRẠNG THÁI ĐIỀU HƯỚNG NỘI BỘ (TOÀN BỘ LÀ STATIC, KHÔNG CẤP PHÁT ĐỘNG)
// ============================================================================
// ============================================================================
// INTERNAL NAVIGATION STATE (ALL STATIC, ZERO DYNAMIC ALLOCATION)
// ============================================================================
// Từ khóa `static` ở biến toàn cục có 2 ý nghĩa:
// 1. Chỉ nội bộ file NavigationLogic.cpp mới thấy và sửa được (đóng gói dữ liệu - encapsulation).
// 2. Nằm cố định trong vùng nhớ tĩnh DRAM suốt đời chương trình, không bao giờ dùng heap (malloc/new).

// Trạng thái FSM hiện tại của xe; khởi đầu là NAV_WAIT_DRIVER (chờ Arduino Uno khởi động & hiệu chuẩn IMU).
static NavState      nav_state           = NAV_WAIT_DRIVER;
// Trạng thái đã báo cáo ở chu kỳ trước đó (dùng để phát hiện cờ `state_changed` cho log telemetry).
static NavState      prev_reported       = NAV_PAUSED;
// Cờ bật/tắt việc hợp nhất RPLiDAR C1 (mặc định true = dùng cả LiDAR + 3 siêu âm; nhấn 'l' sẽ đảo sang chỉ dùng siêu âm).
static bool          lidar_fusion_on     = true;
// Mốc thời gian `millis()` (ms) đúng lúc xe bước vào trạng thái `nav_state` hiện tại (để tính `elapsed_ms`).
static unsigned long state_enter_ms      = 0;
// Mốc thời gian `millis()` của lần gần nhất đã gửi gói lệnh xuống Arduino Uno (dùng cho cơ chế keep-alive 100 ms).
static unsigned long last_cmd_sent_ms    = 0;
// Mốc thời gian `millis()` của lần gần nhất xe quyết định xoay tại chỗ (dùng cho bộ nhớ chống dao động 2.5 giây).
static unsigned long last_turn_ms        = 0;

// Hướng trượt ngang né hông đang thực hiện trong NAV_SIDE_STRAFE_NUDGE: +1 = trượt PHẢI (+vy), -1 = trượt TRÁI (-vy), 0 = chưa chọn.
static int8_t        strafe_dir          = 0;    // +1 = right (+vy), -1 = left (-vy)
// Hướng xoay tại chỗ gần nhất (bộ nhớ chống lắc): +1 = xoay TRÁI (CCW), -1 = xoay PHẢI (CW).
static int8_t        last_turn_dir       = 1;    // +1 = CCW left, -1 = CW right
// Hướng lái tránh mượt VFH-lite gần nhất (độ trễ hysteresis): +1 = nghiêng PHẢI (+deg), -1 = nghiêng TRÁI (-deg), 0 = thẳng.
static int8_t        last_steer_dir      = 0;    // +1 = right (+deg), -1 = left (-deg)
// Đếm số lần xoay liên tiếp mà chưa chạy thẳng thoáng đủ lâu -> nếu >= 3 lần (NAV_MAX_CONSECUTIVE_TURNS) sẽ coi là kẹt ngõ cụt!
static uint8_t       consecutive_turns   = 0;
// Đếm số lần lùi khẩn cấp liên tiếp (giới hạn tối đa 2 lần để tránh xe cứ lùi mãi không chịu xoay).
static uint8_t       consecutive_backups = 0;
// Pha con bên trong các trạng thái lùi nhiều bước (0 = phanh dừng ổn định, 1 = đang lùi, 2 = dừng lại chờ xoay thoát ngõ cụt).
static uint8_t       backup_phase        = 0;

// Bộ nhớ lưu lệnh vận tốc PWM gần nhất đã gửi xuống Uno (dùng để kiểm tra lệnh có đổi không và báo cáo telemetry).
static int           last_cmd_vx         = 0;
static int           last_cmd_vy         = 0;
static int           last_cmd_omega      = 0;
// Góc xoay IMU mục tiêu gần nhất đã gửi (độ); reset về 0.0f khi rời trạng thái xoay.
static float         last_cmd_rot_deg    = 0.0f;

// Các bộ đệm mảng cực (polar histogram) tĩnh: 72 cung x 5° = 360°, gốc tọa độ đặt tại TÂM QUAY LIDAR.
// Static polar working buffers (72 sectors x 5 deg = 360 deg, origin = LiDAR center)
// `fused_mm`: mảng 72 cung ĐÃ HỢP NHẤT LiDAR + 3 siêu âm nhưng CHƯA làm phồng (dùng để đo khoảng cách thật tới vật cản).
static float         fused_mm[LIDAR_NUM_SECTORS];
// `inflated_mm`: mảng 72 cung ĐÃ LÀM PHỒNG BẤT ĐỐI XỨNG theo bề rộng khung xe + lề an toàn (dùng để VFH-lite tìm khe lọt xe).
static float         inflated_mm[LIDAR_NUM_SECTORS];
// Khóa spinlock bảo vệ mảng `diag_fused_mm` khi `controlTask` ghi và `telemetryTask` đọc (khi nhấn phím 'r' in radar).
static portMUX_TYPE  nav_sector_mux      = portMUX_INITIALIZER_UNLOCKED;
// Bản sao riêng của `fused_mm` dành cho telemetry in radar ASCII mà không làm ảnh hưởng mảng làm việc của controlTask.
static float         diag_fused_mm[LIDAR_NUM_SECTORS];

// Các hằng số thời gian nội bộ tính ngay lúc biên dịch (`static constexpr`), hậu tố `UL` = `unsigned long` (tránh tràn số 16-bit).
// Thời gian tối thiểu phải giữ trượt ngang né hông (180 ms) để tránh vừa trượt 10 ms đã thoát ra gây giật cục.
static constexpr unsigned long STRAFE_MIN_HOLD_MS     = 180UL;
// Thời gian tối đa cho phép trượt ngang liên tục (1.4 giây); nếu quá lâu mà vẫn sát tường -> dừng và xoay hẳn.
static constexpr unsigned long STRAFE_MAX_DURATION_MS = 1400UL;
// Nếu xe chạy thẳng thoáng liên tục đủ 1.2 giây -> xóa trí nhớ số lần xoay/lùi liên tiếp về 0.
static constexpr unsigned long CRUISE_CLEAR_RESET_MS  = 1200UL;
// Thời gian chờ ân hạn (450 ms) sau khi gửi lệnh xoay trước khi tin trạng thái `DRIVER_MODE_IDLE` từ Uno
// (tránh hiểu nhầm gói telemetry cũ từ trước lúc Uno kịp nhận lệnh xoay là "đã xoay xong"!).
static constexpr unsigned long ROTATE_IDLE_GRACE_MS   = 450UL;

// ============================================================================
// CÁC HÀM PHỤ TRỢ NỘI BỘ (HELPER FUNCTIONS)
// ============================================================================
// ============================================================================
// HELPER FUNCTIONS
// ============================================================================

/*
 * Hàm transitionTo: Thực hiện chuyển trạng thái FSM an toàn sang `next_state`.
 * Tại sao cần gom việc chuyển trạng thái vào 1 hàm chung?
 * - Đảm bảo MỌI lần đổi trạng thái đều tự động cập nhật `state_enter_ms = millis()`,
 *   reset `backup_phase = 0` và `last_cmd_rot_deg = 0.0f` (tránh quên reset biến cũ).
 * - Đặc biệt: với các trạng thái cần phanh đứng hẳn (PAUSED, DECIDE_TURN, EMERGENCY_BACKUP,
 *   DEADEND_ESCAPE), lập tức gửi lệnh `sendStopCmd()` xuống Uno để triệt tiêu quán tính trước.
 */
static void transitionTo(NavState next_state) {
    // Cập nhật trạng thái mới
    nav_state        = next_state;
    // Ghi lại mốc thời gian bắt đầu trạng thái mới (dùng `millis()` trả về mili-giây từ lúc bật nguồn)
    state_enter_ms   = millis();
    // Reset pha con của chuỗi lùi về pha 0
    backup_phase     = 0;
    // Xóa góc xoay lưu trước đó
    last_cmd_rot_deg = 0.0f;

    // Nếu chuyển sang 1 trong 4 trạng thái yêu cầu xe phải dừng hẳn động cơ ngay lập tức
    if (next_state == NAV_PAUSED ||
        next_state == NAV_DECIDE_TURN ||
        next_state == NAV_EMERGENCY_BACKUP ||
        next_state == NAV_DEADEND_ESCAPE) {
        // Gửi gói lệnh STOP qua UART1 xuống Arduino Uno
        sendStopCmd();
        // Đồng bộ lại bộ nhớ lệnh gần nhất về (0, 0, 0)
        last_cmd_vx      = 0;
        last_cmd_vy      = 0;
        last_cmd_omega   = 0;
        // Cập nhật mốc thời gian gửi lệnh cuối để không spam UART
        last_cmd_sent_ms = millis();
    }
}

/*
 * Hàm issueVelocity: Gửi lệnh vận tốc Mecanum (vx, vy, omega, hold_heading) sang Uno một cách thông minh.
 * Tại sao không gửi UART1 ở mọi chu kỳ 10 ms (100 lần/giây)?
 * - UART1 giữa ESP32 và Arduino Uno chạy `SoftwareSerial` ở tốc độ khiêm tốn 19200 bps (~1.9 byte/ms).
 *   Gửi liên tục 100 gói/giây sẽ làm nghẽn SoftwareSerial trên Uno!
 * - Ngược lại, Uno có bộ hẹn giờ an toàn (watchdog timeout = 600 ms): nếu 600 ms không nhận tin gì
 *   thì Uno tự phanh dừng xe.
 * - Giải pháp: CHỈ gửi khi (1) vận tốc thay đổi so với lệnh trước, HOẶC (2) đã qua `NAV_CMD_KEEPALIVE_MS`
 *   (100 ms = 10 Hz) để "nuôi" watchdog của Uno luôn sống khỏe.
 */
static void issueVelocity(int vx, int vy, int omega, bool hold_heading) {
    // Lấy thời điểm hiện tại (ms)
    unsigned long now_ms = millis();
    // Kiểm tra xem bộ 3 vận tốc mới có khác bộ 3 vận tốc đã gửi gần nhất hay không
    bool changed = (vx != last_cmd_vx || vy != last_cmd_vy || omega != last_cmd_omega);
    // Nếu có thay đổi HOẶC đã quá 100 ms từ lần gửi cuối (phép trừ unsigned `now_ms - last_cmd_sent_ms` an toàn kể cả khi millis() tràn sau 49 ngày!)
    if (changed || (now_ms - last_cmd_sent_ms >= NAV_CMD_KEEPALIVE_MS)) {
        // Gửi gói lệnh vận tốc qua UART1 sang Arduino Uno
        sendVelocityCmd(vx, vy, omega, hold_heading);
        // Lưu lại các giá trị vừa gửi để so sánh ở chu kỳ sau và xuất telemetry
        last_cmd_vx      = vx;
        last_cmd_vy      = vy;
        last_cmd_omega   = omega;
        last_cmd_sent_ms = now_ms;
    }
}

/*
 * Hàm minSectorRangeMm: Tìm khoảng cách NHỎ NHẤT (vật cản gần nhất) trong một dải góc [deg_min, deg_max].
 * Cách hoạt động:
 * - Duyệt qua cả 72 cung; cung nào có góc tâm nằm trong đoạn [deg_min, deg_max] thì so sánh
 *   lấy giá trị nhỏ nhất. Nếu không có vật cản nào, trả về trần `LIDAR_MAX_AVOID_MM` (4000 mm).
 */
static float minSectorRangeMm(const float sectors[LIDAR_NUM_SECTORS],
                              float deg_min, float deg_max) {
    // Khởi tạo giá trị nhỏ nhất bằng tầm nhìn tối đa (4000 mm = 4 mét)
    float best = LIDAR_MAX_AVOID_MM;
    // Duyệt từng cung từ chỉ số 0 đến 71
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        // Đổi chỉ số cung `i` sang góc tâm (độ) trong hệ [-180°, +175°] (VD: i=36 -> 0°)
        float deg = lidarSectorToAngleDeg(i);
        // Nếu góc cung nằm trong dải cần xét [deg_min, deg_max]
        if (deg >= deg_min && deg <= deg_max) {
            // Cập nhật khoảng cách nhỏ nhất nếu cung này có vật cản gần hơn
            if (sectors[i] < best) {
                best = sectors[i];
            }
        }
    }
    // Trả về khoảng cách tới vật cản gần nhất trong hình quạt vừa quét (đơn vị mm)
    return best;
}

/*
 * Hàm minRearRangeMm: Tìm khoảng cách tới vật cản gần nhất ở PHÍA SAU xe (dùng trước khi lùi).
 * Tại sao phải tách riêng thay vì dùng `minSectorRangeMm`?
 * - Vì phía sau nằm vắt qua đường nối ranh giới -180° / +180° (gồm cả [-180°, -145°] và [+145°, +180°]).
 * - Dùng `fabsf(deg) >= 145.0f` (giá trị tuyệt đối của góc >= 145°, tức hình quạt rộng 70° ngay sau đuôi xe)
 *   xử lý gọn cả 2 nửa mà không bị lỗi ngắt quãng tại ±180°.
 */
static float minRearRangeMm(const float sectors[LIDAR_NUM_SECTORS]) {
    // Khởi tạo khoảng cách lớn nhất (4000 mm)
    float best = LIDAR_MAX_AVOID_MM;
    // Duyệt tất cả 72 cung
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        float deg = lidarSectorToAngleDeg(i);
        // `fabsf(deg)` tính trị tuyệt đối của số float; >= 145° bao phủ toàn bộ vùng đuôi xe [-180..-145] U [+145..+180]
        if (fabsf(deg) >= 145.0f) {
            if (sectors[i] < best) {
                best = sectors[i];
            }
        }
    }
    return best;
}

/*
 * Hàm computeRectangularFrontBoxMinYMm: HỘP VA CHẠM CHỮ NHẬT BẤT ĐỐI XỨNG PHÍA TRƯỚC XE
 * Tại sao hình quạt góc hẹp [-25°, +25°] là CHƯA ĐỦ?
 * - Xét một chân ghế mảnh nằm ở góc +40°, cách tâm LiDAR 250 mm:
 *   Nó nằm NGOÀI hình quạt [-25°, +25°], nhưng tọa độ ngang của nó là x = 250 * sin(40°) ≈ 160 mm,
 *   nếu lệch góc 30° thì x = 125 mm < COLLISION_BOX_RIGHT_MM (130 mm) -> bánh Mecanum trước-phải
 *   sẽ ĐÂM THẲNG vào chân ghế nếu xe chạy thẳng!
 * - Giải pháp hình học (Đổi từ tọa độ cực (d, θ) sang tọa độ Đề-các (x, y)):
 *   * Trục +y hướng THẲNG VỀ PHÍA TRƯỚC xe (góc θ = 0°): y = d * cos(θ)
 *   * Trục +x hướng SANG PHẢI xe (góc θ = +90°):         x = d * sin(θ)
 *   * Hành lang quét (swept box) của thân xe khi tiến thẳng có bề ngang bất đối xứng:
 *     từ x = -COLLISION_BOX_LEFT_MM (-160 mm = 120 mm thân trái + 40 mm biên)
 *     đến x = +COLLISION_BOX_RIGHT_MM (+130 mm = 90 mm thân phải + 40 mm biên).
 *   * Bất kỳ điểm vật cản nào rơi vào dải ngang đó (với y > 0) đều trả về khoảng cách tiến thẳng `y`
 *     nhỏ nhất còn lại trước khi đâm vào vật cản!
 */
// Asymmetric Rectangular Swept Footprint (Collision Box) ahead of LiDAR center:
// Checks ALL forward sectors [-85, +85] deg in Cartesian coordinates (x=+Right, y=+Forward)
// so thin chair legs at 30-55 deg that would clip the front-left (-120mm) or front-right (+90mm)
// Mecanum wheel corners are guaranteed to trigger stop/avoidance in time.
static float computeRectangularFrontBoxMinYMm(const float sectors[LIDAR_NUM_SECTORS]) {
    // Khởi tạo khoảng cách tiến thẳng `min_y` bằng trần 4000 mm
    float min_y = LIDAR_MAX_AVOID_MM;
    // Duyệt toàn bộ 72 cung
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        float deg = lidarSectorToAngleDeg(i);
        // Chỉ xét các cung nửa trước [-85°, +85°] (bỏ qua cung vuông góc 90° trở về sau lưng)
        if (deg < -85.0f || deg > 85.0f) {
            continue;
        }
        // Lấy khoảng cách đo được `d` (mm) tại cung `i`
        float d = sectors[i];
        // Nếu cung này trống (đạt trần 4000 mm) thì bỏ qua cho nhanh, đỡ phải tính sin/cos
        if (d >= LIDAR_MAX_AVOID_MM) {
            continue;
        }
        // Đổi góc từ độ sang radian (`DEG_TO_RAD = pi / 180`) vì `sinf()` và `cosf()` của C nhận đơn vị radian
        float rad = deg * DEG_TO_RAD;
        // Chiếu lên trục ngang x: góc dương (+) bên phải -> sin(rad) > 0 -> x dương (+Phải), góc âm -> x âm (-Trái)
        float x   = d * sinf(rad);  // +Right, -Left relative to LiDAR center
        // Chiếu lên trục dọc y: góc 0° thẳng trước -> cos(0) = 1 -> y = d (+Tiến tới trước)
        float y   = d * cosf(rad);  // +Forward relative to LiDAR center

        // Kiểm tra điểm (x, y) có nằm TRONG hành lang chữ nhật phía trước thân xe hay không:
        // y > 0 (ở trước tâm LiDAR) VÀ x nằm trong [-160 mm, +130 mm]
        if (y > 0.0f && x >= -COLLISION_BOX_LEFT_MM && x <= COLLISION_BOX_RIGHT_MM) {
            // Nếu khoảng cách dọc `y` nhỏ hơn kỷ lục hiện tại thì cập nhật `min_y`
            if (y < min_y) {
                min_y = y;
            }
        }
    }
    // Trả về khoảng cách tiến thẳng ngắn nhất (mm) tới vật cản gần nhất trong hộp va chạm
    return min_y;
}

/*
 * Hàm fuseConeMin: Hợp nhất một khoảng cách đo siêu âm `dist_mm` vào mảng cực `sectors[]`
 * trên toàn bộ hình nón [deg_min, deg_max] theo quy tắc "Conservative Minimum" (lấy giá trị nhỏ hơn).
 * Tại sao lấy `min` (bảo thủ)?
 * - Nếu LiDAR nhìn thấy bức tường xa 2000 mm nhưng siêu âm đặt thấp 2.5 cm phát hiện chân bàn gần 350 mm,
 *   lấy `min(2000, 350) = 350 mm` đảm bảo xe KHÔNG BAO GIỜ đâm vào vật thấp!
 * - Ngược lại, nếu LiDAR thấy vật kính/vải hấp thụ sóng siêu âm gần 400 mm còn siêu âm đọc 2500 mm,
 *   lấy `min(400, 2500) = 400 mm` vẫn an toàn tuyệt đối!
 */
static void fuseConeMin(float sectors[LIDAR_NUM_SECTORS],
                        float deg_min, float deg_max, float dist_mm) {
    // Duyệt qua tất cả 72 cung
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        float deg = lidarSectorToAngleDeg(i);
        // Nếu cung nằm trong nón phủ sóng của cảm biến siêu âm đang xét
        if (deg >= deg_min && deg <= deg_max) {
            // Chỉ ghi đè nếu số đo siêu âm `dist_mm` GẦN HƠN số đo hiện có trong cung đó
            if (dist_mm < sectors[i]) {
                sectors[i] = dist_mm;
            }
        }
    }
}

/*
 * Hàm computeInflateSectors: Tính số lượng cung LiDAR (k) cần "làm phồng" (C-space obstacle inflation)
 * sang một phía cho một vật cản ở khoảng cách `dist_mm`, ứng với bề rộng thân xe + lề `extent_mm`.
 * Cơ sở toán học (hình học tam giác vuông tiếp tuyến đường tròn):
 * - Giả sử điểm vật cản nằm cách tâm LiDAR một đoạn `d = dist_mm`.
 * - Để hông xe (cách tâm LiDAR một đoạn `r = extent_mm`) lướt qua mà KHÔNG chạm điểm vật cản đó,
 *   vector hướng đi của xe phải lệch khỏi tia vật cản một góc tối thiểu `α` thỏa mãn:
 *       sin(α) = r / d   ==>   α = arcsin(r / d)
 * - Đổi `α` sang độ (`* RAD_TO_DEG`) rồi chia cho độ rộng mỗi cung (`5°`) và làm tròn LÊN (`ceilf`)
 *   để luôn dư an toàn chứ không bao giờ thiếu.
 * - Vật cản càng GẦN (d nhỏ) -> góc phồng `α` càng LỚN -> chiếm càng nhiều cung `k`!
 */
static int computeInflateSectors(float dist_mm, float extent_mm) {
    // Tính tỷ số r / d; dùng `fmaxf(dist_mm, extent_mm)` ở mẫu số để đảm bảo mẫu >= r,
    // tránh tỷ số > 1.0f làm hàm `asinf()` trả về NaN (lỗi toán học Not-a-Number)!
    float ratio = extent_mm / fmaxf(dist_mm, extent_mm);
    // Phòng thủ thêm 1 lớp: kẹp trần `ratio` không vượt quá 1.0f do sai số dấu phẩy động
    if (ratio > 1.0f) ratio = 1.0f;
    // Tính góc mở rộng tiếp tuyến `arcsin(ratio)` (radian) và đổi sang độ (`RAD_TO_DEG = 180 / pi`)
    float enlarge_deg = asinf(ratio) * RAD_TO_DEG;
    // Chia cho 5°/cung, làm tròn lên bằng `ceilf()` rồi ép kiểu nguyên `int` để ra số cung cần phồng
    int k = static_cast<int>(ceilf(enlarge_deg / LIDAR_SECTOR_WIDTH_DEG));
    // Luôn phồng ít nhất 1 cung (5°) để không bỏ sót biên
    if (k < 1) k = 1;
    // Giới hạn trên bằng `VFH_MAX_INFLATE_SECTORS` (14 cung = 70° mỗi bên) để 1 vật cản cực sát không che kín hết cả 360°
    if (k > VFH_MAX_INFLATE_SECTORS) k = VFH_MAX_INFLATE_SECTORS;
    return k;
}

// ============================================================================
// TẦNG 2 & 3A: LÀM PHỒNG VẬT CẢN BẤT ĐỐI XỨNG + HỢP NHẤT LẤY MIN BẢO THỦ
// ============================================================================
// ============================================================================
// TIER 2 & 3A: ASYMMETRIC OBSTACLE INFLATION + CONSERVATIVE MINIMUM FUSION
// ============================================================================
/*
 * Hàm buildFusedAndInflatedHistogram: Xây dựng đồng thời 2 biểu đồ cực 72 cung:
 * 1. `fused_mm[]`    : Hợp nhất LiDAR + 3 siêu âm (CHƯA làm phồng) — phản ánh khoảng cách thực tới vật cản.
 * 2. `inflated_mm[]` : ĐÃ làm phồng bất đối xứng theo kích thước thật của khung xe — dùng để VFH-lite tìm khe lọt xe.
 * Tham số:
 * - `input`             : Đầu vào cảm biến (truyền tham chiếu hằng `const&` để không tốn công copy).
 * - `lidar_active_out`  : Tham chiếu đầu ra (`bool&`) báo lại cho hàm gọi biết LiDAR có thực sự hoạt động không.
 * - `lidar_front_mm_out`: Tham chiếu đầu ra (`float&`) trả về khoảng cách phía trước riêng của LiDAR để in telemetry.
 */
static void buildFusedAndInflatedHistogram(const PerceptionInput& input,
                                           bool& lidar_active_out,
                                           float& lidar_front_mm_out) {
    // LiDAR chỉ được dùng khi CẢ hai điều kiện đều đúng: người dùng đang bật fusion (`lidar_fusion_on`) VÀ gói quét mới hợp lệ (`is_valid`)
    lidar_active_out   = lidar_fusion_on && input.lidar.is_valid;
    // Khởi tạo khoảng cách trước riêng của LiDAR bằng tầm nhìn tối đa 4000 mm
    lidar_front_mm_out = LIDAR_MAX_AVOID_MM;

    // BƯỚC 1: Nạp mảng quét cực 72 cung của RPLiDAR C1 (gốc tại tâm quay LiDAR) vào bộ đệm tạm `lidar_base`
    // Step 1: Load LiDAR 72-sector polar scan (origin = LiDAR center)
    float lidar_base[LIDAR_NUM_SECTORS];
    if (lidar_active_out) {
        // Dùng `memcpy` sao chép nhanh 72 * 4 = 288 byte từ `input.lidar.sector_mm` sang `lidar_base`
        memcpy(lidar_base, input.lidar.sector_mm, sizeof(lidar_base));
        // Tính riêng khoảng cách gần nhất của LiDAR trong hình nón thẳng trước [-20°, +20°] để ghi telemetry
        lidar_front_mm_out = minSectorRangeMm(lidar_base, -20.0f, 20.0f);
    } else {
        // Nếu LiDAR đang tắt (chế độ US-only) hoặc mất tín hiệu -> điền toàn bộ 72 cung bằng 4000 mm (coi như thoáng để siêu âm quyết định)
        for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
            lidar_base[i] = LIDAR_MAX_AVOID_MM;
        }
    }

    // BƯỚC 2: Làm phồng vật cản LiDAR BẤT ĐỐI XỨNG (Asymmetric C-Space Obstacle Inflation):
    // Hãy tưởng tượng đứng tại tâm LiDAR nhìn ra vật cản ở cung `i`:
    //   - Nếu xe lách sang BÊN PHẢI vật cản (`+off`, góc lớn hơn) thì HÔNG TRÁI của xe (rộng hơn: 120 + 45 = 165 mm)
    //     sẽ đi sát cạnh vật cản -> phải làm phồng về phía `+off` theo `INFLATE_LEFT_EXTENT_MM` (165 mm)!
    //   - Nếu xe lách sang BÊN TRÁI vật cản (`-off`, góc nhỏ hơn) thì HÔNG PHẢI của xe (hẹp hơn: 90 + 45 = 135 mm)
    //     sẽ đi sát cạnh vật cản -> phải làm phồng về phía `-off` theo `INFLATE_RIGHT_EXTENT_MM` (135 mm)!
    // Step 2: Asymmetric LiDAR obstacle inflation:
    //   - Passing to the RIGHT (+off) of an obstacle puts our wider LEFT flank (120+45=165 mm)
    //     next to the obstacle -> inflate +off by INFLATE_LEFT_EXTENT_MM.
    //   - Passing to the LEFT  (-off) of an obstacle puts our narrower RIGHT flank (90+45=135 mm)
    //     next to the obstacle -> inflate -off by INFLATE_RIGHT_EXTENT_MM.
    // Khởi tạo `inflated_mm` bằng bản gốc `lidar_base` trước khi mở rộng bóng vật cản sang các cung lân cận
    memcpy(inflated_mm, lidar_base, sizeof(inflated_mm));
    if (lidar_active_out) {
        // Duyệt qua tất cả 72 cung LiDAR
        for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
            // Khoảng cách đo được tại cung `i`
            float d = lidar_base[i];
            // Chỉ làm phồng các vật cản nằm trong vùng quan tâm tránh (< D_AVOID_MM = 960 mm); vật ở xa không cần làm phồng
            if (d >= D_AVOID_MM) {
                continue;
            }
            // Tính số cung cần phồng sang phải (`k_pos`, dùng hông trái 165 mm) và sang trái (`k_neg`, dùng hông phải 135 mm)
            int k_pos = computeInflateSectors(d, INFLATE_LEFT_EXTENT_MM);
            int k_neg = computeInflateSectors(d, INFLATE_RIGHT_EXTENT_MM);

            // Quét các độ lệch cung từ `-k_neg` (trái) đến `+k_pos` (phải) xung quanh cung vật cản `i`
            for (int off = -k_neg; off <= k_pos; off++) {
                // Phép chia lấy dư nối vòng tròn 360°: cộng thêm `LIDAR_NUM_SECTORS` (72) trước khi `% 72`
                // để đảm bảo chỉ số `n` KHÔNG BAO GIỜ bị âm trong C++ khi `i + off < 0`!
                int n = (i + off + LIDAR_NUM_SECTORS) % LIDAR_NUM_SECTORS;
                // Lấy giá trị nhỏ hơn (nếu bóng phồng của vật cản này gần hơn vật hiện có ở cung `n` thì cập nhật)
                if (d < inflated_mm[n]) {
                    inflated_mm[n] = d;
                }
            }
        }
    }

    // BƯỚC 3: Tạo mảng `fused_mm[]` (chưa phồng) và hợp nhất 3 cảm biến siêu âm HC-SR04 (gắn ở độ cao 2.5 cm)
    // bằng cách CỘNG ĐỘ LỆCH VỊ TRÍ LẮP ĐẶT để quy đổi số đo từ mặt cảm biến về chung hệ tọa độ TÂM LIDAR!
    // Step 3: Build un-inflated fused_mm[] and fuse 3 fresh HC-SR04 sensors (2.5 cm height)
    // shifted from front-mount coordinates into the unified LiDAR-center frame!
    memcpy(fused_mm, lidar_base, sizeof(fused_mm));

    // 3.1. Siêu âm GIỮA (hướng 0°, gắn trên cản trước cách tâm LiDAR +160 mm)
    // Center HC-SR04 (0 deg, mounted +160 mm ahead of LiDAR center)
    // Chỉ dùng khi cờ `fresh` là true (số đo mới trong vòng 250 ms, không dùng dữ liệu cũ bị ôi)
    if (input.us.fresh[US_CENTER_IDX]) {
        // Khoảng cách từ cản trước (mặt cảm biến) tới vật cản (mm)
        float d_bumper = input.us.dist_mm[US_CENTER_IDX];
        // Lọc chỉ hợp nhất số đo hợp lệ trong dải [20 mm, 1500 mm]
        if (d_bumper >= US_FUSION_MIN_MM && d_bumper <= US_FUSION_MAX_MM) {
            // Quy đổi về khoảng cách tính từ TÂM LIDAR: cộng thêm `US_CENTER_MOUNT_OFFSET_MM` (+160 mm)
            float d_lidar_frame = d_bumper + US_CENTER_MOUNT_OFFSET_MM;
            // Ghi kiểu lấy min vào nón chính giữa [-20°, +20°] của mảng `fused_mm`
            fuseConeMin(fused_mm, US_CENTER_CONE_MIN_DEG, US_CENTER_CONE_MAX_DEG, d_lidar_frame);
            // Làm phồng bất đối xứng cho vật thấp chỉ siêu âm giữa nhìn thấy: mở rộng trái -5° và phải +10° (vì hông trái rộng hơn)
            // Asymmetric frontal inflation for low obstacles detected only by center US
            fuseConeMin(inflated_mm, US_CENTER_CONE_MIN_DEG - 5.0f, US_CENTER_CONE_MAX_DEG + 10.0f, d_lidar_frame);
        }
    }

    // 3.2. Siêu âm TRÁI (gắn mặt vát -60°, cách tâm LiDAR khoảng +110 mm theo phương xuyên tâm)
    // Left HC-SR04 (-60 deg, mounted ~110 mm radially from LiDAR center)
    if (input.us.fresh[US_LEFT_IDX]) {
        float d_mount = input.us.dist_mm[US_LEFT_IDX];
        if (d_mount >= US_FUSION_MIN_MM && d_mount <= US_FUSION_MAX_MM) {
            // Quy đổi về hệ tọa độ tâm LiDAR bằng cách cộng +110 mm
            float d_lidar_frame = d_mount + US_SIDE_MOUNT_OFFSET_MM;
            // Hợp nhất vào hình nón trái [-80°, -25°] của `fused_mm`
            fuseConeMin(fused_mm, US_LEFT_CONE_MIN_DEG, US_LEFT_CONE_MAX_DEG, d_lidar_frame);
            // Đồng thời chặn dải [-75°, -45°] trong `inflated_mm` để VFH-lite không bẻ lái đâm vào vật thấp bên trái
            fuseConeMin(inflated_mm, -75.0f, -45.0f, d_lidar_frame);
        }
    }

    // 3.3. Siêu âm PHẢI (gắn mặt vát +60°, cách tâm LiDAR khoảng +110 mm theo phương xuyên tâm)
    // Right HC-SR04 (+60 deg, mounted ~110 mm radially from LiDAR center)
    if (input.us.fresh[US_RIGHT_IDX]) {
        float d_mount = input.us.dist_mm[US_RIGHT_IDX];
        if (d_mount >= US_FUSION_MIN_MM && d_mount <= US_FUSION_MAX_MM) {
            // Quy đổi về hệ tọa độ tâm LiDAR (+110 mm)
            float d_lidar_frame = d_mount + US_SIDE_MOUNT_OFFSET_MM;
            // Hợp nhất vào hình nón phải [+25°, +80°] của `fused_mm`
            fuseConeMin(fused_mm, US_RIGHT_CONE_MIN_DEG, US_RIGHT_CONE_MAX_DEG, d_lidar_frame);
            // Chặn dải [+45°, +75°] trong `inflated_mm`
            fuseConeMin(inflated_mm, 45.0f, 75.0f, d_lidar_frame);
        }
    }

    // Xuất bản bản sao an toàn của `fused_mm` sang `diag_fused_mm` trong vùng găng spinlock
    // để `telemetryTask` có thể in bản đồ radar ASCII (khi người dùng bấm phím 'r') mà không bị tranh chấp bộ nhớ.
    // Publish copy for optional telemetry radar printout
    portENTER_CRITICAL(&nav_sector_mux);
    memcpy(diag_fused_mm, fused_mm, sizeof(diag_fused_mm));
    portEXIT_CRITICAL(&nav_sector_mux);
}

// ============================================================================
// TẦNG 3B: BỘ TÌM KHE TRỐNG VFH-LITE (CUNG TRƯỚC 240° & TOÀN VÒNG 360° THOÁT KẸT)
// ============================================================================
// ============================================================================
// TIER 3B: VFH-LITE GAP FINDER (FORWARD 240 DEG ARC & FULL 360 DEG ESCAPE)
// ============================================================================

/*
 * STRUCT GapResult: Kết quả trả về của thuật toán tìm thung lũng (khe trống) VFH-lite.
 */
struct GapResult {
    // true nếu tìm được ít nhất 1 khe trống đủ rộng (>= VFH_MIN_GAP_SECTORS = 2 cung = 10°); false nếu bị bít hoàn toàn
    bool  found;
    // Góc hướng đi mục tiêu trong khe tốt nhất (độ, hệ LiDAR: âm = Trái, 0 = Thẳng, dương = Phải)
    float target_deg;
    // Độ rộng của khe trống được chọn tính theo số cung (mỗi cung 5°)
    int   width_sectors;
};

/*
 * Hàm findBestForwardGap: Tìm thung lũng (khe trống) tốt nhất trong cung phía trước 240° [-120°, +120°].
 * Cách hoạt động (Vector Field Histogram rút gọn — VFH-lite):
 * 1. Quét tuần tự qua mảng đã làm phồng `inflated_mm[]` từ góc -120° đến +120°.
 * 2. Gom các cung liên tiếp có khoảng cách >= `clearance_threshold_mm` thành từng "thung lũng" (valley/gap).
 * 3. Loại bỏ các khe quá hẹp (< 2 cung = 10°).
 * 4. Chọn góc mục tiêu `cand_deg` trong khe:
 *    - Với khe HẸP: đi chính giữa khe `0.5 * (start_deg + end_deg)`.
 *    - Với khe RỘNG (rộng hơn 2 * 14° = 28°): áp dụng kỹ thuật VFH+ "wide-valley clamping" — không bẻ
 *      quá sâu sang giữa phòng trống mà chỉ lệch vừa đủ (cách mép vật cản 14°), cố giữ gần hướng thẳng 0°!
 * 5. Tính hàm chi phí (Cost Function): càng gần hướng thẳng 0° (`fabsf(cand_deg)` nhỏ) chi phí càng thấp;
 *    đồng thời thưởng nhẹ `-6.0` (hysteresis) cho khe cùng phía với hướng vừa lái ở bước trước để xe KHÔNG
 *    bị dao động lắc trái-phải liên tục khi có 2 khe đối xứng nhau!
 */
static GapResult findBestForwardGap(float clearance_threshold_mm) {
    // Khởi tạo kết quả mặc định: chưa tìm thấy khe nào
    GapResult best = {false, 0.0f, 0};
    // Chi phí tốt nhất khởi đầu là cực lớn (1 tỷ = 1e9f) để khe hợp lệ đầu tiên luôn thắng
    float best_cost = 1e9f;

    // Quy đổi biên góc quét phía trước (-120° và +120°) sang chỉ số cung tương ứng trong mảng 72 cung
    int sec_min = lidarAngleToSector(-VFH_FORWARD_FOV_HALF_DEG);
    int sec_max = lidarAngleToSector(VFH_FORWARD_FOV_HALF_DEG);
    // Kẹp chỉ số an toàn trong phạm vi hợp lệ [0, 71] (tránh truy cập tràn mảng)
    if (sec_min < 0) sec_min = 0;
    if (sec_max >= LIDAR_NUM_SECTORS) sec_max = LIDAR_NUM_SECTORS - 1;

    // Con trỏ duyệt `i` chạy từ cung trái nhất `sec_min` sang cung phải nhất `sec_max`
    int i = sec_min;
    while (i <= sec_max) {
        // Nếu cung `i` bị chặn (gần hơn ngưỡng thoáng yêu cầu) -> bỏ qua và nhảy sang cung kế tiếp
        if (inflated_mm[i] < clearance_threshold_mm) {
            i++;
            continue;
        }

        // Bắt đầu gặp một dãy cung thoáng liên tiếp: đánh dấu chỉ số bắt đầu `g_start`
        int g_start = i;
        // Kéo dài `i` chừng nào các cung liên tiếp vẫn đạt ngưỡng thoáng >= `clearance_threshold_mm`
        while (i <= sec_max && inflated_mm[i] >= clearance_threshold_mm) {
            i++;
        }
        // Cung thoáng cuối cùng của khe này là `i - 1`, độ rộng (số cung) là `g_end - g_start + 1`
        int g_end   = i - 1;
        int g_width = g_end - g_start + 1;

        // Nếu khe quá hẹp (< 2 cung = 10° sau khi đã làm phồng thân xe) -> bỏ qua khe này
        if (g_width < VFH_MIN_GAP_SECTORS) {
            continue;
        }

        // Đổi 2 mép khe sang góc (độ) và tính tâm hình học của khe
        float start_deg = lidarSectorToAngleDeg(g_start);
        float end_deg   = lidarSectorToAngleDeg(g_end);
        float cand_deg  = 0.5f * (start_deg + end_deg);

        // Kỹ thuật kẹp thung lũng rộng (VFH+ wide-valley clamping):
        // Nếu khe rộng hơn 2 * 14° = 28°, ta chừa lề 14° ở cả 2 mép (`lo` và `hi`), rồi kẹp hướng thẳng 0° vào đoạn [lo, hi]:
        // - Nếu 0° nằm bên trái `lo` -> đi men sát mép trái an toàn `lo`
        // - Nếu 0° nằm bên phải `hi` -> đi men sát mép phải an toàn `hi`
        // - Nếu 0° nằm ngay trong [lo, hi] -> đi thẳng luôn 0°!
        // Classic VFH+ wide-valley clamping: hug 0 deg safely inside wide valleys
        if ((end_deg - start_deg) > (2.0f * VFH_VALLEY_EDGE_MARGIN_DEG)) {
            float lo = start_deg + VFH_VALLEY_EDGE_MARGIN_DEG;
            float hi = end_deg   - VFH_VALLEY_EDGE_MARGIN_DEG;
            if (0.0f < lo)      cand_deg = lo;
            else if (0.0f > hi) cand_deg = hi;
            else                cand_deg = 0.0f;
        }

        // Hàm chi phí (Cost): bằng độ lệch góc so với hướng thẳng 0° (càng ít phải bẻ lái càng tốt)
        // Cost = angular deviation from straight ahead (0 deg), with mild hysteresis
        float cost = fabsf(cand_deg);
        // Độ trễ nhẹ (hysteresis): nếu khe ứng viên cùng phía với hướng vừa lái ở bước trước (`last_steer_dir`),
        // giảm chi phí 6° để ưu tiên giữ ổn định 1 phía, tránh xe "do dự" lắc qua lắc lại giữa 2 bên vật cản!
        if ((last_steer_dir > 0 && cand_deg > 0.0f) ||
            (last_steer_dir < 0 && cand_deg < 0.0f)) {
            cost -= 6.0f;
        }

        // Nếu khe này có chi phí thấp hơn khe tốt nhất trước đó -> chọn khe này làm ứng viên số 1
        if (cost < best_cost) {
            best_cost          = cost;
            best.found         = true;
            best.target_deg    = cand_deg;
            best.width_sectors = g_width;
        }
    }

    // Trả về khe phía trước tốt nhất tìm được (hoặc `found = false` nếu bị chặn kín)
    return best;
}

/*
 * Hàm findBest360Gap: Tìm khe trống tốt nhất trên TOÀN VÒNG TRÒN 360° (dùng khi đã dừng lại để xoay IMU).
 * Thách thức thuật toán với vòng tròn 360° (wrap-around):
 * - Mảng 72 cung bị cắt tại chỉ số 0 (-180°) và 71 (+175°). Nếu có 1 lối thoát rộng nằm ngay sau lưng
 *   (từ +150° vòng qua ±180° sang -150°), duyệt thẳng từ 0..71 sẽ CHẶT ĐÔI khe đó thành 2 khe nhỏ!
 * - Mẹo giải quyết cực hay:
 *   1. Tìm trước 1 cung BỊ CHẶN bất kỳ làm điểm xuất phát `start_offset`.
 *   2. Nếu KHÔNG có cung nào bị chặn (cả 360° đều thoáng!) -> trả về ngay hướng thẳng 0°.
 *   3. Ngược lại, bắt đầu quét vòng tròn đúng 72 bước kể từ `start_offset` dùng phép `(start_offset + k) % 72`.
 *      Nhờ bắt đầu ngay tại một "bức tường", mọi khe trống (kể cả khe sau lưng qua ±180°) đều liền mạch 100%!
 * - Hàm chấm điểm (Score — càng CAO càng tốt):
 *   `score = width_deg * 1.4 - |mid_deg| * 0.8` -> ưu tiên khe RỘNG (trọng số 1.4) nhưng cũng chuộng góc xoay NHỎ (phạt 0.8).
 *   Ngoài ra, trong vòng 2.5 giây sau lần xoay trước (`NAV_TURN_MEMORY_MS`), cộng thưởng `+20.0` cho hướng
 *   cùng chiều xoay cũ để chống kẹt vòng lặp "xoay trái -> rồi lại xoay phải trả về chỗ cũ"!
 */
// Search full 360-degree ring (handles wrap-around across -180/+180 deg) when
// stopped in danger zone to choose the cleanest IMU rotation heading.
static GapResult findBest360Gap(float clearance_threshold_mm) {
    GapResult best = {false, 0.0f, 0};
    // Điểm cao nhất khởi đầu là âm vô cực (-1 tỷ) để khe đầu tiên luôn lớn hơn
    float best_score = -1e9f;

    // Bước 1: Tìm chỉ số cung bị chặn đầu tiên để làm mốc neo (anchor) tránh cắt đôi khe nối vòng ±180°
    int start_offset = -1;
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        if (inflated_mm[i] < clearance_threshold_mm) {
            start_offset = i;
            break;
        }
    }
    // Trường hợp đặc biệt: `start_offset < 0` nghĩa là KHÔNG có cung nào bị chặn trên cả 360° -> đi thẳng 0°!
    if (start_offset < 0) {
        best.found         = true;
        best.target_deg    = 0.0f;
        best.width_sectors = LIDAR_NUM_SECTORS;
        return best;
    }

    // Bước 2: Duyệt trọn 1 vòng 72 cung bắt đầu từ mốc tường `start_offset`
    int k = 0;
    while (k < LIDAR_NUM_SECTORS) {
        // Chỉ số cung thật trong mảng vòng tròn 0..71
        int idx = (start_offset + k) % LIDAR_NUM_SECTORS;
        // Nếu cung này bị chặn -> bước tiếp
        if (inflated_mm[idx] < clearance_threshold_mm) {
            k++;
            continue;
        }

        // Bắt đầu 1 chuỗi cung thoáng liên tục (run)
        int run_start = k;
        // Kéo dài chuỗi chừng nào cung tiếp theo trên vòng tròn vẫn thoáng
        while (k < LIDAR_NUM_SECTORS &&
               inflated_mm[(start_offset + k) % LIDAR_NUM_SECTORS] >= clearance_threshold_mm) {
            k++;
        }
        // Chiều dài chuỗi thoáng (tính bằng số cung)
        int run_len = k - run_start;
        // Loại bỏ khe hẹp hơn ngưỡng tối thiểu (2 cung = 10°)
        if (run_len < VFH_MIN_GAP_SECTORS) {
            continue;
        }

        // Tính chỉ số cung chính giữa khe trên vòng tròn (cách này luôn đúng ngay cả khi khe vắt qua ±180°!)
        int mid_k   = run_start + (run_len / 2);
        int mid_idx = (start_offset + mid_k) % LIDAR_NUM_SECTORS;
        // Quy đổi cung chính giữa sang góc LiDAR (độ)
        float mid_deg = lidarSectorToAngleDeg(mid_idx);

        // Tính độ rộng khe theo độ (mỗi cung 5°) và tính điểm ưu tiên: khe rộng (+1.4) trừ góc phải xoay (-0.8)
        float width_deg = static_cast<float>(run_len) * LIDAR_SECTOR_WIDTH_DEG;
        float score     = width_deg * 1.4f - fabsf(mid_deg) * 0.8f;

        // Bộ nhớ chống dao động xoay (Anti-oscillation turn memory trong 2.5 giây):
        // CHÚ Ý QUY ƯỚC DẤU:
        // - `last_turn_dir > 0` (xoay TRÁI CCW) tương ứng với góc LiDAR ÂM (`mid_deg < 0`, bên trái).
        // - `last_turn_dir < 0` (xoay PHẢI CW)  tương ứng với góc LiDAR DƯƠNG (`mid_deg > 0`, bên phải).
        // Nếu khe này cùng chiều xoay gần nhất -> cộng thưởng +20 điểm để tránh xoay qua xoay lại!
        unsigned long now_ms = millis();
        if (now_ms - last_turn_ms <= NAV_TURN_MEMORY_MS) {
            if ((last_turn_dir > 0 && mid_deg < 0.0f) ||
                (last_turn_dir < 0 && mid_deg > 0.0f)) {
                score += 20.0f;
            }
        }

        // Nếu khe này đạt điểm cao nhất từ đầu đến giờ -> lưu làm kết quả tốt nhất
        if (score > best_score) {
            best_score         = score;
            best.found         = true;
            best.target_deg    = mid_deg;
            best.width_sectors = run_len;
        }
    }

    return best;
}

/*
 * Hàm computeCruiseSpeedMm: Nội suy tuyến tính tốc độ tiến (PWM) theo khoảng trống phía trước `front_mm`.
 * Tại sao cần giảm tốc mượt thay vì chạy hết ga rồi phanh gấp?
 * - Khi `front_mm >= D_AVOID_MM` (960 mm): chạy tốc độ hành trình đầy đủ `NAV_CRUISE_PWM` (74).
 * - Khi `front_mm <= D_STOP_MM` (360 mm): hạ về tốc độ chậm thận trọng `NAV_SLOW_PWM` (54).
 * - Trong khoảng trung gian [360..960 mm]: giảm đều tuyến tính (linear interpolation) từ 74 xuống 54,
 *   giúp xe vào cua lách chân ghế êm ái, giảm trượt bánh Mecanum và cho LiDAR nhiều thời gian quan sát hơn.
 */
static int computeCruiseSpeedMm(float front_mm) {
    // Đường thoáng >= 960 mm -> giữ nguyên tốc độ hành trình 74 PWM
    if (front_mm >= D_AVOID_MM) {
        return NAV_CRUISE_PWM;
    }
    // Gần ngưỡng dừng <= 360 mm -> chạy tốc độ tối thiểu 54 PWM
    if (front_mm <= D_STOP_MM) {
        return NAV_SLOW_PWM;
    }
    // Tính tỷ lệ nội suy `ratio` nằm trong đoạn [0.0, 1.0] (0 tại 360 mm, 1 tại 960 mm)
    float ratio = (front_mm - D_STOP_MM) / (D_AVOID_MM - D_STOP_MM);
    // Nội suy PWM; cộng `+ 0.5f` trước khi ép kiểu sang `int` để làm tròn gần nhất (thay vì luôn cắt phần thập phân)
    int pwm = NAV_SLOW_PWM + static_cast<int>(ratio * (NAV_CRUISE_PWM - NAV_SLOW_PWM) + 0.5f);
    // Hàm `constrain(x, min, max)` của Arduino kẹp chắc chắn kết quả nằm trong [54, 74]
    return constrain(pwm, NAV_SLOW_PWM, NAV_CRUISE_PWM);
}

/*
 * Hàm computeVfhAvoidanceCmd: BỘ HOẠCH ĐỊNH LÁI TRÁNH MƯỢT VFH-LITE (CHẾ ĐỘ MECANUM ĐA HƯỚNG)
 * Cách hoạt động:
 * 1. Kiểm tra 2 ngưỡng an toàn trước tiên:
 *    - `< D_EMERGENCY_MM` (300 mm = 14 cm từ cản trước) -> trả về `AVOID_EMERGENCY`.
 *    - `< D_STOP_MM` (360 mm = 20 cm từ cản trước)      -> trả về `AVOID_DANGER_STOP`.
 * 2. Kiểm tra đường thẳng đã hoàn toàn thoáng chưa (cả hộp va chạm lẫn cung chính giữa đã làm phồng >= 960 mm)
 *    -> nếu thoáng hoàn toàn, trả về `AVOID_CLEAR` với `vx = NAV_CRUISE_PWM`, giữ thẳng hướng IMU.
 * 3. Khi đang trong vùng tránh [360..960 mm]:
 *    - Chạy `findBestForwardGap(960 mm)`. Nếu hành lang hẹp không có khe >= 960 mm, hạ ngưỡng dự phòng
 *      xuống `D_STOP_MM + 120 mm = 480 mm` để vẫn luồn lách được qua cửa/hành lang hẹp.
 *    - Nếu vẫn không thấy khe hoặc khe lệch quá gắt (> 72°) -> yêu cầu dừng để xoay tại chỗ (`AVOID_DANGER_STOP`).
 *    - Ngược lại (`AVOID_STEERING`): phân tách vector vận tốc Mecanum theo lượng giác:
 *      * Tiến `vx ~ cos(rad)`: góc bẻ càng lớn càng giảm tốc độ tiến (nhưng không nhỏ hơn 0.40 lần).
 *      * Trượt ngang `vy ~ sin(rad)`: trượt đồng thời sang phía khe trống (có kiểm tra không cọ tường hông!).
 *      * Xoay nhẹ `wz = -target_deg * Kp`: xoay mũi xe dần hướng về tâm khe (dấu TRỪ vì LiDAR + là Phải, còn wz + là Trái CCW!).
 */
// Compute smooth continuous AvoidanceCmd in the avoidance zone
static AvoidanceCmd computeVfhAvoidanceCmd(float front_mm, float left_mm, float right_mm) {
    // Khởi tạo gói lệnh mặc định an toàn (mọi vận tốc = 0, trạng thái CLEAR, giữ hướng IMU = true)
    AvoidanceCmd cmd = {0.0f, 0.0f, 0.0f, AVOID_CLEAR, 0.0f, true, true};

    // Tầng bảo vệ 1: Quá sát vùng khẩn cấp (< 300 mm từ tâm LiDAR = < 14 cm từ cản trước) -> báo EMERGENCY ngay!
    if (front_mm < D_EMERGENCY_MM) {
        cmd.state     = AVOID_EMERGENCY;
        cmd.gap_found = false;
        return cmd;
    }

    // Tầng bảo vệ 2: Quá sát vùng dừng (< 360 mm từ tâm LiDAR = < 20 cm từ cản trước) -> báo DANGER_STOP để dừng & xoay
    if (front_mm < D_STOP_MM) {
        cmd.state     = AVOID_DANGER_STOP;
        cmd.gap_found = false;
        return cmd;
    }

    // Kiểm tra xem cả hộp va chạm chữ nhật phía trước LẪN cung tâm 0° (index 36) sau khi làm phồng đều thoáng >= 960 mm hay không
    // Check if forward rectangular path & center inflated sector are completely clear
    bool center_clear = (front_mm >= D_AVOID_MM) &&
                        (inflated_mm[LIDAR_CENTER_SECTOR_IDX] >= D_AVOID_MM);
    if (center_clear) {
        // Đường thẳng hoàn toàn sạch -> chạy thẳng hành trình 74 PWM, không trượt ngang, không xoay, bật giữ hướng IMU
        cmd.state        = AVOID_CLEAR;
        cmd.vx           = static_cast<float>(NAV_CRUISE_PWM);
        cmd.vy           = 0.0f;
        cmd.wz           = 0.0f;
        cmd.target_deg   = 0.0f;
        cmd.hold_heading = true;
        return cmd;
    }

    // Đang trong vùng tránh [360..960 mm]: chạy bộ tìm khe phía trước VFH-lite với ngưỡng tiêu chuẩn 960 mm
    // In avoidance zone [D_STOP_MM, D_AVOID_MM]: run VFH-lite gap finder
    GapResult gap = findBestForwardGap(D_AVOID_MM);
    if (!gap.found) {
        // Phương án dự phòng cho hành lang hẹp: nới lỏng ngưỡng tìm khe xuống 360 + 120 = 480 mm
        // Narrow corridor fallback: relax threshold above D_STOP_MM
        gap = findBestForwardGap(D_STOP_MM + 120.0f);
    }

    // Nếu vẫn không tìm thấy khe nào, HOẶC khe trống lệch quá gắt (> 72° = VFH_ROTATE_INPLACE_DEG)
    // thì không nên vừa chạy vừa bẻ cua gắt mà báo dừng hẳn (`AVOID_DANGER_STOP`) để xoay tại chỗ bằng IMU
    if (!gap.found || fabsf(gap.target_deg) > VFH_ROTATE_INPLACE_DEG) {
        cmd.state      = AVOID_DANGER_STOP;
        cmd.gap_found  = gap.found;
        cmd.target_deg = gap.target_deg;
        return cmd;
    }

    // Đã có khe trống hợp lệ trong dải [-72°, +72°] -> chuyển sang chế độ lái tránh mượt liên tục
    cmd.state      = AVOID_STEERING;
    cmd.gap_found  = true;
    cmd.target_deg = gap.target_deg;

    // Cập nhật trí nhớ hướng lái `last_steer_dir` (chỉ khi góc lệch vượt vùng chết ±6°) để làm hysteresis cho khung hình sau
    if (gap.target_deg > VFH_STRAIGHT_DEADBAND_DEG) {
        last_steer_dir = 1;
    } else if (gap.target_deg < -VFH_STRAIGHT_DEADBAND_DEG) {
        last_steer_dir = -1;
    }

    // Độ lớn góc lệch (không dấu) và tốc độ tiến cơ sở nội suy theo `front_mm`
    float abs_deg = fabsf(gap.target_deg);
    int base_vx   = computeCruiseSpeedMm(front_mm);

    // Nếu góc khe trống nằm trong vùng chết thẳng (<= 6°): chỉ cần chạy thẳng giảm tốc theo `base_vx` + IMU giữ hướng
    if (abs_deg <= VFH_STRAIGHT_DEADBAND_DEG) {
        cmd.vx           = static_cast<float>(base_vx);
        cmd.vy           = 0.0f;
        cmd.wz           = 0.0f;
        cmd.hold_heading = true;
        return cmd;
    }

    // Lái Mecanum mượt kết hợp tiến + trượt ngang + xoay nhẹ về tâm khe trống:
    //   - `gap.target_deg > 0` (khe bên PHẢI) -> `vy > 0` (trượt PHẢI), `wz < 0` (xoay PHẢI CW)
    //   - `gap.target_deg < 0` (khe bên TRÁI) -> `vy < 0` (trượt TRÁI), `wz > 0` (xoay TRÁI CCW)
    // Continuous Mecanum steering + lateral strafe toward free gap center:
    //   gap.target_deg > 0 (Right) -> vy > 0 (strafe right), wz < 0 (rotate CW right)
    //   gap.target_deg < 0 (Left)  -> vy < 0 (strafe left),  wz > 0 (rotate CCW left)
    // Đổi góc mục tiêu sang radian để tính lượng giác cos/sin
    float rad = gap.target_deg * DEG_TO_RAD;
    // Giảm vận tốc tiến tỷ lệ theo `cos(rad)` (góc càng lệch ngang càng đi chậm lại), chặn dưới tối thiểu 40% tốc độ cơ sở
    float vx_scaled = static_cast<float>(base_vx) * fmaxf(0.40f, cosf(rad));
    // Giảm tốc dứt khoát thêm 20% (`*= 0.80f`) khi vật cản đã vào gần trong phạm vi 40 cm tính từ cản trước (160 + 400 = 560 mm)
    // Slow down more decisively when an obstacle is within ~40 cm of the front bumper
    if (front_mm < (LIDAR_TO_FRONT_MM + 400.0f)) {
        vx_scaled *= 0.80f;
    }
    // Chặn sàn vận tốc tiến tối thiểu bằng 72% của `NAV_SLOW_PWM` (~39 PWM) để bánh xe không bị khựng do ma sát tĩnh
    cmd.vx = fmaxf(static_cast<float>(NAV_SLOW_PWM) * 0.72f, vx_scaled);

    // Tính vận tốc trượt ngang Mecanum mong muốn `vy = sin(rad) * 78`, có bảo vệ chống đâm hông bất đối xứng:
    // - Nếu muốn trượt PHẢI (`desired_vy > 0`) nhưng bên phải quá sát (`right_mm < 260 mm`) -> hủy trượt ngang (= 0)
    // - Nếu muốn trượt TRÁI (`desired_vy < 0`) nhưng bên trái quá sát (`left_mm < 290 mm`) -> hủy trượt ngang (= 0)
    // Guard lateral strafe against asymmetric side clearances
    float desired_vy = sinf(rad) * static_cast<float>(VFH_STRAFE_MAX_PWM);
    if (desired_vy > 0.0f && right_mm < D_SIDE_RIGHT_SAFE_MM) {
        desired_vy = 0.0f;
    } else if (desired_vy < 0.0f && left_mm < D_SIDE_LEFT_SAFE_MM) {
        desired_vy = 0.0f;
    }
    // Kẹp `cmd.vy` chắc chắn trong dải [-78, +78] PWM
    cmd.vy = constrain(desired_vy, -static_cast<float>(VFH_STRAFE_MAX_PWM),
                                    static_cast<float>(VFH_STRAFE_MAX_PWM));

    // Tính tốc độ xoay tỉ lệ P: dấu TRỪ (`-gap.target_deg`) đổi từ quy ước LiDAR (+Phải) sang quy ước động cơ (+Trái CCW)
    float raw_wz = -gap.target_deg * VFH_STEER_OMEGA_KP;
    // Chỉ kích hoạt xoay mũi xe khi góc lệch > 9° (tránh rung mũi xe ở góc nhỏ, khi góc <= 9° chỉ cần trượt ngang là đủ mượt!)
    if (abs_deg > 9.0f) {
        // Kẹp độ lớn tốc độ xoay trong [34, 74] PWM: mức sàn 34 PWM giúp thắng ma sát con lăn Mecanum để xe thật sự xoay được
        float mag = constrain(fabsf(raw_wz),
                              static_cast<float>(VFH_STEER_MIN_OMEGA_PWM),
                              static_cast<float>(VFH_STEER_MAX_OMEGA_PWM));
        // Khôi phục lại dấu xoay ban đầu của `raw_wz` bằng toán tử 3 ngôi
        cmd.wz = (raw_wz >= 0.0f) ? mag : -mag;
    } else {
        // Góc lệch nhỏ (6°..9°): không xoay mũi, chỉ tiến + trượt ngang
        cmd.wz = 0.0f;
    }
    // Nếu không có lệnh xoay (`|wz| < 1.0`) -> bật cờ `hold_heading = true` nhờ IMU trên Uno giữ thẳng góc mũi xe khi trượt chéo!
    cmd.hold_heading = (fabsf(cmd.wz) < 1.0f);
    return cmd;
}

// ============================================================================
// CÁC HÀM GIAO DIỆN CÔNG KHAI (PUBLIC API)
// ============================================================================
// ============================================================================
// PUBLIC API
// ============================================================================

/*
 * Hàm initNavigation: Đặt lại toàn bộ trạng thái nội bộ và xóa sạch 3 mảng 72 cung về trạng thái khởi động ban đầu.
 * Được gọi 1 lần trong `setup()` của `main.cpp` trước khi tạo các FreeRTOS Task.
 */
void initNavigation() {
    // Bắt đầu ở trạng thái chờ Arduino Uno boot xong & hiệu chuẩn xong cảm biến góc IMU
    nav_state           = NAV_WAIT_DRIVER;
    // Đặt trạng thái báo cáo cũ khác với `nav_state` để khung đầu tiên báo `state_changed = true`
    prev_reported       = NAV_PAUSED;
    // Mặc định bật chế độ đa cảm biến (LiDAR + 3 siêu âm)
    lidar_fusion_on     = true;
    // Ghi mốc thời gian bắt đầu chờ driver
    state_enter_ms      = millis();
    // Xóa toàn bộ mốc thời gian, hướng nhớ, bộ đếm xoay/lùi và lệnh vận tốc cũ về giá trị ban đầu
    last_cmd_sent_ms    = 0;
    last_turn_ms        = 0;
    strafe_dir          = 0;
    last_turn_dir       = 1;
    last_steer_dir      = 0;
    consecutive_turns   = 0;
    consecutive_backups = 0;
    backup_phase        = 0;
    last_cmd_vx         = 0;
    last_cmd_vy         = 0;
    last_cmd_omega      = 0;
    last_cmd_rot_deg    = 0.0f;

    // Điền toàn bộ 72 cung của 3 mảng cực bằng khoảng cách tối đa 4000 mm (thoáng) để tránh rác bộ nhớ
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        fused_mm[i]      = LIDAR_MAX_AVOID_MM;
        inflated_mm[i]   = LIDAR_MAX_AVOID_MM;
        diag_fused_mm[i] = LIDAR_MAX_AVOID_MM;
    }
}

/*
 * Hàm setNavigationPaused: Tạm dừng hoặc tiếp tục chạy tự hành (được gọi khi người dùng nhấn phím 'p', 's', 'g').
 */
void setNavigationPaused(bool paused) {
    if (paused) {
        // Chuyển sang NAV_PAUSED -> hàm `transitionTo` sẽ lập tức gửi `sendStopCmd()` xuống Arduino Uno!
        transitionTo(NAV_PAUSED);
    } else if (nav_state == NAV_PAUSED) {
        // Chỉ thoát Pause nếu hiện thực sự đang ở NAV_PAUSED:
        // Xóa bộ lọc trung vị siêu âm cũ (tránh dùng số đo cũ trước lúc Pause) và reset bộ đếm kẹt
        resetUltrasonicFilter();
        consecutive_turns   = 0;
        consecutive_backups = 0;
        // Bắt đầu lại từ trạng thái chạy thẳng hành trình
        transitionTo(NAV_CRUISE_FORWARD);
    }
}

/*
 * Hàm isNavigationPaused: Trả về true nếu hệ thống đang tạm dừng (NAV_PAUSED).
 */
bool isNavigationPaused() {
    return (nav_state == NAV_PAUSED);
}

/*
 * Hàm setLidarFusionEnabled: Bật/tắt việc sử dụng LiDAR trong thuật toán hợp nhất cảm biến (phím 'l').
 */
void setLidarFusionEnabled(bool enabled) {
    lidar_fusion_on = enabled;
}

/*
 * Hàm isLidarFusionEnabled: Trả về true nếu hợp nhất LiDAR đang được bật.
 */
bool isLidarFusionEnabled() {
    return lidar_fusion_on;
}

/*
 * Hàm getLastFusedSectorsMm: Sao chép mảng 72 cung đã hợp nhất gần nhất ra `out_mm` một cách an toàn đa luồng.
 * Dùng spinlock `nav_sector_mux` để đảm bảo `telemetryTask` không đọc mảng giữa lúc `controlTask` đang `memcpy` ghi đè.
 */
void getLastFusedSectorsMm(float out_mm[LIDAR_NUM_SECTORS]) {
    // Khóa spinlock
    portENTER_CRITICAL(&nav_sector_mux);
    // Sao chép trọn 72 số float (288 byte) từ `diag_fused_mm` sang mảng đầu ra `out_mm`
    memcpy(out_mm, diag_fused_mm, sizeof(diag_fused_mm));
    // Mở khóa spinlock
    portEXIT_CRITICAL(&nav_sector_mux);
}

/*
 * ============================================================================
 * HÀM CHÍNH updateNavigation: MỘT BƯỚC NHẢY 100 HZ CỦA TOÀN BỘ BỘ NÃO ĐIỀU HƯỚNG
 * ============================================================================
 * Cách hoạt động tổng thể trong mỗi chu kỳ 10 ms:
 * 1. Hợp nhất cảm biến (LiDAR + 3 siêu âm) và làm phồng vật cản bất đối xứng.
 * 2. Tính khoảng cách an toàn 4 phía (trước = min giữa hình nón [-25°, +25°] và
 *    hộp va chạm chữ nhật [-160 mm trái, +130 mm phải]; trái [-95°, -25°];
 *    phải [+25°, +95°]; sau [±145°..±180°]) và quy đổi về "khoảng trống mép thân xe"
 *    (body-edge clearance) để so sánh công bằng dù tâm LiDAR bị đặt lệch.
 * 3. Tính trước lệnh VFH-lite (`cmd`), đồng thời cho siêu âm khẩn cấp (`us_emerg`)
 *    quyền phủ quyết trực tiếp (bypass) ép `cmd.state = AVOID_EMERGENCY`.
 * 4. Chạy khối `switch (nav_state)` của máy trạng thái hữu hạn 9 trạng thái (FSM)
 *    để quyết định chuyển trạng thái và gửi lệnh vận tốc/xoay xuống Arduino Uno.
 * 5. Đóng gói toàn bộ thông số vào `NavDebugSnapshot` trả về cho `controlTask`.
 */
NavDebugSnapshot updateNavigation(const PerceptionInput& input) {
    // Biến nhận kết quả đầu ra: LiDAR có đang hoạt động không và khoảng cách trước riêng của LiDAR
    bool  lidar_used     = false;
    float lidar_front_mm = LIDAR_MAX_AVOID_MM;
    // Tầng 2 & 3A: Xây dựng đồng thời mảng `fused_mm[]` (chưa phồng) và `inflated_mm[]` (đã phồng bất đối xứng)
    buildFusedAndInflatedHistogram(input, lidar_used, lidar_front_mm);

    // Kết hợp hình nón thẳng trước [-25°, +25°] với hộp va chạm chữ nhật bất đối xứng
    // [-160 mm bên trái, +130 mm bên phải] trên toàn cung [-85°, +85°], rồi lấy giá trị NHỎ HƠN (`fminf`)
    // để đảm bảo không bao giờ bỏ lọt cả vật thẳng trước lẫn chân ghế mảnh ở góc chéo sắp quệt bánh xe!
    // Combine narrow frontal cone [-25, +25] deg with full asymmetric rectangular
    // swept collision box [-160mm left, +130mm right] across [-85, +85] deg!
    float front_cone_mm = minSectorRangeMm(fused_mm, -25.0f, 25.0f);
    float box_front_mm  = computeRectangularFrontBoxMinYMm(fused_mm);
    float front_mm      = fminf(front_cone_mm, box_front_mm);

    // Khoảng cách gần nhất tính từ tâm LiDAR sang 3 phía còn lại:
    // Trái [-95°, -25°], Phải [+25°, +95°] và Sau đuôi (|góc| >= 145°)
    float left_mm       = minSectorRangeMm(fused_mm, -95.0f, -25.0f);
    float right_mm      = minSectorRangeMm(fused_mm,  25.0f,  95.0f);
    float rear_mm       = minRearRangeMm(fused_mm);

    // Quy đổi sang "khoảng trống tính từ MÉP NGOÀI THÂN XE" bằng cách trừ phần kích thước bất đối xứng
    // của khung xe (trái -120 mm, phải -90 mm, trước -160 mm, sau -80 mm); `fmaxf(0.0f, ...)` chặn không âm.
    // Nhờ quy về mép thân xe, ta so sánh công bằng trái vs phải (khi căn giữa hành lang hoặc chọn chiều xoay)
    // và in số liệu cm cực kỳ trực quan cho người đọc Serial Monitor!
    // Body-edge clearances (useful for symmetric comparisons & intuitive telemetry)
    float left_edge_mm  = fmaxf(0.0f, left_mm  - LIDAR_TO_LEFT_MM);
    float right_edge_mm = fmaxf(0.0f, right_mm - LIDAR_TO_RIGHT_MM);
    float front_edge_mm = fmaxf(0.0f, front_mm - LIDAR_TO_FRONT_MM);
    float rear_edge_mm  = fmaxf(0.0f, rear_mm  - LIDAR_TO_REAR_MM);

    // Cờ khẩn cấp trực tiếp từ 3 cảm biến siêu âm (vật thấp sát cản trước < 15 cm hoặc sát hông < 14 cm)
    bool us_emerg = input.us.emergency_close;

    // Tính lệnh lái tránh VFH-lite tức thời dựa trên `front_mm`, `left_mm`, `right_mm` và mảng `inflated_mm[]`
    AvoidanceCmd cmd = computeVfhAvoidanceCmd(front_mm, left_mm, right_mm);
    // Phủ quyết an toàn cao nhất: nếu siêu âm báo khẩn cấp, ép ngay trạng thái tránh thành `AVOID_EMERGENCY`
    if (us_emerg) {
        cmd.state = AVOID_EMERGENCY;
    }

    // Lấy thời điểm hiện tại (`now_ms`), thời gian đã ở trong trạng thái hiện tại (`elapsed_ms`),
    // và gói phản hồi mới nhất từ Arduino Uno (`drv`)
    unsigned long now_ms     = millis();
    unsigned long elapsed_ms = now_ms - state_enter_ms;
    ArduinoTelemetry drv     = getArduinoTelemetry();

    // ========================================================================
    // MÁY TRẠNG THÁI HỮU HẠN ĐIỀU HƯỚNG (NAVIGATION FSM - 9 TRẠNG THÁI)
    // ========================================================================
    switch (nav_state) {
        // --------------------------------------------------------------------
        // TRẠNG THÁI 1: NAV_PAUSED (Tạm dừng theo yêu cầu người dùng)
        // --------------------------------------------------------------------
        case NAV_PAUSED:
            // Cứ mỗi 300 ms gửi nhắc lại lệnh STOP một lần để giữ Uno luôn khóa động cơ an toàn
            if (now_ms - last_cmd_sent_ms >= 300UL) {
                sendStopCmd();
                last_cmd_sent_ms = now_ms;
            }
            break;

        // --------------------------------------------------------------------
        // TRẠNG THÁI 2: NAV_WAIT_DRIVER (Chờ Arduino Uno & IMU khởi động xong)
        // --------------------------------------------------------------------
        case NAV_WAIT_DRIVER:
            // Gửi gói nhịp tim (heartbeat) mỗi 250 ms để báo hiệu ESP32-C6 đã sẵn sàng và giữ đường truyền sống
            if (now_ms - last_cmd_sent_ms >= 250UL) {
                sendHeartbeatCmd();
                last_cmd_sent_ms = now_ms;
            }
            // Thoát chờ ngay khi Uno báo sẵn sàng (`drv.driver_ready`), HOẶC hết thời gian chờ tối đa 4 giây (timeout dự phòng)
            if (drv.driver_ready || elapsed_ms >= NAV_DRIVER_WAIT_TIMEOUT_MS) {
                // Đặt góc Yaw của IMU về 0° làm hướng chuẩn ban đầu
                sendZeroYawCmd();
                // Xóa bộ lọc siêu âm để bắt đầu nhận số đo sạch
                resetUltrasonicFilter();
                // Bắt đầu chạy thẳng tự hành!
                transitionTo(NAV_CRUISE_FORWARD);
            }
            break;

        // --------------------------------------------------------------------
        // TRẠNG THÁI 3 & 4: NAV_CRUISE_FORWARD (Đi thẳng) & NAV_AVOID_SMOOTH (Lái tránh mượt VFH-lite)
        // (Hai `case` viết liền nhau gọi là "fall-through" trong C++: dùng chung cùng một khối logic đánh giá an toàn)
        // --------------------------------------------------------------------
        case NAV_CRUISE_FORWARD:
        case NAV_AVOID_SMOOTH: {
            // Đánh giá 5 cờ khoảng cách an toàn tức thời:
            // - `front_emerg`: siêu âm khẩn cấp HOẶC phía trước < 300 mm (< 14 cm từ cản trước)
            bool front_emerg = us_emerg || (front_mm < D_EMERGENCY_MM);
            // - `left_crit` / `right_crit`: hông trái < 215 mm hoặc hông phải < 185 mm (mép thân < 9.5 cm -> cực nguy hiểm)
            bool left_crit   = (left_mm  < D_SIDE_LEFT_CRIT_MM);
            bool right_crit  = (right_mm < D_SIDE_RIGHT_CRIT_MM);
            // - `left_close` / `right_close`: hông trái < 290 mm hoặc hông phải < 260 mm (mép thân < 17 cm -> cần né hông)
            bool left_close  = (left_mm  < D_SIDE_LEFT_SAFE_MM);
            bool right_close = (right_mm < D_SIDE_RIGHT_SAFE_MM);

            // Ưu tiên 1 (Khẩn cấp): Trước cực sát HOẶC bị kẹp cực sát CẢ 2 bên hông -> phanh và lùi khẩn cấp ngay!
            if (front_emerg || (left_crit && right_crit)) {
                transitionTo(NAV_EMERGENCY_BACKUP);
                break;
            }

            // Ưu tiên 2 (Vùng dừng): VFH báo `AVOID_DANGER_STOP` (không còn khe < 72°) HOẶC trước < 360 mm -> dừng lại quyết định xoay!
            if (cmd.state == AVOID_DANGER_STOP || front_mm < D_STOP_MM) {
                transitionTo(NAV_DECIDE_TURN);
                break;
            }

            // Ưu tiên 3 (Vùng tránh mượt [360..960 mm]): VFH-lite tìm được khe phía trước -> chạy tránh liên tục!
            // Smooth VFH-lite avoidance when obstacle is in [D_STOP_MM, D_AVOID_MM]
            if (cmd.state == AVOID_STEERING) {
                // Nếu đang từ CRUISE chuyển sang AVOID_SMOOTH thì cập nhật nhãn trạng thái (không gọi `transitionTo` vì không muốn gửi lệnh STOP làm xe khựng!)
                if (nav_state != NAV_AVOID_SMOOTH) {
                    nav_state      = NAV_AVOID_SMOOTH;
                    state_enter_ms = now_ms;
                }
                // Làm tròn bộ 3 vận tốc float sang int bằng `lroundf()` rồi gửi xuống Arduino Uno
                issueVelocity(
                    static_cast<int>(lroundf(cmd.vx)),
                    static_cast<int>(lroundf(cmd.vy)),
                    static_cast<int>(lroundf(cmd.wz)),
                    cmd.hold_heading
                );
                break;
            }

            // Ưu tiên 4 (Phía trước thoáng nhưng 1 bên hông sát tường): kích hoạt trượt ngang Mecanum (Strafe Nudge) để đẩy xe ra xa tường!
            // Forward clear: check asymmetric side walls for gentle Mecanum strafe nudge
            if (left_close && !right_close) {
                // Hông TRÁI sát vật cản, hông PHẢI thoáng -> trượt sang PHẢI (`strafe_dir = +1`, +vy)
                strafe_dir = 1;  // Obstacle on left -> strafe RIGHT (+vy)
                transitionTo(NAV_SIDE_STRAFE_NUDGE);
                break;
            }
            if (right_close && !left_close) {
                // Hông PHẢI sát vật cản, hông TRÁI thoáng -> trượt sang TRÁI (`strafe_dir = -1`, -vy)
                strafe_dir = -1; // Obstacle on right -> strafe LEFT (-vy)
                transitionTo(NAV_SIDE_STRAFE_NUDGE);
                break;
            }

            // Ưu tiên 5 (Hành lang hẹp sát CẢ 2 bên nhưng chưa tới mức critical):
            // Đi chậm `NAV_SLOW_PWM` (54) đồng thời dùng bộ điều khiển tỷ lệ P tự động căn xe vào CHÍNH GIỮA hành lang!
            // Both sides close in narrow corridor -> center by true body-edge clearance
            if (left_close && right_close) {
                // Hiệu khoảng trống mép phải - mép trái (đổi mm sang cm bằng `* 0.1f`):
                // > 0 nghĩa là bên phải rộng hơn -> cần trượt nhẹ sang phải (+vy); < 0 nghĩa là bên trái rộng hơn -> trượt sang trái (-vy)
                float diff_cm = (right_edge_mm - left_edge_mm) * 0.1f;
                int vy_center = 0;
                // Vùng chết (deadband) ±3 cm: chỉ chỉnh ngang khi lệch tâm > 3 cm để tránh lắc qua lại trong hành lang
                if (fabsf(diff_cm) > 3.0f) {
                    // Khuếch đại P nhẹ (`diff_cm * 3.0f`) và kẹp tối đa ±48 PWM để trượt cực êm
                    vy_center = constrain(static_cast<int>(diff_cm * 3.0f), -48, 48);
                }
                // Vừa tiến chậm vừa căn giữa hành lang, bật IMU giữ thẳng góc mũi xe (`hold_heading = true`)
                issueVelocity(NAV_SLOW_PWM, vy_center, 0, true);
                break;
            }

            // Ưu tiên 6 (Đường hoàn toàn thoáng cả trước lẫn 2 bên): chạy thẳng hành trình bình thường!
            if (nav_state != NAV_CRUISE_FORWARD) {
                nav_state      = NAV_CRUISE_FORWARD;
                state_enter_ms = now_ms;
            }
            // Tiến thẳng `NAV_CRUISE_PWM` (74), vy = 0, omega = 0, bật IMU giữ thẳng hướng (`true`)
            issueVelocity(NAV_CRUISE_PWM, 0, 0, true);

            // Nếu đã chạy thẳng thoáng liên tục đủ 1.2 giây (`CRUISE_CLEAR_RESET_MS`) -> chứng tỏ xe đã thoát hẳn vùng kẹt:
            // xóa sạch bộ đếm xoay/lùi liên tiếp và trí nhớ hướng lái về 0!
            if (elapsed_ms >= CRUISE_CLEAR_RESET_MS) {
                consecutive_turns   = 0;
                consecutive_backups = 0;
                last_steer_dir      = 0;
            }
            break;
        }

        // --------------------------------------------------------------------
        // TRẠNG THÁI 5: NAV_SIDE_STRAFE_NUDGE (Trượt ngang Mecanum né tường/hông)
        // --------------------------------------------------------------------
        case NAV_SIDE_STRAFE_NUDGE: {
            // Luôn ưu tiên kiểm tra va chạm phía trước trong lúc đang trượt ngang:
            if (us_emerg || front_mm < D_EMERGENCY_MM) {
                transitionTo(NAV_EMERGENCY_BACKUP);
                break;
            }
            if (front_mm < D_STOP_MM) {
                transitionTo(NAV_DECIDE_TURN);
                break;
            }

            // Xác định đâu là "bên đang thoát ra" (`escaping_edge_mm`) và đâu là "bên đích đang trượt tới" (`target_edge_mm`):
            // - Nếu `strafe_dir > 0` (trượt sang PHẢI): đang tách khỏi mép TRÁI (`left_edge_mm`), tiến về phía mép PHẢI (`right_edge_mm`).
            // - Nếu `strafe_dir < 0` (trượt sang TRÁI): đang tách khỏi mép PHẢI (`right_edge_mm`), tiến về phía mép TRÁI (`left_edge_mm`).
            float escaping_edge_mm = (strafe_dir > 0) ? left_edge_mm  : right_edge_mm;
            float target_edge_mm   = (strafe_dir > 0) ? right_edge_mm : left_edge_mm;

            // Bảo vệ hông đối diện: nếu bên đích đang trượt tới chạm mức nguy hiểm (< 95 mm) -> ngừng trượt, quay về CRUISE để căn giữa!
            if (target_edge_mm < SIDE_BODY_CRITICAL_MM) {
                transitionTo(NAV_CRUISE_FORWARD);
                break;
            }

            // Điều kiện hoàn thành né hông có độ trễ (hysteresis + minimum hold time):
            // Phải giữ trượt tối thiểu 180 ms VÀ bên đang thoát đã rộng hơn ngưỡng an toàn + 80 mm độ trễ (170 + 80 = 250 mm)!
            if (elapsed_ms >= STRAFE_MIN_HOLD_MS &&
                escaping_edge_mm >= (SIDE_BODY_SAFE_MM + CLEAR_HYSTERESIS_MM)) {
                transitionTo(NAV_CRUISE_FORWARD);
                break;
            }

            // Giới hạn thời gian tối đa 1.4 giây: nếu trượt mãi vẫn dính tường dài dọc bên hông -> dừng lại xoay góc tránh hẳn!
            if (elapsed_ms >= STRAFE_MAX_DURATION_MS) {
                transitionTo(NAV_DECIDE_TURN);
                break;
            }

            // Chiến thuật vận tốc né hông 2 mức:
            if (escaping_edge_mm < SIDE_BODY_CRITICAL_MM) {
                // Nếu bên hông đang thoát CỰC SÁT (< 95 mm): dừng tiến (`vx = 0`), trượt ngang THUẦN TÚY 80 PWM + IMU giữ hướng để tách gấp khỏi tường!
                issueVelocity(0, strafe_dir * NAV_STRAFE_PWM, 0, true);
            } else {
                // Nếu hông ở mức gần vừa phải (95..250 mm): trượt CHÉO mượt (vừa tiến chậm 54 PWM vừa trượt ngang 85% * 80 = 68 PWM) + IMU giữ hướng!
                int diag_vy = static_cast<int>(strafe_dir * NAV_STRAFE_PWM * 0.85f);
                issueVelocity(NAV_SLOW_PWM, diag_vy, 0, true);
            }
            break;
        }

        // --------------------------------------------------------------------
        // TRẠNG THÁI 6: NAV_DECIDE_TURN (Dừng ổn định -> Quét 360° quyết định góc xoay IMU)
        // --------------------------------------------------------------------
        case NAV_DECIDE_TURN: {
            // Chờ dừng hẳn 120 ms (`NAV_SETTLE_PAUSE_MS`) để xe triệt tiêu quán tính, không rung lắc và cảm biến cập nhật ổn định
            if (elapsed_ms < NAV_SETTLE_PAUSE_MS) {
                break;
            }

            // Kiểm tra lại: nếu vật cản phía trước vừa di chuyển đi (hoặc sau khi xoay xong phía trước đã thoáng
            // >= 360 + 80 = 440 mm có hysteresis) và VFH không còn báo chặn -> xóa đếm xoay và chạy thẳng trở lại!
            if (!us_emerg && front_mm >= (D_STOP_MM + CLEAR_HYSTERESIS_MM) &&
                cmd.state != AVOID_DANGER_STOP) {
                consecutive_turns = 0;
                transitionTo(NAV_CRUISE_FORWARD);
                break;
            }

            // Nếu vẫn đang ở mức cực kỳ sát (< 300 mm hoặc siêu âm khẩn cấp) VÀ chưa lùi quá 2 lần liên tiếp ->
            // ưu tiên lùi lấy khoảng hở trước khi xoay (tránh xoay tại chỗ làm góc bánh xe quệt vào tường!)
            if ((us_emerg || front_mm < D_EMERGENCY_MM) && consecutive_backups < 2) {
                consecutive_backups++;
                transitionTo(NAV_EMERGENCY_BACKUP);
                break;
            }
            // Nếu không cần lùi khẩn cấp nữa thì reset bộ đếm lùi liên tiếp về 0
            consecutive_backups = 0;

            // Quét toàn vòng 360° trên mảng đã làm phồng để tìm lối thoát rộng & thoáng nhất (ngưỡng 360 + 140 = 500 mm)
            GapResult gap360 = findBest360Gap(D_STOP_MM + 140.0f);

            // Kiểm tra xe có đang bị "nhốt trong hộp / ngõ cụt" (`boxed_in`) hay không:
            // - Không có bất kỳ khe trống nào trên cả 360°, HOẶC
            // - Cả 2 bên hông đều sát tường VÀ khe trống duy nhất nằm tuốt phía sau lưng (|góc| > 135°)!
            bool boxed_in = !gap360.found ||
                            ((left_mm < D_SIDE_LEFT_SAFE_MM) && (right_mm < D_SIDE_RIGHT_SAFE_MM) &&
                             fabsf(gap360.target_deg) > 135.0f);

            // Nếu bị nhốt ngõ cụt HOẶC đã xoay liên tiếp >= 3 lần (`NAV_MAX_CONSECUTIVE_TURNS`) mà vẫn chưa đi thẳng được ->
            // leo thang sang chế độ thoát ngõ cụt `NAV_DEADEND_ESCAPE` (lùi dài + quay đầu U-turn)!
            if (boxed_in || (consecutive_turns >= NAV_MAX_CONSECUTIVE_TURNS)) {
                transitionTo(NAV_DEADEND_ESCAPE);
                break;
            }

            // Tính góc xoay mục tiêu `turn_deg` (quy ước IMU của Uno: DƯƠNG = xoay TRÁI CCW, ÂM = xoay PHẢI CW)
            float turn_deg = 0.0f;
            if (lidar_used && gap360.found && fabsf(gap360.target_deg) >= 25.0f) {
                // Có LiDAR và tìm được khe 360° rõ ràng (>= 25°):
                // ĐẢO DẤU (`-gap360.target_deg`) để chuyển từ góc LiDAR (+Phải) sang góc xoay IMU (+Trái CCW)!
                turn_deg = -gap360.target_deg;
                // Đảm bảo góc xoay tối thiểu là ±35° để xe thoát dứt khoát khỏi vùng chặn thay vì nhích quá ít
                if (fabsf(turn_deg) < 35.0f) {
                    turn_deg = (turn_deg >= 0.0f) ? 35.0f : -35.0f;
                }
                // Kẹp góc xoay trong [-170°, +170°] để tránh điểm kỳ dị wrap ±180° của bộ điều khiển góc
                turn_deg = constrain(turn_deg, -170.0f, 170.0f);
            } else {
                // Phương án dự phòng (khi chạy chế độ US-only không có LiDAR, hoặc LiDAR không chỉ ra góc rõ):
                // So sánh khoảng trống MÉP THÂN trái vs phải -> bên nào rộng hơn thì xoay về bên đó (+1 = trái, -1 = phải)
                int8_t dir = (left_edge_mm >= right_edge_mm) ? 1 : -1;
                // Bộ nhớ chống dao động xoay: nếu vừa xoay trong vòng 2.5 giây VÀ chênh lệch trái-phải < 10 cm (100 mm)
                // -> giữ nguyên chiều xoay cũ `last_turn_dir` để không xoay trái rồi lại xoay phải!
                if ((now_ms - last_turn_ms <= NAV_TURN_MEMORY_MS) &&
                    (fabsf(left_edge_mm - right_edge_mm) < 100.0f)) {
                    dir = last_turn_dir;
                }
                // Chọn biên độ góc xoay: nếu phía mở rộng >= 45 cm và trước mặt còn >= 14 cm thì xoay góc nhỏ 45°, ngược lại xoay 65°
                float open_mm = (dir > 0) ? left_edge_mm : right_edge_mm;
                float mag = (open_mm >= 450.0f && front_edge_mm >= 140.0f)
                                ? NAV_TURN_SMALL_DEG
                                : NAV_TURN_MEDIUM_DEG;
                turn_deg = static_cast<float>(dir) * mag;
            }

            // Lưu lại hướng xoay, mốc thời gian và tăng số lần xoay liên tiếp
            last_turn_dir = (turn_deg >= 0.0f) ? 1 : -1;
            last_turn_ms  = now_ms;
            consecutive_turns++;

            // Chuyển sang trạng thái chờ xoay `NAV_ROTATING` và gửi lệnh xoay vòng kín IMU sang Arduino Uno
            transitionTo(NAV_ROTATING);
            last_cmd_rot_deg = turn_deg;
            sendRotateCmd(turn_deg, NAV_ROTATE_PWM);
            last_cmd_sent_ms = now_ms;
            break;
        }

        // --------------------------------------------------------------------
        // TRẠNG THÁI 7: NAV_ROTATING (Chờ Arduino Uno xoay xong góc mục tiêu bằng IMU)
        // --------------------------------------------------------------------
        case NAV_ROTATING: {
            // Cách 1 (Chuẩn nhất): Kiểm tra cờ sự kiện `DONE,R` mà Arduino Uno gửi lên khi đã xoay tới góc đích
            bool done = consumeRotateDone();

            // Cách 2 (Dự phòng mất gói `DONE,R`): Nếu kết nối Uno vẫn sống, đã qua 450 ms ân hạn (`ROTATE_IDLE_GRACE_MS`)
            // và trạng thái Uno đã trở về `DRIVER_MODE_IDLE` -> coi như đã xoay xong!
            if (!done && drv.link_alive &&
                elapsed_ms >= ROTATE_IDLE_GRACE_MS &&
                drv.driver_mode == DRIVER_MODE_IDLE) {
                done = true;
            }

            // Cách 3 (Timeout an toàn chống kẹt vĩnh viễn):
            // - Nếu đường truyền Uno còn sống: chờ tối đa `NAV_ROTATE_WAIT_TIMEOUT_MS` (5000 ms).
            // - Nếu mất đường truyền phản hồi từ Uno: ước lượng thời gian xoay `1000 ms + |góc| * 16 ms` (tối đa 5000 ms).
            unsigned long fallback_ms = drv.link_alive
                ? NAV_ROTATE_WAIT_TIMEOUT_MS
                : min(NAV_ROTATE_WAIT_TIMEOUT_MS,
                      1000UL + static_cast<unsigned long>(fabsf(last_cmd_rot_deg) * 16.0f));
            // Nếu quá hạn timeout mà vẫn chưa xong -> cưỡng bức gửi STOP và kết thúc pha xoay
            if (!done && elapsed_ms >= fallback_ms) {
                sendStopCmd();
                done = true;
            }

            // Nếu vẫn đang trong quá trình xoay: cứ mỗi 300 ms gửi 1 nhịp tim (heartbeat) giữ kết nối Uno sống rồi thoát switch
            if (!done) {
                if (now_ms - last_cmd_sent_ms >= 300UL) {
                    sendHeartbeatCmd();
                    last_cmd_sent_ms = now_ms;
                }
                break;
            }

            // Đã xoay xong -> xóa sạch lịch sử lọc siêu âm cũ (vì xe đã nhìn sang hướng mới!) và quay lại
            // `NAV_DECIDE_TURN` để kiểm tra kỹ xem hướng mới đã thực sự thoáng chưa trước khi cho chạy thẳng!
            resetUltrasonicFilter();
            transitionTo(NAV_DECIDE_TURN);
            break;
        }

        // --------------------------------------------------------------------
        // TRẠNG THÁI 8: NAV_EMERGENCY_BACKUP (Phanh gấp & Lùi khẩn cấp có kiểm tra đuôi xe)
        // --------------------------------------------------------------------
        case NAV_EMERGENCY_BACKUP: {
            if (backup_phase == 0) {
                // Pha 0: Phanh đứng yên 100 ms để triệt tiêu đà tiến trước khi đảo chiều động cơ (bảo vệ hộp số & cầu H)
                if (elapsed_ms >= 100UL) {
                    // Kiểm tra an toàn phía sau bằng LiDAR: nếu đuôi xe có vật cản gần (< D_REAR_SAFE_MM = 260 mm)
                    // thì KHÔNG ĐƯỢC LÙI (tránh đâm lưng!) -> chuyển thẳng sang `NAV_DECIDE_TURN` để xoay tại chỗ!
                    if (lidar_used && rear_mm < D_REAR_SAFE_MM) {
                        transitionTo(NAV_DECIDE_TURN);
                        break;
                    }
                    // Phía sau an toàn -> sang Pha 1: bắt đầu lùi có kiểm soát (-68 PWM) và bật IMU giữ thẳng đuôi xe
                    backup_phase   = 1;
                    state_enter_ms = now_ms;
                    issueVelocity(-NAV_REVERSE_PWM, 0, 0, true);
                }
            } else {
                // Pha 1: Đang lùi — dừng ngay nếu (1) phía sau xuất hiện vật cản < 260 mm, HOẶC (2) đã lùi đủ 450 ms (`NAV_EMERGENCY_BACKUP_MS`)
                if ((lidar_used && rear_mm < D_REAR_SAFE_MM) ||
                    (elapsed_ms >= NAV_EMERGENCY_BACKUP_MS)) {
                    // Chuyển sang `NAV_DECIDE_TURN` (sẽ tự phanh dừng ổn định 120 ms rồi chọn góc xoay thoát)
                    transitionTo(NAV_DECIDE_TURN);
                } else {
                    // Tiếp tục duy trì lệnh lùi thẳng giữ hướng IMU (keep-alive mỗi 100 ms)
                    issueVelocity(-NAV_REVERSE_PWM, 0, 0, true);
                }
            }
            break;
        }

        // --------------------------------------------------------------------
        // TRẠNG THÁI 9: NAV_DEADEND_ESCAPE (Thoát ngõ cụt 3 pha: Phanh -> Lùi dài -> Quay đầu U-turn)
        // --------------------------------------------------------------------
        case NAV_DEADEND_ESCAPE: {
            if (backup_phase == 0) {
                // Pha 0: Phanh đứng ổn định 120 ms
                if (elapsed_ms >= 120UL) {
                    if (lidar_used && rear_mm < D_REAR_SAFE_MM) {
                        // Phía sau bị chặn sát -> bỏ qua Pha 1 (không lùi), nhảy thẳng sang Pha 2 để quay đầu tại chỗ!
                        backup_phase   = 2;
                        state_enter_ms = now_ms;
                    } else {
                        // Phía sau thoáng -> vào Pha 1: lùi dài ra khỏi ngõ cụt để có không gian quay đầu rộng rãi
                        backup_phase   = 1;
                        state_enter_ms = now_ms;
                        issueVelocity(-NAV_REVERSE_PWM, 0, 0, true);
                    }
                }
            } else if (backup_phase == 1) {
                // Pha 1: Đang lùi thoát ngõ cụt tối đa 650 ms (`NAV_DEADEND_BACKUP_MS`), dừng ngay nếu sau đuôi có vật < 260 mm
                if ((lidar_used && rear_mm < D_REAR_SAFE_MM) ||
                    (elapsed_ms >= NAV_DEADEND_BACKUP_MS)) {
                    // Phanh dừng hẳn rồi chuyển sang Pha 2 chờ ổn định trước khi quay đầu
                    sendStopCmd();
                    backup_phase   = 2;
                    state_enter_ms = now_ms;
                } else {
                    issueVelocity(-NAV_REVERSE_PWM, 0, 0, true);
                }
            } else {
                // Pha 2: Chờ ổn định 120 ms sau khi dừng lùi rồi chọn góc quay đầu lớn thoát hẳn ngõ cụt
                if (elapsed_ms >= NAV_SETTLE_PAUSE_MS) {
                    // Tìm khe trống 360° tốt nhất với ngưỡng hơi nới lỏng (360 + 120 = 480 mm)
                    GapResult gap360 = findBest360Gap(D_STOP_MM + 120.0f);
                    float turn_deg;
                    if (lidar_used && gap360.found && fabsf(gap360.target_deg) >= 60.0f) {
                        // Nếu LiDAR tìm thấy lối thoát lệch >= 60° (bên hông hoặc sau lưng) -> xoay thẳng về hướng đó (đảo dấu sang quy ước IMU)
                        turn_deg = -gap360.target_deg;
                    } else {
                        // Dự phòng (US-only hoặc không thấy khe rõ): quay đầu U-turn 160° (`NAV_TURN_UTURN_DEG`) về phía bên hông rộng hơn
                        int8_t dir = (left_edge_mm >= right_edge_mm) ? 1 : -1;
                        turn_deg   = static_cast<float>(dir) * NAV_TURN_UTURN_DEG;
                    }

                    // Lưu hướng quay đầu, cập nhật mốc thời gian và reset bộ đếm `consecutive_turns = 0` cho hành trình mới
                    last_turn_dir     = (turn_deg >= 0.0f) ? 1 : -1;
                    last_turn_ms      = now_ms;
                    consecutive_turns = 0;

                    // Chuyển sang `NAV_ROTATING` và gửi lệnh quay đầu vòng kín IMU sang Arduino Uno
                    transitionTo(NAV_ROTATING);
                    last_cmd_rot_deg = turn_deg;
                    sendRotateCmd(turn_deg, NAV_ROTATE_PWM);
                    last_cmd_sent_ms = now_ms;
                }
            }
            break;
        }
    }

    // Đóng gói toàn bộ dữ liệu chẩn đoán vào `NavDebugSnapshot`:
    // Chú ý các khoảng cách `eff_*_cm` là khoảng trống THỰC tính từ MÉP THÂN XE (đổi mm -> cm bằng `* 0.1f`)
    // để người vận hành nhìn log trên bàn/sàn dễ hình dung ngay xe còn cách vật bao nhiêu cm!
    // Report true clearance from each chassis edge (cm) for intuitive bench/floor reading
    NavDebugSnapshot snap;
    snap.state             = nav_state;
    snap.avoid_state       = cmd.state;
    snap.eff_left_cm       = left_edge_mm  * 0.1f;
    snap.eff_center_cm     = front_edge_mm * 0.1f;
    snap.eff_right_cm      = right_edge_mm * 0.1f;
    snap.eff_rear_cm       = rear_edge_mm  * 0.1f;
    snap.us_left_cm        = input.us.left_cm;
    snap.us_center_cm      = input.us.center_cm;
    snap.us_right_cm       = input.us.right_cm;
    // Khoảng cách riêng của LiDAR phía trước (trừ 160 mm đầu xe, chặn >= 0 rồi đổi sang cm)
    snap.lidar_front_cm    = fmaxf(0.0f, lidar_front_mm - LIDAR_TO_FRONT_MM) * 0.1f;
    snap.target_gap_deg    = cmd.target_deg;
    snap.cmd_vx            = last_cmd_vx;
    snap.cmd_vy            = last_cmd_vy;
    snap.cmd_omega         = last_cmd_omega;
    snap.cmd_rot_deg       = last_cmd_rot_deg;
    snap.consecutive_turns = consecutive_turns;
    snap.lidar_used        = lidar_used;
    snap.us_emergency      = us_emerg;
    // Đánh dấu `state_changed = true` nếu trạng thái vừa đổi so với chu kỳ trước, sau đó lưu lại `prev_reported`
    snap.state_changed     = (nav_state != prev_reported);
    prev_reported          = nav_state;
    return snap;
}

/*
 * Hàm navStateToString: Ánh xạ từng giá trị enum `NavState` thành chuỗi tên ngắn gọn (tối đa 9 ký tự)
 * để `telemetryTask` in thẳng hàng đẹp mắt trong cột `[%-9s]` trên Serial Monitor.
 * Kiểu trả về `const char*`: con trỏ trỏ tới chuỗi hằng nằm sẵn trong bộ nhớ Flash (không tốn RAM động).
 */
const char* navStateToString(NavState state) {
    switch (state) {
        case NAV_PAUSED:            return "PAUSED";
        case NAV_WAIT_DRIVER:       return "WAIT_DRV";
        case NAV_CRUISE_FORWARD:    return "CRUISE";
        case NAV_AVOID_SMOOTH:      return "VFH_AVOID";
        case NAV_SIDE_STRAFE_NUDGE: return "STRAFE";
        case NAV_DECIDE_TURN:       return "DECIDE";
        case NAV_ROTATING:          return "ROTATING";
        case NAV_EMERGENCY_BACKUP:  return "EMERG_BKP";
        case NAV_DEADEND_ESCAPE:    return "DEADEND";
        default:                    return "UNKNOWN";
    }
}
