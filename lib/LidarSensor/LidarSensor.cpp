/*
 * ============================================================================
 * TỔNG QUAN FILE: LidarSensor.cpp (Driver giải mã luồng nhị phân RPLiDAR C1)
 * ============================================================================
 * Vai trò trên bộ não ESP32-C6 (Brain):
 *   - Hiện thực đầy đủ giao thức nhị phân tốc độ cao (460800 bps) của SLAMTEC RPLiDAR C1:
 *       1) Máy trạng thái khởi động & tự khôi phục (FSM):
 *          STOP (0xA5 0x25) -> GET_HEALTH (0xA5 0x52) -> [RESET 0xA5 0x40 nếu Protection Stop]
 *          -> SCAN (0xA5 0x20) -> Chờ bộ mô tả 7 byte -> STREAMING liên tục.
 *       2) Giải mã từng gói đo 5 byte chuẩn RPLiDAR (Standard Scan):
 *          - Kiểm tra 3 bit đồng bộ S, !S (phải trái ngược nhau) và C (phải bằng 1).
 *          - Nếu sai khung -> trượt cửa sổ sang trái 1 byte để tự tái đồng bộ (byte-by-byte resync).
 *          - Trích xuất chất lượng phản xạ (quality), góc dấu phẩy tĩnh q6 (chia 64 ra độ),
 *            khoảng cách dấu phẩy tĩnh q2 (chia 4 ra mm), rồi xoay về hệ tọa độ robot [-180°, +180°).
 *       3) Gom thành 72 sector (5°/sector) với thuật toán GIỮ VẬT THỂ MẢNH + CHỐNG NHIỄU BỤI:
 *          - Sector có >= 2 tia: lấy khoảng cách nhỏ THỨ HAI (min2) để loại nhiễu bụi đơn điểm.
 *          - Sector chỉ có 1 tia (chân ghế đen/inox mảnh ở xa): giữ lại (min1) NẾU được xác nhận
 *            bởi sector hàng xóm (±1 sector cùng khoảng cách) HOẶC lưu lịch sử thời gian từ vòng
 *            quét trước đó (temporal persistence trong vòng ±1 sector).
 *       4) Watchdog giám sát luồng: cho phép 3.5 giây lúc đầu quay lấy đà, sau đó nếu quá 1000 ms
 *          không có gói hợp lệ -> tự động kích hoạt recovery khởi động lại toàn bộ quy trình.
 *       5) Bảo vệ dữ liệu đa luồng FreeRTOS (lidarTask <-> controlTask) bằng spinlock portMUX_TYPE
 *          và kỹ thuật bộ đệm kép (double buffering) trên stack để thời gian giữ khóa cực ngắn.
 * ============================================================================
 */

// Nạp file header khai báo giao diện driver LiDAR.
#include "LidarSensor.h"
// Nạp thư viện toán học chuẩn C cho hàm fabsf() (trị tuyệt đối số thực float).
#include <math.h>
// Nạp thư viện bộ nhớ chuẩn C cho hàm memcpy() (sao chép khối byte nhanh) và memset() (điền giá trị byte).
#include <string.h>

// ============================================================================
// SLAMTEC RPLIDAR C1 PROTOCOL CONSTANTS (Protocol Rev 2.8 / Datasheet Rev 1.2)
// ============================================================================
// Các hằng số giao thức nhị phân theo tài liệu chính thức của SLAMTEC RPLiDAR C1:
// Mỗi lệnh gửi từ ESP32 -> LiDAR đều gồm 2 byte: [0xA5, mã_lệnh].
// "static constexpr uint8_t" tạo hằng số 1 byte tại thời điểm biên dịch, phạm vi nội bộ file này.
static constexpr uint8_t CMD_SYNC_BYTE      = 0xA5; // Byte đồng bộ mở đầu bắt buộc của mọi lệnh RPLiDAR
static constexpr uint8_t CMD_STOP           = 0x25; // Lệnh STOP (0xA5 0x25): dừng quét laser và ngừng quay mô-tơ
static constexpr uint8_t CMD_RESET          = 0x40; // Lệnh RESET (0xA5 0x40): khởi động lại vi điều khiển bên trong LiDAR
static constexpr uint8_t CMD_SCAN           = 0x20; // Lệnh SCAN (0xA5 0x20): bắt đầu quay và phát luồng 5 byte/điểm chuẩn
static constexpr uint8_t CMD_GET_HEALTH     = 0x52; // Lệnh GET_HEALTH (0xA5 0x52): hỏi mã tình trạng sức khỏe phần cứng

// Bộ mô tả phản hồi 7 byte (Response Descriptor) mà RPLiDAR C1 trả về trước phần dữ liệu thực:
//   - Byte 0..1: 0xA5 0x5A (cờ đồng bộ phản hồi)
//   - Byte 2..5: độ dài gói dữ liệu + chế độ gửi (Single Response = 0x00 cho HEALTH 3 byte; Multiple = 0x40 cho SCAN 5 byte/gói)
//   - Byte 6   : kiểu dữ liệu (0x06 = Health, 0x81 = Scan Measurement)
static constexpr uint8_t HEALTH_DESC[7]     = {0xA5, 0x5A, 0x03, 0x00, 0x00, 0x00, 0x06};
static constexpr uint8_t SCAN_DESC[7]       = {0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81};

// Thời gian chờ tối đa (3500 ms = 3.5 giây) cho gói đo đầu tiên xuất hiện sau lệnh SCAN (đủ để mô-tơ LiDAR tăng tốc từ 0 lên 10 Hz).
static constexpr unsigned long SPINUP_FIRST_PKT_TIMEOUT_MS = 3500UL;
// Thời gian nghỉ lùi (backoff = 500 ms) sau mỗi lần lỗi trước khi bắt đầu lại chuỗi kết nối, tránh spam UART liên tục.
static constexpr unsigned long RETRY_BACKOFF_MS            = 500UL;
// Kích thước mỗi đợt đọc theo khối từ FIFO UART0 (128 byte/lần) giúp giảm số lần gọi hàm Serial0.read() từng byte.
static constexpr size_t        UART_READ_CHUNK_SIZE        = 128;

// ============================================================================
// INTERNAL PROTOCOL FSM & DOUBLE-BUFFER STORAGE (STATIC, ZERO HEAP ALLOC)
// ============================================================================
// Máy trạng thái giao thức nội bộ (FSM = Finite State Machine) và toàn bộ vùng nhớ bộ đệm kép
// được cấp phát TĨNH hoàn toàn (không dùng new/malloc -> không bao giờ bị phân mảnh RAM heap).

/*
 * Kiểu liệt kê nội bộ: InternalFsmState
 * - TẠI SAO CẦN: Quy trình bắt tay RPLiDAR C1 có nhiều bước chờ bất đồng bộ (chờ STOP, chờ descriptor HEALTH,
 *   chờ 3 byte body HEALTH, chờ RESET 600 ms, chờ descriptor SCAN...). Dùng máy trạng thái giúp pollLidarSensor()
 *   KHÔNG BAO GIỜ phải gọi delay() dài làm treo task.
 * - HOẠT ĐỘNG: Mỗi lần pollLidarSensor() chạy sẽ nhảy vào đúng nhánh switch(fsm_state), làm phần việc tức thì rồi trả về ngay.
 */
enum InternalFsmState : uint8_t {
    FSM_STOP_SEND = 0,     // Gửi lệnh STOP (0xA5 0x25) để ngắt mọi luồng quét cũ còn dang dở
    FSM_STOP_WAIT,         // Chờ đủ LIDAR_STOP_WAIT_MS sambil xả sạch các byte sót lại trên đường dây
    FSM_HEALTH_SEND,       // Gửi lệnh GET_HEALTH (0xA5 0x52)
    FSM_HEALTH_WAIT_DESC,  // Đọc UART chờ khớp đủ 7 byte bộ mô tả HEALTH_DESC
    FSM_HEALTH_WAIT_BODY,  // Đọc đúng 3 byte nội dung sức khỏe [status, err_low, err_high]
    FSM_RESET_SEND,        // Gửi lệnh RESET (0xA5 0x40) khi LiDAR lỗi hoặc bị Protection Stop
    FSM_RESET_WAIT,        // Chờ đủ LIDAR_RESET_WAIT_MS (~600 ms) cho LiDAR khởi động lại xong
    FSM_SCAN_SEND,         // Gửi lệnh SCAN (0xA5 0x20) bắt đầu quét 360°
    FSM_SCAN_WAIT_DESC,    // Đọc UART chờ khớp đủ 7 byte bộ mô tả SCAN_DESC
    FSM_STREAMING,         // Đang nhận và giải mã liên tục luồng gói đo 5 byte (trạng thái làm việc chính)
    FSM_BACKOFF_WAIT,      // Nghỉ chờ 500 ms sau lỗi rồi tự quay lại FSM_STOP_SEND để khôi phục
    FSM_STOPPED            // Đã dừng theo lệnh stopLidarSensor(), nằm chờ startLidarSensor()
};

// Trạng thái hiện tại của máy trạng thái giao thức nội bộ.
static InternalFsmState fsm_state            = FSM_STOP_SEND;
// Mốc thời gian millis() lúc vừa bước vào trạng thái hiện tại (dùng để đo thời gian chờ / timeout từng bước).
static unsigned long    fsm_ts_ms            = 0;
// Cờ nhớ đã thử gửi lệnh RESET một lần hay chưa trong đợt khởi động này (tránh lặp RESET vô hạn mà không qua backoff).
static bool             reset_attempted      = false;
// Cờ yêu cầu dừng/khởi động lại từ các task bên ngoài (được đọc và xóa an toàn dưới spinlock bên trong pollLidarSensor()).
static bool             stop_requested       = false;
static bool             start_requested      = false;

// Descriptor / health parsing state
// Biến phục vụ giải mã bộ mô tả 7 byte và thân gói sức khỏe 3 byte:
// Chỉ số byte tiếp theo cần khớp trong chuỗi 7 byte descriptor (chạy từ 0 đến 6).
static uint8_t          desc_match_idx       = 0;
// Mảng 3 byte chứa nội dung phản hồi của lệnh GET_HEALTH: [0]=status, [1]=err_code byte thấp, [2]=err_code byte cao.
static uint8_t          health_body[3]       = {0, 0, 0};
// Đếm số byte đã nhận được cho health_body (0..3).
static uint8_t          health_body_idx      = 0;

// 5-byte SCAN measurement packet sliding buffer (for byte-by-byte resync)
// Bộ đệm cửa sổ trượt 5 byte cho gói đo SCAN chuẩn RPLiDAR (hỗ trợ dịch từng byte để tái đồng bộ khi bị nhiễu đường truyền):
static uint8_t          pkt_buf[5]           = {0, 0, 0, 0, 0};
// Số byte hiện có trong pkt_buf (0..5); khi đạt 5 sẽ kiểm tra bit S/!S/C.
static uint8_t          pkt_len              = 0;
// Cờ đánh dấu đã nhận được ít nhất 1 gói hợp lệ kể từ lúc gửi lệnh SCAN (để chuyển timeout từ 3500 ms sang 1000 ms).
static bool             first_packet_seen    = false;
// Mốc thời gian millis() của gói đo 5 byte hợp lệ gần nhất (đầu vào cho watchdog phát hiện LiDAR treo).
static unsigned long    last_valid_pkt_ms    = 0;

// Working (back) sector buffer: tracks 2 smallest distances per sector to
// filter isolated single-point dust/specular noise while preserving thin chair legs
// via cross-sector neighbor agreement and 2-revolution temporal persistence.
// Bộ đệm làm việc (back buffer — chỉ duy nhất lidarTask ghi vào nên không cần khóa spinlock khi tích lũy từng điểm):
// Lưu 2 khoảng cách NHỎ NHẤT (work_min1_mm <= work_min2_mm) và số lần tia laser trúng (work_hits) trong mỗi sector 5°,
// kèm lịch sử của vòng quét liền trước (prev_min1_mm, prev_hits) để vừa lọc nhiễu bụi 1 điểm vừa giữ được chân ghế mảnh!
static float            work_min1_mm[LIDAR_NUM_SECTORS]; // Khoảng cách nhỏ nhất trong mỗi sector của vòng đang quét
static float            work_min2_mm[LIDAR_NUM_SECTORS]; // Khoảng cách nhỏ thứ nhì trong mỗi sector của vòng đang quét
static uint8_t          work_hits[LIDAR_NUM_SECTORS];    // Số điểm hợp lệ rơi vào mỗi sector (tối đa 255)
static float            prev_min1_mm[LIDAR_NUM_SECTORS]; // Lưu work_min1_mm của vòng quét 360° ngay trước đó (lịch sử thời gian)
static uint8_t          prev_hits[LIDAR_NUM_SECTORS];    // Lưu work_hits của vòng quét 360° ngay trước đó
static bool             has_prev_scan        = false;    // true nếu đã có dữ liệu vòng quét trước hợp lệ để so sánh thời gian
static uint16_t         work_valid_points    = 0;        // Tổng số điểm hợp lệ đã tích lũy trong vòng đang quét
static uint16_t         work_raw_points      = 0;        // Tổng số gói đúng checksum trong vòng đang quét
static bool             work_scan_active     = false;    // true khi đã gặp mốc bắt đầu vòng mới (start_flag S==1), tránh xuất nửa vòng
static unsigned long    work_scan_start_ms   = 0;        // Thời điểm millis() bắt đầu vòng quét hiện tại (để tính tần số quay Hz)

// Published (front) snapshot protected by lightweight FreeRTOS spinlock
// Bộ đệm xuất bản (front buffer) và thông số chẩn đoán chia sẻ giữa các task FreeRTOS,
// được bảo vệ bởi spinlock siêu nhẹ lidar_mux (khởi tạo ở trạng thái mở khóa).
static LidarPolarScan   published_scan;
static LidarDiagnostics diag;
static portMUX_TYPE     lidar_mux            = portMUX_INITIALIZER_UNLOCKED;

/*
 * Hàm nội bộ: sendCommand(uint8_t cmd)
 * - TẠI SAO CẦN: Đóng gói đúng định dạng khung lệnh 2 byte [0xA5, cmd] của RPLiDAR và đảm bảo
 *   dữ liệu đã thực sự được đẩy hết ra dây TX trước khi chuyển sang bước chờ phản hồi.
 * - HOẠT ĐỘNG: Ghi mảng 2 byte ra Serial0 rồi gọi Serial0.flush() chờ bộ đệm truyền TX cạn hẳn.
 */
static void sendCommand(uint8_t cmd) {
    // Tạo khung 2 byte gồm byte đồng bộ 0xA5 và mã lệnh (STOP/RESET/SCAN/GET_HEALTH).
    uint8_t frame[2] = {CMD_SYNC_BYTE, cmd};
    // Ghi nguyên mảng nhị phân 2 byte ra cổng UART0 (sizeof(frame) == 2).
    Serial0.write(frame, sizeof(frame));
    // Chờ phần cứng UART0 phát xong 2 byte này ra chân TX (ở 460800 bps chỉ mất ~43 micro-giây).
    Serial0.flush();
}

/*
 * Hàm nội bộ: drainRxBuffer()
 * - TẠI SAO CẦN: Xả sạch mọi byte cũ/nhiễu còn nằm trong bộ đệm nhận 4096 byte của UART0 trước khi gửi lệnh mới
 *   (nếu không xả, hàm chờ descriptor có thể đọc nhầm byte cũ của luồng SCAN trước đó).
 * - HOẠT ĐỘNG: Đọc từng khối tối đa 64 byte vào mảng tạm tmp rồi bỏ đi cho đến khi Serial0.available() == 0.
 */
static void drainRxBuffer() {
    uint8_t tmp[64];
    while (Serial0.available() > 0) {
        size_t avail = static_cast<size_t>(Serial0.available());
        // Lấy số nhỏ hơn giữa số byte sẵn có (avail) và kích thước mảng tạm (64 byte) để không tràn mảng.
        size_t n = (avail < sizeof(tmp)) ? avail : sizeof(tmp);
        Serial0.readBytes(tmp, n);
    }
}

/*
 * Hàm nội bộ: resetWorkBuffer(unsigned long now_ms)
 * - TẠI SAO CẦN: Làm sạch toàn bộ bộ đệm sau (back buffer) mỗi khi bắt đầu tích lũy một vòng quét 360° mới.
 * - HOẠT ĐỘNG: Đặt toàn bộ 72 sector về khoảng cách tối đa LIDAR_MAX_AVOID_MM (coi như trống), số hit = 0,
 *   xóa các bộ đếm điểm và ghi nhận thời điểm bắt đầu vòng quét work_scan_start_ms = now_ms.
 */
static void resetWorkBuffer(unsigned long now_ms) {
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        work_min1_mm[i] = LIDAR_MAX_AVOID_MM;
        work_min2_mm[i] = LIDAR_MAX_AVOID_MM;
        work_hits[i]    = 0;
    }
    work_valid_points  = 0;
    work_raw_points    = 0;
    work_scan_start_ms = now_ms;
}

/*
 * Hàm nội bộ: clearPublishedScan()
 * - TẠI SAO CẦN: Xóa trắng bản đồ xuất bản (front buffer) khi khởi tạo hoặc khi dừng LiDAR,
 *   đảm bảo bộ tránh vật cản không dùng nhầm bản đồ cũ đã lỗi thời.
 * - HOẠT ĐỘNG: Khóa spinlock lidar_mux, điền LIDAR_MAX_AVOID_MM vào 72 sector, đặt is_valid = false rồi mở khóa.
 */
static void clearPublishedScan() {
    // Vào vùng găng để không xung đột với controlTask đang gọi getLidarScanSnapshot().
    portENTER_CRITICAL(&lidar_mux);
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        published_scan.sector_mm[i] = LIDAR_MAX_AVOID_MM;
    }
    published_scan.valid_points = 0;
    published_scan.raw_points   = 0;
    published_scan.scan_hz      = 0.0f;
    published_scan.last_scan_ms = 0;
    published_scan.is_valid     = false;
    // Thoát vùng găng.
    portEXIT_CRITICAL(&lidar_mux);
}

/*
 * Hàm nội bộ: setDriverState(LidarDriverState st)
 * - TẠI SAO CẦN: Cập nhật trường diag.state an toàn đa luồng (dưới spinlock) mỗi khi FSM đổi pha.
 * - HOẠT ĐỘNG: Khóa lidar_mux, gán diag.state = st, nhả lidar_mux.
 */
static void setDriverState(LidarDriverState st) {
    portENTER_CRITICAL(&lidar_mux);
    diag.state = st;
    portEXIT_CRITICAL(&lidar_mux);
}

/*
 * Hàm nội bộ: commitCompletedScan(unsigned long now_ms)
 * - TẠI SAO CẦN: Khi vòng quét 360° vừa khép kín (gặp gói mới có cờ start_flag == 1), hàm này chạy thuật toán
 *   lọc nhiễu thông minh cho cả 72 sector (chống nhiễu bụi 1 điểm nhưng vẫn giữ lại chân ghế mảnh!) và xuất bản
 *   kết quả từ bộ đệm sau sang bộ đệm trước (published_scan) trong thời gian khóa spinlock cực ngắn.
 * - HOẠT ĐỘNG:
 *     1) Kiểm tra vòng quét đủ số điểm tối thiểu (tránh xuất vòng lỗi bị đứt giữa chừng).
 *     2) Tính tần số quay thực tế scan_hz = 1000 / dt_ms.
 *     3) Tính toàn bộ mảng 72 sector vào mảng tạm next_sectors trên stack (NGOÀI spinlock):
 *          - Nếu sector có >= 2 tia (work_hits >= 2): chọn min2 (nhỏ thứ nhì) -> loại nhiễu bụi đơn điểm.
 *          - Nếu sector có đúng 1 tia (work_hits == 1): kiểm tra xem có phải vật mảnh thật (như chân ghế 2-3 cm)
 *            không bằng 2 tiêu chí độc lập:
 *              (a) Xác nhận ngang (cross_confirmed): sector kề trái hoặc phải cũng có tia ở khoảng cách tương tự (±LIDAR_THIN_OBJ_TOL_MM).
 *              (b) Xác nhận thời gian (temporal_confirmed): vòng quét trước (100 ms trước) cũng thấy vật ở cùng sector hoặc ±1 sector kề.
 *            Nếu thỏa (a) hoặc (b) -> giữ nguyên khoảng cách d; ngược lại coi là bụi bay qua -> bỏ (LIDAR_MAX_AVOID_MM).
 *          - Nếu sector có 0 tia: gán LIDAR_MAX_AVOID_MM (đường trống).
 *     4) Lưu work_min1_mm/work_hits vào prev_min1_mm/prev_hits cho vòng quét kế tiếp.
 *     5) Khóa spinlock lidar_mux, memcpy 288 byte vào published_scan và cập nhật diag rồi mở khóa ngay!
 */
static void commitCompletedScan(unsigned long now_ms) {
    // Nếu chưa có vòng quét đang hoạt động hoặc số gói thô quá ít (< LIDAR_MIN_POINTS_PER_SCAN) -> bỏ qua, không xuất bản vòng lỗi.
    if (!work_scan_active || work_raw_points < LIDAR_MIN_POINTS_PER_SCAN) {
        return;
    }

    // Tính tần số quay (Hz) của đầu LiDAR dựa trên thời gian hoàn thành 1 vòng (dt_ms).
    float hz = 0.0f;
    unsigned long dt_ms = now_ms - work_scan_start_ms;
    // Chỉ chấp nhận chu kỳ quay hợp lý từ 40 ms (25 Hz) đến 500 ms (2 Hz) để tránh chia cho 0 hoặc giá trị rác.
    if (dt_ms >= 40UL && dt_ms <= 500UL) {
        hz = 1000.0f / static_cast<float>(dt_ms);
    }

    // Build next front buffer on stack (72 floats = 288 bytes) to keep critical section minimal
    // Tính toán trước toàn bộ 72 phần tử vào mảng cục bộ trên stack (288 byte) NGOÀI vùng găng spinlock,
    // nhờ đó lát nữa chỉ cần khóa spinlock đúng vài micro-giây để memcpy!
    float next_sectors[LIDAR_NUM_SECTORS];
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        if (work_hits[i] >= 2) {
            // Multiple hits in sector: pick 2nd smallest distance to reject single-point dust spikes
            // Có từ 2 tia trở lên rơi vào sector i: lấy khoảng cách nhỏ THỨ HAI (work_min2_mm[i]).
            // Lý do: Nếu 1 hạt bụi bay ngang gây ra 1 tia giả rất gần (min1), thì tia thật của tường/vật cản (min2) vẫn được chọn đúng!
            next_sectors[i] = work_min2_mm[i];
        } else if (work_hits[i] == 1) {
            // Thin obstacle (e.g., 2-3 cm chair leg at 0.7-1.2 m) can yield only 1 ray per sector.
            // Confirm it is real (not transient dust) via either:
            //   (a) Cross-sector neighbor agreement (leg straddles a 5-deg boundary), OR
            //   (b) Temporal persistence in the previous 360-deg revolution (+/-1 sector).
            // Trường hợp đặc biệt (rất quan trọng trong nhà): vật cản mảnh như chân ghế đen/inox (2-3 cm ở khoảng cách 0.7-1.2 m)
            // có bề rộng góc < 5° nên thường chỉ phản xạ đúng 1 tia laser vào sector i.
            // Ta xác nhận đó là vật thật (không phải bụi bay thoáng qua) bằng một trong hai điều kiện:
            //   (a) Cross-sector: chân ghế nằm vắt qua ranh giới 5° nên sector kề trái hoặc phải cũng bắt được tia ở cự ly tương đương.
            //   (b) Temporal persistence: ở vòng quét trước (cách 100 ms), vật này cũng xuất hiện trong vùng [i-1, i, i+1].
            float d = work_min1_mm[i];
            // Tính chỉ số sector kề trái và kề phải theo vòng tròn 360° (dùng phép chia lấy dư % để 0 nối vòng sang 71 và ngược lại):
            // Cộng thêm LIDAR_NUM_SECTORS trước khi trừ 1 để tránh số âm khi i == 0 (vì (-1) % 72 trong C++ là -1 chứ không phải 71!).
            int left_i  = (i + LIDAR_NUM_SECTORS - 1) % LIDAR_NUM_SECTORS;
            int right_i = (i + 1) % LIDAR_NUM_SECTORS;

            // (a) Kiểm tra đồng thuận với sector hàng xóm trái/phải trong vòng quét hiện tại:
            // fabsf(a - b) là trị tuyệt đối sai lệch khoảng cách (mm); nếu <= LIDAR_THIN_OBJ_TOL_MM nghĩa là cùng thuộc một vật cản.
            bool cross_confirmed =
                (work_hits[left_i]  >= 1 && fabsf(work_min1_mm[left_i]  - d) <= LIDAR_THIN_OBJ_TOL_MM) ||
                (work_hits[right_i] >= 1 && fabsf(work_min1_mm[right_i] - d) <= LIDAR_THIN_OBJ_TOL_MM);

            // (b) Kiểm tra bền vững theo thời gian dựa trên dữ liệu đã lưu từ vòng quét liền trước (nếu đã có vòng trước):
            // Cho phép sai lệch ±1 sector để chịu được việc robot đang di chuyển hoặc đầu quay lệch pha nhẹ giữa 2 vòng.
            bool temporal_confirmed = false;
            if (has_prev_scan) {
                temporal_confirmed =
                    (prev_hits[i]       >= 1 && fabsf(prev_min1_mm[i]       - d) <= LIDAR_THIN_OBJ_TOL_MM) ||
                    (prev_hits[left_i]  >= 1 && fabsf(prev_min1_mm[left_i]  - d) <= LIDAR_THIN_OBJ_TOL_MM) ||
                    (prev_hits[right_i] >= 1 && fabsf(prev_min1_mm[right_i] - d) <= LIDAR_THIN_OBJ_TOL_MM);
            }

            // Nếu được xác nhận bởi (a) HOẶC (b) -> giữ lại khoảng cách d của chân ghế; ngược lại loại bỏ như bụi (LIDAR_MAX_AVOID_MM).
            next_sectors[i] = (cross_confirmed || temporal_confirmed) ? d : LIDAR_MAX_AVOID_MM;
        } else {
            // Không có tia hợp lệ nào rơi vào sector i (vật cản ngoài tầm > 4 m hoặc không gian mở).
            next_sectors[i] = LIDAR_MAX_AVOID_MM;
        }
    }

    // Save current raw min1/hits for temporal persistence check on the next revolution
    // Sao chép nhanh (memcpy) mảng work_min1_mm và work_hits hiện tại sang mảng lịch sử prev_* để vòng quét kế tiếp sử dụng.
    memcpy(prev_min1_mm, work_min1_mm, sizeof(prev_min1_mm));
    memcpy(prev_hits,    work_hits,    sizeof(prev_hits));
    // Đánh dấu đã có dữ liệu vòng quét trước hợp lệ.
    has_prev_scan = true;

    // Vào vùng găng spinlock ngắn gọn để xuất bản toàn bộ vòng quét mới sang front buffer (published_scan) và cập nhật diag.
    portENTER_CRITICAL(&lidar_mux);
    // Sao chép toàn bộ 72 giá trị float (288 byte) từ stack vào published_scan.sector_mm.
    memcpy(published_scan.sector_mm, next_sectors, sizeof(next_sectors));
    published_scan.valid_points = work_valid_points;
    published_scan.raw_points   = work_raw_points;
    if (hz > 0.0f) {
        published_scan.scan_hz = hz;
        diag.scan_hz           = hz;
    }
    published_scan.last_scan_ms = now_ms;
    published_scan.is_valid     = true;

    // Tăng bộ đếm tổng số vòng quét thành công và xác nhận trạng thái driver đang STREAMING ổn định.
    diag.scan_count++;
    diag.last_valid_points = work_valid_points;
    diag.state             = LIDAR_STATE_STREAMING;
    // Nhả spinlock ngay lập tức.
    portEXIT_CRITICAL(&lidar_mux);
}

/*
 * Hàm nội bộ: processValidMeasurement(const uint8_t p[5], unsigned long now_ms)
 * - TẠI SAO CẦN: Giải mã 1 gói dữ liệu đo 5 byte chuẩn RPLiDAR đã qua kiểm tra bit S/!S/C thành (góc, khoảng cách)
 *   trong hệ tọa độ robot và cập nhật vào bộ đệm sau (work_min1_mm, work_min2_mm, work_hits).
 * - ĐỊNH DẠNG GÓI 5 BYTE CHUẨN RPLiDAR C1 (Little-Endian):
 *     + p[0]: [quality (6 bit cao: bit 7..2)] [~S (bit 1)] [S (bit 0)]
 *     + p[1]: [angle_q6[6:0] (7 bit cao: bit 7..1)] [C=1 (bit 0)]
 *     + p[2]: [angle_q6[14:7] (8 bit)]  -> ghép thành số 15-bit góc theo đơn vị 1/64 độ
 *     + p[3]: [dist_q2[7:0] (8 bit thấp)]
 *     + p[4]: [dist_q2[15:8] (8 bit cao)] -> ghép thành số 16-bit khoảng cách theo đơn vị 1/4 mm (0.25 mm)
 * - HOẠT ĐỘNG: Nếu gặp bit S == 1 (bắt đầu vòng quay 360° mới) -> xuất bản vòng cũ rồi reset bộ đệm sau.
 *   Sau đó giải mã quality, angle_q6, dist_q2, lọc điểm rác, xoay góc theo hướng lắp LiDAR, ánh xạ vào sector 0..71
 *   và duy trì 2 giá trị nhỏ nhất (min1, min2).
 */
static void processValidMeasurement(const uint8_t p[5], unsigned long now_ms) {
    // Tách bit 0 (S - Start Flag) của byte p[0] bằng phép AND bit (& 0x01):
    // S == 1 nghĩa là đầu quay LiDAR vừa vượt qua vạch 0° để bắt đầu một vòng quét 360° mới.
    bool start_flag = (p[0] & 0x01) != 0;

    if (start_flag) {
        // Kết thúc và xuất bản vòng quét 360° vừa hoàn tất (nếu đủ điểm).
        commitCompletedScan(now_ms);
        // Xóa sạch bộ đệm làm việc để gom dữ liệu cho vòng 360° mới.
        resetWorkBuffer(now_ms);
        // Đánh dấu ta đã đồng bộ được đúng điểm đầu vòng quét.
        work_scan_active = true;
    } else if (!work_scan_active) {
        // Wait for the first S==1 boundary so we don't publish a half-revolution scan
        // Nếu mới khởi động và chưa gặp mốc S==1 đầu tiên, bỏ qua các điểm lẻ để tránh xuất bản một vòng bị khuyết nửa!
        return;
    }

    // Tăng bộ đếm gói đúng checksum của vòng hiện tại (kể cả gói khoảng cách 0 khi tia bắn ra trời).
    work_raw_points++;

    // Giải mã các trường bit theo đúng tài liệu giao thức RPLiDAR:
    // 1) quality (0..63): dịch phải 2 bit (>> 2) trên p[0] để bỏ 2 bit thấp (S và !S), giữ 6 bit cao chất lượng phản xạ laser.
    uint8_t  quality  = static_cast<uint8_t>(p[0] >> 2);
    // 2) angle_q6 (định dạng số dấu phẩy tĩnh Q6 = góc_độ * 64):
    //    - 7 bit thấp của góc nằm ở 7 bit cao của p[1] -> dịch phải 1 bit (p[1] >> 1) để bỏ bit kiểm tra C ở bit 0.
    //    - 8 bit cao của góc nằm ở p[2] -> ép sang uint16_t rồi dịch trái 7 bit (<< 7) để xếp ngay phía trên 7 bit thấp.
    //    - Dùng phép OR bit (|) ghép hai phần lại thành góc nguyên 15-bit.
    uint16_t angle_q6 = (static_cast<uint16_t>(p[2]) << 7) | static_cast<uint16_t>(p[1] >> 1);
    // 3) dist_q2 (định dạng số dấu phẩy tĩnh Q2 = khoảng_cách_mm * 4):
    //    - Ghép little-endian chuẩn: p[4] là byte cao (dịch trái 8 bit << 8), OR với p[3] là byte thấp.
    uint16_t dist_q2  = (static_cast<uint16_t>(p[4]) << 8) | static_cast<uint16_t>(p[3]);

    // Filter invalid zero-distance readings, low reflection quality, blind zone (< 50 mm),
    // and far points beyond obstacle-avoidance horizon (> 4000 mm).
    // Lọc bỏ các điểm không đo được khoảng cách (dist_q2 == 0) hoặc tín hiệu phản xạ laser quá yếu (nhiễu).
    if (dist_q2 == 0 || quality < LIDAR_MIN_QUALITY) {
        return;
    }

    // Đổi dist_q2 sang milimet: chia cho 4 bằng cách nhân 0.25f (nhân dấu phẩy động nhanh hơn phép chia).
    float dist_mm = static_cast<float>(dist_q2) * 0.25f;
    // Loại bỏ điểm nằm trong vùng mù quá gần tâm LiDAR (< 50 mm, thường là nhiễu khung xe/dây điện)
    // hoặc vượt quá tầm tránh vật cản (> 4000 mm).
    if (dist_mm < LIDAR_MIN_VALID_MM || dist_mm > LIDAR_MAX_AVOID_MM) {
        return;
    }

    // RPLiDAR C1 uses a left-hand clockwise coordinate system: 0 deg = arrow, 90 = Right, 270 = Left.
    // Apply mount offset and normalize into robot frame [-180, +180): 0 = Front, -Left, +Right.
    // Đổi angle_q6 sang độ (chia 64 = nhân 1/64) rồi cộng thêm góc bù lắp đặt LIDAR_MOUNT_ANGLE_OFFSET_DEG
    // (để hiệu chỉnh trường hợp mũi tên trên vỏ RPLiDAR C1 không hướng thẳng về đầu xe).
    float deg = static_cast<float>(angle_q6) * (1.0f / 64.0f) + LIDAR_MOUNT_ANGLE_OFFSET_DEG;
    // Chuẩn hóa góc về miền [0°, 360°) trước.
    while (deg >= 360.0f) deg -= 360.0f;
    while (deg < 0.0f)    deg += 360.0f;
    // Biến đổi góc từ [180°, 360°) thành [-180°, 0°) để khớp hệ tọa độ robot: 0°=Trước, âm=Trái (-90°), dương=Phải (+90°).
    if (deg >= 180.0f) {
        deg -= 360.0f;
    }

    // Ánh xạ góc đã chuẩn hóa sang chỉ số sector [0..71].
    int sec = lidarAngleToSector(deg);
    // Cập nhật top-2 khoảng cách nhỏ nhất (min1 <= min2) trong sector "sec":
    //   - Nếu điểm mới gần hơn cả min1 hiện tại -> đẩy min1 cũ xuống làm min2, lưu điểm mới vào min1.
    //   - Ngược lại, nếu điểm mới nằm giữa min1 và min2 -> cập nhật min2 bằng điểm mới.
    if (dist_mm < work_min1_mm[sec]) {
        work_min2_mm[sec] = work_min1_mm[sec];
        work_min1_mm[sec] = dist_mm;
    } else if (dist_mm < work_min2_mm[sec]) {
        work_min2_mm[sec] = dist_mm;
    }

    // Tăng số lượng tia hợp lệ trúng sector này (chặn trần 255 để biến uint8_t không bị tràn vòng về 0!).
    if (work_hits[sec] < 255) {
        work_hits[sec]++;
    }
    // Tăng tổng số điểm hợp lệ của cả vòng quét.
    work_valid_points++;
}

// Match an incoming byte against an expected 7-byte RPLiDAR response descriptor.
/*
 * Hàm nội bộ: feedDescriptorMatcher(uint8_t byte_in, const uint8_t expected[7])
 * - TẠI SAO CẦN: Khi gửi lệnh GET_HEALTH hoặc SCAN, có thể vẫn còn vài byte rác đi trước bộ mô tả 7 byte.
 *   Hàm này hoạt động như bộ dò mẫu tuần tự từng byte (streaming pattern matcher) để nhận diện chính xác
 *   khi nào đủ 7 byte khớp hoàn toàn với expected[0..6].
 * - HOẠT ĐỘNG: Nếu byte_in khớp vị trí desc_match_idx thì tăng chỉ số lên; đủ 7 byte thì reset và trả về true.
 *   Nếu lệch nhưng byte_in lại chính là byte mở đầu 0xA5 (expected[0]) thì giữ chỉ số = 1 (xử lý trường hợp "0xA5 0xA5 0x5A...").
 */
static bool feedDescriptorMatcher(uint8_t byte_in, const uint8_t expected[7]) {
    if (byte_in == expected[desc_match_idx]) {
        desc_match_idx++;
        // Đã khớp trọn vẹn cả 7 byte của Response Descriptor!
        if (desc_match_idx >= 7) {
            desc_match_idx = 0;
            return true;
        }
    } else {
        // Handle overlapping 0xA5 start flag cleanly
        // Nếu byte hiện tại không khớp vị trí đang chờ, kiểm tra xem nó có phải là byte đầu tiên (0xA5)
        // của một bộ mô tả mới ngay sau đó hay không; nếu đúng đặt về 1, sai thì quay lại 0.
        desc_match_idx = (byte_in == expected[0]) ? 1 : 0;
    }
    return false;
}

/*
 * Hàm nội bộ: triggerRecovery(unsigned long now_ms)
 * - TẠI SAO CẦN: Khi LiDAR bị treo, tụt nguồn nhẹ, tuột dây tạm thời hoặc quá thời gian watchdog,
 *   robot không được phép đứng chết vĩnh viễn hay tiếp tục chạy với bản đồ cũ đóng băng.
 * - HOẠT ĐỘNG: Tăng bộ đếm diag.recovery_count, đánh dấu bản đồ xuất bản không hợp lệ (is_valid = false)
 *   để xe dừng an toàn, reset toàn bộ trạng thái giải mã và chuyển FSM sang FSM_BACKOFF_WAIT nghỉ 500 ms
 *   rồi tự động khởi chạy lại từ đầu (STOP -> HEALTH -> SCAN).
 */
static void triggerRecovery(unsigned long now_ms) {
    // Khóa spinlock để tăng bộ đếm recovery và vô hiệu hóa bản đồ cũ một cách an toàn đa luồng.
    portENTER_CRITICAL(&lidar_mux);
    diag.recovery_count++;
    published_scan.is_valid = false;
    portEXIT_CRITICAL(&lidar_mux);

    // Xóa sạch trạng thái phiên quét cũ và lịch sử vòng quét trước (không dùng lại dữ liệu cũ sau khi recovery).
    reset_attempted  = false;
    work_scan_active = false;
    has_prev_scan    = false;
    pkt_len          = 0;
    // Chuyển máy trạng thái sang pha chờ nghỉ backoff 500 ms rồi tự khởi động lại.
    fsm_state        = FSM_BACKOFF_WAIT;
    fsm_ts_ms        = now_ms;
    // Báo trạng thái lỗi/khôi phục cho hệ thống telemetry.
    setDriverState(LIDAR_STATE_ERROR);
}

/*
 * Hàm công khai: initLidarSensor()
 * - TẠI SAO CẦN: Cấu hình phần cứng UART0 cho RPLiDAR C1 (tốc độ 460800 bps, bộ đệm RX 4096 byte)
 *   và chuẩn bị toàn bộ biến trạng thái ban đầu trước khi lidarTask bắt đầu chạy pollLidarSensor().
 * - HOẠT ĐỘNG: Xóa bản đồ xuất bản và struct chẩn đoán, gọi setRxBufferSize(4096) TRƯỚC begin(),
 *   đặt timeout đọc = 0 (không chặn), xả rác đường dây và đặt FSM ở trạng thái khởi đầu FSM_STOP_SEND.
 */
void initLidarSensor() {
    // Xóa sạch front buffer về trạng thái chưa hợp lệ.
    clearPublishedScan();
    // Khóa spinlock và dùng memset(&diag, 0, sizeof(diag)) điền số 0 vào toàn bộ các byte của struct diag.
    portENTER_CRITICAL(&lidar_mux);
    memset(&diag, 0, sizeof(diag));
    diag.state = LIDAR_STATE_INIT;
    portEXIT_CRITICAL(&lidar_mux);

    // Must call setRxBufferSize(4096) BEFORE begin() for 460800 bps (~25 KB/s) stream
    // QUAN TRỌNG: Phải gọi Serial0.setRxBufferSize(4096) TRƯỚC Serial0.begin()!
    // Lý do: Ở tốc độ 460800 bps (~25 KB/s), bộ đệm mặc định 256 byte sẽ tràn chỉ sau ~10 ms nếu task bị gián đoạn;
    // bộ đệm 4096 byte chứa được tới ~160 ms dữ liệu, loại bỏ hoàn toàn tình trạng rơi gói khi chạy FreeRTOS đa luồng.
    Serial0.end();
    Serial0.setRxBufferSize(LIDAR_UART_RX_BUF_SIZE);
    Serial0.begin(LIDAR_UART_BAUD, SERIAL_8N1, LIDAR_UART_RX_PIN, LIDAR_UART_TX_PIN);
    // Đặt timeout đọc về 0 ms để Serial0.readBytes() trả về ngay lập tức những byte đang có (100% non-blocking).
    Serial0.setTimeout(0);
    // Chờ ngắn 20 ms cho đường UART ổn định rồi xả hết byte rác khởi động.
    delay(20);
    drainRxBuffer();

    // Khởi tạo sạch toàn bộ các biến nội bộ và đặt máy trạng thái ở bước 1 (FSM_STOP_SEND).
    resetWorkBuffer(millis());
    has_prev_scan     = false;
    work_scan_active  = false;
    first_packet_seen = false;
    reset_attempted   = false;
    stop_requested    = false;
    start_requested   = false;
    pkt_len           = 0;
    desc_match_idx    = 0;
    fsm_state         = FSM_STOP_SEND;
    fsm_ts_ms         = millis();
}

/*
 * Hàm công khai: stopLidarSensor()
 * - TẠI SAO CẦN: Cho phép task khác (ví dụ controlTask khi tắt xe) yêu cầu dừng LiDAR mà KHÔNG trực tiếp
 *   đụng vào cổng Serial0 (tránh tranh chấp UART giữa 2 task FreeRTOS!).
 * - HOẠT ĐỘNG: Chỉ khóa spinlock và bật cờ stop_requested = true; lidarTask sẽ tự đọc cờ này và gửi lệnh STOP.
 */
void stopLidarSensor() {
    portENTER_CRITICAL(&lidar_mux);
    stop_requested  = true;
    start_requested = false;
    portEXIT_CRITICAL(&lidar_mux);
}

/*
 * Hàm công khai: startLidarSensor()
 * - TẠI SAO CẦN: Tương tự stopLidarSensor(), gửi yêu cầu khởi động lại quá trình quét một cách an toàn đa luồng.
 * - HOẠT ĐỘNG: Khóa spinlock và bật cờ start_requested = true để lidarTask tự xử lý trong pollLidarSensor().
 */
void startLidarSensor() {
    portENTER_CRITICAL(&lidar_mux);
    start_requested = true;
    stop_requested  = false;
    portEXIT_CRITICAL(&lidar_mux);
}

/*
 * Hàm công khai: pollLidarSensor()
 * - TẠI SAO CẦN: Trái tim vận hành của toàn bộ driver RPLiDAR C1. Được gọi lặp đi lặp lại không ngừng bởi lidarTask
 *   để thực hiện toàn bộ vòng đời giao tiếp: xử lý lệnh stop/start từ bên ngoài, chạy máy trạng thái bắt tay,
 *   đọc luồng nhị phân 460800 bps theo khối 128 byte, tự tái đồng bộ khi lệch khung và chạy watchdog chống treo.
 * - HOẠT ĐỘNG:
 *     1) Kiểm tra cờ stop_requested / start_requested dưới spinlock.
 *     2) Chuyển nhánh switch(fsm_state) thực hiện đúng công việc của pha hiện tại mà không bao giờ block CPU.
 *     3) Trong pha chính FSM_STREAMING: đọc tối đa 128 byte mỗi lượt, nạp vào cửa sổ trượt 5 byte, kiểm tra
 *        3 bit xác thực (S != !S và C == 1); đúng thì giải mã điểm, sai thì dịch cửa sổ 1 byte để resync;
 *        nếu không có byte nào thì kiểm tra đồng hồ watchdog (3500 ms lúc spin-up, 1000 ms lúc đang chạy).
 * - GIÁ TRỊ TRẢ VỀ: true nếu vừa xử lý được dữ liệu UART (nên gọi tiếp sớm), false nếu đang chờ/rảnh.
 */
bool pollLidarSensor() {
    // Đọc mốc thời gian hiện tại một lần duy nhất đầu hàm để mọi phép so sánh timeout nhất quán.
    unsigned long now_ms = millis();

    // Handle external stop/start requests safely inside the lidarTask context
    // Bước 1: Đọc và tiêu thụ (clear) cờ yêu cầu dừng/chạy từ các task khác dưới spinlock,
    // đảm bảo chỉ duy nhất lidarTask được quyền thao tác trực tiếp trên Serial0.
    bool req_stop  = false;
    bool req_start = false;
    portENTER_CRITICAL(&lidar_mux);
    if (stop_requested) {
        req_stop       = true;
        stop_requested = false;
    }
    if (start_requested) {
        req_start       = true;
        start_requested = false;
    }
    portEXIT_CRITICAL(&lidar_mux);

    // Nếu có yêu cầu dừng: gửi lệnh STOP xuống LiDAR, xóa bản đồ xuất bản và đưa FSM vào trạng thái nghỉ FSM_STOPPED.
    if (req_stop) {
        sendCommand(CMD_STOP);
        clearPublishedScan();
        fsm_state = FSM_STOPPED;
        setDriverState(LIDAR_STATE_STOPPED);
        return false;
    }
    // Nếu có yêu cầu khởi động lại và hiện đang ở trạng thái dừng -> bắt đầu lại quy trình từ FSM_STOP_SEND.
    if (req_start && fsm_state == FSM_STOPPED) {
        reset_attempted = false;
        fsm_state       = FSM_STOP_SEND;
        fsm_ts_ms       = now_ms;
    }

    // Bước 2: Thực thi máy trạng thái giao thức RPLiDAR C1.
    switch (fsm_state) {
        // Trạng thái dừng hoàn toàn: liên tục xả byte sót (nếu có) và không làm gì thêm.
        case FSM_STOPPED:
            drainRxBuffer();
            return false;

        // Pha 1 khởi động: Gửi lệnh STOP (0xA5 0x25) để buộc LiDAR ngừng mọi chế độ quét cũ trước khi hỏi sức khỏe.
        case FSM_STOP_SEND:
            setDriverState(LIDAR_STATE_INIT);
            sendCommand(CMD_STOP);
            fsm_ts_ms = now_ms;
            fsm_state = FSM_STOP_WAIT;
            return false;

        // Pha 2 khởi động: Chờ đủ LIDAR_STOP_WAIT_MS đồng thời xả bỏ những byte còn chạy theo quán tính từ luồng quét cũ.
        case FSM_STOP_WAIT:
            drainRxBuffer();
            if (now_ms - fsm_ts_ms >= LIDAR_STOP_WAIT_MS) {
                fsm_state = FSM_HEALTH_SEND;
            }
            return false;

        // Pha 3: Xả sạch bộ đệm nhận, đặt lại bộ đếm khớp mô tả rồi gửi lệnh GET_HEALTH (0xA5 0x52).
        case FSM_HEALTH_SEND:
            setDriverState(LIDAR_STATE_HEALTH_CHECK);
            drainRxBuffer();
            desc_match_idx  = 0;
            health_body_idx = 0;
            sendCommand(CMD_GET_HEALTH);
            fsm_ts_ms = now_ms;
            fsm_state = FSM_HEALTH_WAIT_DESC;
            return false;

        // Pha 4: Đọc từng byte chờ khớp đủ 7 byte bộ mô tả HEALTH_DESC ({A5 5A 03 00 00 00 06}).
        // (Dùng cặp ngoặc nhọn { ... } trong case C++ để khai báo biến cục bộ got_bytes hợp lệ).
        case FSM_HEALTH_WAIT_DESC: {
            bool got_bytes = false;
            while (Serial0.available() > 0) {
                got_bytes = true;
                uint8_t b = static_cast<uint8_t>(Serial0.read());
                // Nếu vừa khớp đủ 7 byte descriptor -> chuyển sang đọc 3 byte dữ liệu sức khỏe.
                if (feedDescriptorMatcher(b, HEALTH_DESC)) {
                    health_body_idx = 0;
                    fsm_ts_ms       = now_ms;
                    fsm_state       = FSM_HEALTH_WAIT_BODY;
                    return true;
                }
            }
            // Nếu quá thời gian chờ descriptor mà LiDAR không phản hồi:
            // Lần đầu -> thử gửi RESET mềm (0xA5 0x40); nếu đã reset rồi vẫn im lặng -> kích hoạt recovery.
            if (now_ms - fsm_ts_ms >= LIDAR_DESC_TIMEOUT_MS) {
                if (!reset_attempted) {
                    reset_attempted = true;
                    fsm_state       = FSM_RESET_SEND;
                } else {
                    triggerRecovery(now_ms);
                }
            }
            return got_bytes;
        }

        // Pha 5: Đọc đúng 3 byte thân gói sức khỏe [status, error_code_low, error_code_high].
        case FSM_HEALTH_WAIT_BODY: {
            bool got_bytes = false;
            while (Serial0.available() > 0 && health_body_idx < 3) {
                got_bytes = true;
                health_body[health_body_idx++] = static_cast<uint8_t>(Serial0.read());
            }
            // Đã gom đủ cả 3 byte nội dung sức khỏe:
            if (health_body_idx >= 3) {
                // Byte 0: mã trạng thái (0=Good, 1=Warning, 2=Protection Stop).
                uint8_t  status = health_body[0];
                // Byte 1 (thấp) và Byte 2 (cao): ghép little-endian thành mã lỗi 16-bit bằng dịch trái << 8 và OR bit |.
                uint16_t err    = static_cast<uint16_t>(health_body[1]) |
                                  (static_cast<uint16_t>(health_body[2]) << 8);
                // Lưu kết quả khám sức khỏe vào struct chẩn đoán dưới spinlock.
                portENTER_CRITICAL(&lidar_mux);
                diag.health_status     = status;
                diag.health_error_code = err;
                portEXIT_CRITICAL(&lidar_mux);

                if (status == 2) {
                    // Protection Stop detected -> issue RESET (A5 40) + wait 600 ms
                    // Trạng thái 2 (Protection Stop — thường xảy ra khi kẹt mô-tơ hoặc sốc điện):
                    // gửi lệnh RESET mềm 0xA5 0x40 và chờ 600 ms để thoát chế độ bảo vệ.
                    if (!reset_attempted) {
                        reset_attempted = true;
                        fsm_state       = FSM_RESET_SEND;
                    } else {
                        // Đã reset một lần mà vẫn bị Protection Stop -> đưa về backoff recovery.
                        triggerRecovery(now_ms);
                    }
                } else {
                    // Good (0) or Warning (1) -> proceed to SCAN (A5 20)
                    // Sức khỏe Tốt (0) hoặc Cảnh báo nhẹ (1) -> đủ điều kiện chuyển sang gửi lệnh bắt đầu quét SCAN.
                    fsm_state = FSM_SCAN_SEND;
                }
                return true;
            }
            // Nếu đang đọc dở 3 byte mà bị treo quá thời gian LIDAR_DESC_TIMEOUT_MS -> khôi phục.
            if (now_ms - fsm_ts_ms >= LIDAR_DESC_TIMEOUT_MS) {
                triggerRecovery(now_ms);
            }
            return got_bytes;
        }

        // Pha Reset mềm: gửi lệnh RESET (0xA5 0x40) rồi sang bước chờ LiDAR khởi động lại.
        case FSM_RESET_SEND:
            setDriverState(LIDAR_STATE_RESETTING);
            sendCommand(CMD_RESET);
            fsm_ts_ms = now_ms;
            fsm_state = FSM_RESET_WAIT;
            return false;

        // Chờ đủ LIDAR_RESET_WAIT_MS (~600 ms) đồng thời xả bỏ chuỗi văn bản banner khởi động mà RPLiDAR tự in ra sau khi reset,
        // sau đó quay lại kiểm tra sức khỏe FSM_HEALTH_SEND.
        case FSM_RESET_WAIT:
            drainRxBuffer();
            if (now_ms - fsm_ts_ms >= LIDAR_RESET_WAIT_MS) {
                fsm_state = FSM_HEALTH_SEND;
            }
            return false;

        // Pha 6: Xả bộ đệm, đặt lại bộ dò descriptor rồi gửi lệnh bắt đầu quét SCAN (0xA5 0x20).
        case FSM_SCAN_SEND:
            setDriverState(LIDAR_STATE_STARTING_SCAN);
            drainRxBuffer();
            desc_match_idx = 0;
            sendCommand(CMD_SCAN);
            fsm_ts_ms = now_ms;
            fsm_state = FSM_SCAN_WAIT_DESC;
            return false;

        // Pha 7: Chờ khớp đủ 7 byte bộ mô tả SCAN_DESC ({A5 5A 05 00 00 40 81}) xác nhận LiDAR đã chấp nhận lệnh SCAN.
        case FSM_SCAN_WAIT_DESC: {
            bool got_bytes = false;
            while (Serial0.available() > 0) {
                got_bytes = true;
                uint8_t b = static_cast<uint8_t>(Serial0.read());
                if (feedDescriptorMatcher(b, SCAN_DESC)) {
                    // Khớp descriptor SCAN thành công! Chuẩn bị toàn bộ biến cho chế độ STREAMING liên tục:
                    pkt_len           = 0;
                    first_packet_seen = false;
                    work_scan_active  = false;
                    last_valid_pkt_ms = now_ms;
                    resetWorkBuffer(now_ms);
                    fsm_ts_ms = now_ms;
                    fsm_state = FSM_STREAMING;
                    // Trạng thái hiển thị là SPINNING_UP cho đến khi vòng quét đầu tiên hoàn tất (chuyển thành STREAMING).
                    setDriverState(LIDAR_STATE_SPINNING_UP);
                    return true;
                }
            }
            // Nếu quá hạn không thấy bộ mô tả SCAN -> kích hoạt quy trình khôi phục.
            if (now_ms - fsm_ts_ms >= LIDAR_DESC_TIMEOUT_MS) {
                triggerRecovery(now_ms);
            }
            return got_bytes;
        }

        // Pha 8 (trạng thái làm việc chính): Đọc và giải mã liên tục luồng đo 5 byte/gói ở tốc độ 460800 bps.
        case FSM_STREAMING: {
            // Kiểm tra hiện có bao nhiêu byte đang chờ trong bộ đệm FIFO 4096 byte của UART0.
            int avail = Serial0.available();
            if (avail > 0) {
                // Đọc theo khối tối đa 128 byte một lần vào mảng trên stack để giảm overhead hệ điều hành/driver UART.
                uint8_t chunk[UART_READ_CHUNK_SIZE];
                size_t to_read = (static_cast<size_t>(avail) < sizeof(chunk))
                                     ? static_cast<size_t>(avail)
                                     : sizeof(chunk);
                // Serial0.readBytes() với timeout=0 lấy ngay lập tức tối đa to_read byte vào mảng chunk.
                size_t got = Serial0.readBytes(chunk, to_read);

                // Duyệt qua từng byte trong khối vừa đọc để ghép thành gói 5 byte hoàn chỉnh.
                for (size_t i = 0; i < got; i++) {
                    // Nạp byte tiếp theo vào cuối cửa sổ pkt_buf và tăng độ dài pkt_len.
                    pkt_buf[pkt_len++] = chunk[i];
                    // Nếu chưa đủ 5 byte thì tiếp tục nạp byte kế tiếp (từ khóa continue nhảy sang vòng lặp tiếp theo).
                    if (pkt_len < 5) {
                        continue;
                    }

                    // Validate check bits: S == !invS (bits 0,1 of byte 0) and C == 1 (bit 0 of byte 1)
                    // Kiểm tra tính toàn vẹn của khung gói 5 byte theo chuẩn giao thức RPLiDAR:
                    //   - s_bit (bit 0 của byte 0): cờ bắt đầu vòng mới (0 hoặc 1).
                    //   - inv_s (bit 1 của byte 0): PHẢI luôn là đảo bit của s_bit (s_bit != inv_s).
                    //   - c_bit (bit 0 của byte 1): bit kiểm tra Check Bit, PHẢI luôn bằng 1.
                    bool s_bit    = (pkt_buf[0] & 0x01) != 0;
                    bool inv_s    = (pkt_buf[0] & 0x02) != 0;
                    bool c_bit    = (pkt_buf[1] & 0x01) != 0;

                    if ((s_bit != inv_s) && c_bit) {
                        // Gói 5 byte HỢP LỆ! Reset pkt_len về 0 để đón gói 5 byte tiếp theo.
                        pkt_len           = 0;
                        // Đánh dấu đã thấy gói đầu tiên (kích hoạt chế độ watchdog nghiêm ngặt 1000 ms).
                        first_packet_seen = true;
                        // Gia hạn mốc thời gian cho watchdog.
                        last_valid_pkt_ms = now_ms;
                        // Giải mã góc/khoảng cách và nạp vào bộ đệm 72 sector.
                        processValidMeasurement(pkt_buf, now_ms);
                    } else {
                        // Byte-by-byte resync: shift sliding window left by 1 byte
                        // Gói 5 byte KHÔNG HỢP LỆ (do mất byte hoặc nhiễu điện làm lệch ranh giới gói):
                        // Bỏ đi 1 byte đầu tiên (pkt_buf[0]), dịch 4 byte còn lại sang trái 1 vị trí (giữ pkt_len = 4)
                        // để byte tiếp theo từ UART lấp vào pkt_buf[4] và thử kiểm tra lại ở khung lệch 1 byte!
                        pkt_buf[0] = pkt_buf[1];
                        pkt_buf[1] = pkt_buf[2];
                        pkt_buf[2] = pkt_buf[3];
                        pkt_buf[3] = pkt_buf[4];
                        pkt_len    = 4;

                        // Tăng bộ đếm số lần tái đồng bộ dưới spinlock để theo dõi chất lượng đường truyền.
                        portENTER_CRITICAL(&lidar_mux);
                        diag.resync_count++;
                        portEXIT_CRITICAL(&lidar_mux);
                    }
                }
                // Trả về true báo cho lidarTask biết vừa xử lý dữ liệu tích cực.
                return true;
            }

            // Stream watchdog: allow extra time during initial motor spin-up,
            // then enforce strict LIDAR_WATCHDOG_TIMEOUT_MS (1000 ms) once streaming.
            // Bộ giám sát chống treo (Watchdog):
            //   - Trước khi có gói đo đầu tiên (first_packet_seen == false): cho phép chờ tới 3500 ms để mô-tơ quay lên tốc độ.
            //   - Khi đã vào luồng ổn định (first_packet_seen == true): nếu im bặt quá 1000 ms -> coi như LiDAR treo/đứt dây -> tự khôi phục!
            unsigned long timeout_ms = first_packet_seen
                                           ? LIDAR_WATCHDOG_TIMEOUT_MS
                                           : SPINUP_FIRST_PKT_TIMEOUT_MS;
            if (now_ms - last_valid_pkt_ms > timeout_ms) {
                triggerRecovery(now_ms);
            }
            return false;
        }

        // Pha chờ nghỉ sau lỗi (Backoff): xả hết byte rác trong 500 ms rồi tự động thử khởi động lại từ bước 1 (FSM_STOP_SEND).
        case FSM_BACKOFF_WAIT:
            drainRxBuffer();
            if (now_ms - fsm_ts_ms >= RETRY_BACKOFF_MS) {
                reset_attempted = false;
                fsm_state       = FSM_STOP_SEND;
            }
            return false;
    }

    return false;
}

/*
 * Hàm công khai: getLidarScanSnapshot(LidarPolarScan& out)
 * - TẠI SAO CẦN: Cho phép controlTask (hoặc thuật toán tránh vật cản) lấy ra một bản sao đồng nhất của cả 72 sector
 *   mà không bị lidarTask ghi đè dở dang giữa chừng (xé dữ liệu / torn read).
 * - HOẠT ĐỘNG: Khóa spinlock lidar_mux, dùng memcpy() chép toàn bộ struct published_scan vào biến tham chiếu "out",
 *   nhả spinlock ngay; cuối cùng kiểm tra xem tuổi vòng quét có vượt quá LIDAR_SCAN_FRESH_MAX_AGE_MS không để
 *   đánh dấu out.is_valid = false nếu dữ liệu đã quá cũ.
 */
void getLidarScanSnapshot(LidarPolarScan& out) {
    unsigned long now_ms = millis();
    // Khóa vùng găng trong đúng thời gian thực hiện 1 lệnh memcpy (~vài micro-giây).
    portENTER_CRITICAL(&lidar_mux);
    memcpy(&out, &published_scan, sizeof(LidarPolarScan));
    portEXIT_CRITICAL(&lidar_mux);

    // Kiểm tra độ tươi (freshness): nếu quá ngưỡng cho phép mà chưa có vòng quét mới -> vô hiệu hóa bản sao này
    // để thuật toán tránh vật cản biết dữ liệu LiDAR đang bị trễ/cũ và chuyển sang hành vi an toàn.
    if (out.is_valid && (now_ms - out.last_scan_ms > LIDAR_SCAN_FRESH_MAX_AGE_MS)) {
        out.is_valid = false;
    }
}

/*
 * Hàm công khai: getLidarDiagnostics()
 * - TẠI SAO CẦN: Cho phép task telemetry/logging đọc an toàn toàn bộ bộ đếm chẩn đoán của driver LiDAR.
 * - HOẠT ĐỘNG: Khóa spinlock lidar_mux, sao chép toàn bộ struct diag vào biến cục bộ "out", nhả khóa rồi trả về.
 */
LidarDiagnostics getLidarDiagnostics() {
    LidarDiagnostics out;
    portENTER_CRITICAL(&lidar_mux);
    memcpy(&out, &diag, sizeof(LidarDiagnostics));
    portEXIT_CRITICAL(&lidar_mux);
    return out;
}

/*
 * Hàm công khai: lidarStateToString(LidarDriverState state)
 * - TẠI SAO CẦN: Chuyển mã số trạng thái enum (0..7) sang tên chữ ngắn gọn (ASCII) để in lên Serial Monitor
 *   hoặc gửi qua telemetry giúp con người dễ theo dõi quá trình khởi động / hoạt động của LiDAR.
 * - HOẠT ĐỘNG: Dùng cấu trúc switch-case ánh xạ từng giá trị enum sang chuỗi hằng tương ứng; nhánh default
 *   phòng hờ giá trị lạ trả về "UNKNOWN".
 */
const char* lidarStateToString(LidarDriverState state) {
    switch (state) {
        case LIDAR_STATE_INIT:          return "INIT";
        case LIDAR_STATE_HEALTH_CHECK:  return "HEALTH";
        case LIDAR_STATE_RESETTING:     return "RESET";
        case LIDAR_STATE_STARTING_SCAN: return "START_SCAN";
        case LIDAR_STATE_SPINNING_UP:   return "SPINUP";
        case LIDAR_STATE_STREAMING:     return "OK";
        case LIDAR_STATE_STOPPED:       return "STOPPED";
        case LIDAR_STATE_ERROR:         return "RECOVER";
        default:                        return "UNKNOWN";
    }
}
