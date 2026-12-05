/*
 * ============================================================================
 * TỔNG QUAN FILE: UltrasonicSensor.cpp (Driver siêu âm HC-SR04 bằng ngắt ISR + lọc trung vị)
 * ============================================================================
 * Vai trò trên bộ não ESP32-C6 (Brain):
 *   - Cài đặt cơ chế đọc 3 cảm biến siêu âm HC-SR04 (Trái -60°, Giữa 0°, Phải +60°)
 *     hoàn toàn KHÔNG CHẶN CPU (non-blocking) để không bao giờ làm rớt dữ liệu LiDAR 460800 bps.
 *   - Nguyên lý hoạt động:
 *       1) Bộ lập lịch round-robin phát lần lượt từng cảm biến cách nhau 35 ms theo thứ tự
 *          Trái (-60°) -> Phải (+60°) -> Giữa (0°): hai lần phát liên tiếp lệch nhau 120°,
 *          tối đa hóa cách ly âm học để sóng dội của cảm biến này không lọt vào cảm biến kia (chống crosstalk).
 *       2) Khi chân ECHO chuyển từ LOW -> HIGH rồi HIGH -> LOW, hàm ngắt ngoài ultrasonicEchoISR()
 *          đặt trong bộ nhớ IRAM sẽ tự động chạy tức thì trong vài micro-giây để ghi lại thời điểm
 *          bắt đầu (rise_us) và độ rộng xung (pulse_us = thời gian sóng âm đi và về).
 *       3) Khoảng cách tính bằng công thức vật lý: d (cm) = (pulse_us * 0.0343 cm/us) / 2.
 *       4) Đưa mẫu vào bộ lọc trung vị 3 mẫu (computeMedian3) để loại bỏ nhiễu đơn lẻ.
 *       5) Mọi dữ liệu dùng chung giữa ISR, controlTask và các task khác đều được bảo vệ
 *          bằng vùng găng spinlock FreeRTOS (portMUX_TYPE / portENTER_CRITICAL).
 * ============================================================================
 */

// Nạp file header của chính module này.
#include "UltrasonicSensor.h"
// Thư viện toán học chuẩn C cung cấp fminf(), sinf(), cosf() (hậu tố 'f' là bản cho float 32-bit, nhanh hơn double).
#include <math.h>
// Nạp trình điều khiển GPIO mức thấp của ESP-IDF để dùng hàm gpio_get_level() đọc trạng thái chân cực nhanh và an toàn bên trong ISR.
#include <driver/gpio.h>

// ============================================================================
// NON-BLOCKING ISR + ROUND-ROBIN HC-SR04 ARRAY (ZERO pulseIn() BLOCKING)
// ============================================================================
// (Mảng HC-SR04 dùng ngắt ISR không chặn + lập lịch xoay vòng — tuyệt đối không dùng pulseIn())

/*
 * Cấu trúc nội bộ: UltrasonicChannelState
 * - TẠI SAO CẦN: Lưu trữ toàn bộ trạng thái phần cứng (dùng chung với hàm ngắt ISR) và bộ đệm lọc trung vị
 *   riêng cho từng kênh cảm biến siêu âm (Trái, Giữa, Phải).
 * - GIẢI THÍCH TỪ KHÓA "volatile" (rất quan trọng trong lập trình nhúng!):
 *   Các biến rise_us, pulse_us, armed, rising_seen, echo_ready được ghi bên trong hàm ngắt ISR và đọc ở code bình thường.
 *   Nếu KHÔNG có từ khóa "volatile", trình biên dịch có thể tối ưu bằng cách giữ giá trị biến trong thanh ghi CPU
 *   và không đọc lại từ RAM -> chương trình chính không bao giờ thấy thay đổi do ISR gây ra!
 *   "volatile" ép CPU luôn đọc/ghi trực tiếp trên bộ nhớ RAM ở mỗi lần truy cập.
 */
struct UltrasonicChannelState {
    // Mốc thời gian micros() (số nguyên không dấu 32-bit, đơn vị micro-giây) khi chân ECHO bắt đầu lên mức HIGH (cạnh lên).
    volatile uint32_t rise_us;
    // Độ rộng xung mức HIGH của chân ECHO tính bằng micro-giây (thời gian sóng siêu âm bay đi + phản xạ về).
    volatile uint32_t pulse_us;
    // Cờ "lên đạn": chỉ khi armed == true (vừa kích xung TRIG cho kênh này) thì ISR mới ghi nhận cạnh lên/xuống, tránh nhiễu lạ.
    volatile bool     armed;
    // Cờ đánh dấu đã nhìn thấy cạnh lên (LOW -> HIGH) của xung ECHO; tránh bắt nhầm cạnh xuống mồ côi.
    volatile bool     rising_seen;
    // Cờ báo ISR đã bắt trọn cả cạnh lên lẫn cạnh xuống và đã tính xong pulse_us hợp lệ.
    volatile bool     echo_ready;

    // Bộ đệm vòng (ring buffer) gồm ULTRASONIC_MEDIAN_WINDOW (3) mẫu gần nhất để tính trung vị lọc nhiễu.
    float             median_buf[ULTRASONIC_MEDIAN_WINDOW];
    // Số lượng mẫu thực tế đã nạp vào median_buf (tăng dần từ 0 -> 1 -> 2 -> 3 sau khi khởi động hoặc reset).
    uint8_t           median_count;
    // Chỉ số ghi tiếp theo trong bộ đệm vòng (quay vòng 0 -> 1 -> 2 -> 0).
    uint8_t           median_idx;
    // Giá trị khoảng cách cuối cùng sau khi qua bộ lọc trung vị (đơn vị cm).
    float             filtered_cm;
    // Thời điểm millis() lần cập nhật gần nhất của kênh này (dùng để kiểm tra dữ liệu còn tươi hay quá cũ).
    unsigned long     last_update_ms;
    // Cờ đánh dấu kênh này đã có ít nhất 1 mẫu đo hoàn chỉnh kể từ lần khởi động/reset gần nhất.
    bool              has_sample;
};

// Mảng tĩnh lưu trạng thái của cả 3 cảm biến siêu âm (chỉ nhìn thấy nội bộ trong file .cpp này nhờ từ khóa static).
static UltrasonicChannelState channels[NUM_ULTRASONIC_SENSORS];
// Khóa spinlock (portMUX_TYPE) của FreeRTOS trên ESP32, khởi tạo ở trạng thái mở khóa (portMUX_INITIALIZER_UNLOCKED).
// TẠI SAO CẦN: Khi code chạy trong task gọi portENTER_CRITICAL(&us_mux), ESP32 tạm tắt ngắt cục bộ và chiếm khóa,
// đảm bảo không bị ISR hay task khác xen ngang đọc/ghi dở dang các trường nhiều byte (như float, uint32_t).
static portMUX_TYPE           us_mux = portMUX_INITIALIZER_UNLOCKED;

// Fire Left (-60) -> Right (+60) -> Center (0) to maximize acoustic separation
// Thứ tự phát xung xoay vòng: Trái (-60°) -> Phải (+60°) -> Giữa (0°).
// TẠI SAO: Nếu phát Trái (-60°) rồi phát ngay Giữa (0°), hai nón sóng gần nhau dễ dội chéo gây nhiễu xuyên âm (crosstalk).
// Phát Trái (-60°) rồi nhảy sang Phải (+60°) tạo góc lệch 120° xa nhất có thể, cho sóng dội ở bên kia kịp tắt hẳn.
// "static constexpr" tạo mảng hằng số ngay lúc biên dịch (không tốn RAM động).
static constexpr uint8_t PING_ORDER[NUM_ULTRASONIC_SENSORS] = {
    US_LEFT_IDX, US_RIGHT_IDX, US_CENTER_IDX
};

// Bước hiện tại trong lịch phát xung xoay vòng PING_ORDER (0, 1 hoặc 2).
static uint8_t       rr_step            = 0;
// Chỉ số cảm biến đang chờ echo (0, 1 hoặc 2). Giá trị -1 (kiểu int8_t có dấu) nghĩa là không có cảm biến nào đang đo (rảnh).
static int8_t        active_ping_idx    = -1;
// Mốc thời gian micros() ngay lúc vừa phát xong xung TRIG 10 us, dùng để tính timeout chờ echo.
static uint32_t      ping_trigger_us    = 0;
// Mốc thời gian millis() của lần phát xung gần nhất, dùng để giữ khoảng nghỉ đều đặn 35 ms giữa các lần ping.
static unsigned long last_ping_start_ms = 0;

// IRAM-resident CHANGE ISR: records rising/falling timestamps using micros()
// without blocking CPU or interfering with 460800 bps RPLiDAR UART RX.
/*
 * Hàm ngắt ngoài (ISR): ultrasonicEchoISR(void* arg)
 * - TẠI SAO CẦN: Đo chính xác độ rộng xung ECHO đến từng micro-giây ngay khi phần cứng đổi mức điện áp,
 *   mà không tốn 1 mili-giây chờ đợi nào của CPU (giữ đường nhận UART 460800 bps của LiDAR hoàn toàn thông thoáng).
 * - GIẢI THÍCH "IRAM_ATTR": Macro đặc thù của ESP32 yêu cầu đặt mã máy của hàm này vào bộ nhớ RAM nội tốc độ cao (IRAM)
 *   thay vì Flash. Lý do: trong lúc ghi Flash hoặc ngắt xảy ra, Flash có thể tạm không đọc được; hàm ISR không đặt
 *   trong IRAM sẽ gây crash hệ thống (Cache disabled panic)!
 * - HOẠT ĐỘNG: Nhận chỉ số cảm biến (0, 1 hoặc 2) qua con trỏ arg. Nếu kênh đang armed:
 *     + Mức HIGH (cạnh lên): lưu thời điểm rise_us và đánh dấu rising_seen = true.
 *     + Mức LOW  (cạnh xuống): tính pulse_us = now_us - rise_us, bật echo_ready = true và tắt armed.
 */
static void IRAM_ATTR ultrasonicEchoISR(void* arg) {
    // Giải mã tham số "arg" (kiểu void* truyền từ attachInterruptArg) ngược lại thành chỉ số kênh uint8_t (0..2).
    // Cú pháp C++: reinterpret_cast<uintptr_t>(arg) đổi địa chỉ con trỏ sang số nguyên không dấu đủ rộng chứa con trỏ,
    // rồi static_cast<uint8_t>(...) thu gọn về số nguyên 8-bit.
    uint8_t idx = static_cast<uint8_t>(reinterpret_cast<uintptr_t>(arg));
    // Kiểm tra an toàn biên mảng: tránh truy cập ngoài mảng nếu idx không hợp lệ.
    if (idx >= NUM_ULTRASONIC_SENSORS) {
        return;
    }

    // Tạo tham chiếu (reference) "ch" trỏ trực tiếp tới phần tử channels[idx] để viết code gọn hơn và không sao chép struct.
    UltrasonicChannelState& ch = channels[idx];
    // Nếu cảm biến này hiện không được kích hoạt đo (armed == false), bỏ qua ngay mọi nhiễu trên chân ECHO.
    if (!ch.armed) {
        return;
    }

    // Đọc đồng hồ micro-giây phần cứng càng sớm càng tốt để độ sai số thời gian là nhỏ nhất.
    uint32_t now_us = micros();
    // Đọc mức logic hiện tại của chân ECHO (0 = LOW, 1 = HIGH) bằng API mức thấp ESP-IDF gpio_get_level().
    // TẠI SAO không dùng digitalRead()? Vì gpio_get_level() nhanh hơn nhiều và được đảm bảo an toàn trong IRAM ISR.
    int level = gpio_get_level(static_cast<gpio_num_t>(ECHO_PINS[idx]));

    // Nếu chân ECHO đang ở mức HIGH -> đây là CẠNH LÊN (sóng siêu âm vừa phát xong, bắt đầu đếm giờ chờ dội lại).
    if (level != 0) {
        // Chỉ ghi nhận cạnh lên đầu tiên để tránh bị ghi đè nếu có nhiễu nảy xung (bounce).
        if (!ch.rising_seen) {
            ch.rise_us     = now_us;
            ch.rising_seen = true;
        }
    } else {
        // Chân ECHO xuống mức LOW -> đây là CẠNH XUỐNG (sóng siêu âm phản xạ vừa quay về tới cảm biến).
        // Chỉ chấp nhận khi trước đó đã thấy cạnh lên và chưa hoàn thành phép đo.
        if (ch.rising_seen && !ch.echo_ready) {
            // Phép trừ trên kiểu uint32_t không dấu tự động xử lý đúng ngay cả khi bộ đếm micros() bị tràn sau ~71 phút!
            ch.pulse_us   = now_us - ch.rise_us;
            // Bật cờ báo cho updateUltrasonicSensors() biết đã có kết quả đo mới để thu hoạch.
            ch.echo_ready = true;
            // Tắt trạng thái "lên đạn" ngay để chặn mọi xung phản xạ thứ cấp (multi-bounce echo) đến muộn sau đó.
            ch.armed      = false;
        }
    }
}

/*
 * Hàm nội bộ: computeMedian3(float a, float b, float c)
 * - TẠI SAO CẦN: Cảm biến siêu âm HC-SR04 rất hay dính 1 mẫu nhiễu gai (đột ngột báo 3 cm hoặc 400 cm)
 *   do nhiễu điện từ động cơ hoặc sóng phản xạ góc xiên. Lọc trung vị 3 mẫu (chọn số đứng giữa sau khi sắp xếp)
 *   loại bỏ hoàn toàn 100% nhiễu gai đơn lẻ mà KHÔNG làm mờ cạnh dốc như lọc trung bình!
 * - HOẠT ĐỘNG: Dùng mạng sắp xếp (sorting network) tối ưu gồm đúng 3 phép so sánh-hoán đổi để đưa a <= b <= c,
 *   rồi trả về phần tử giữa b. Không cần cấp phát mảng hay gọi hàm sort phức tạp.
 */
static float computeMedian3(float a, float b, float c) {
    // Bước 1: Nếu a > b thì hoán đổi a và b (đảm bảo a <= b).
    if (a > b) { float t = a; a = b; b = t; }
    // Bước 2: Nếu b > c thì hoán đổi b và c (lúc này c chắc chắn là số lớn nhất trong 3 số).
    if (b > c) { float t = b; b = c; c = t; }
    // Bước 3: So sánh lại a và b; sau bước này a <= b <= c, vậy b chắc chắn là trung vị (median).
    if (a > b) { float t = a; a = b; b = t; }
    // Trả về giá trị trung vị b.
    return b;
}

/*
 * Hàm nội bộ: pushSampleToChannel(uint8_t idx, float raw_cm, unsigned long now_ms)
 * - TẠI SAO CẦN: Đưa một mẫu khoảng cách thô vừa đo xong (hoặc kết quả timeout) vào bộ đệm vòng của cảm biến idx,
 *   tính giá trị đã lọc, và cập nhật an toàn (dưới spinlock) sang biến đầu ra filtered_cm.
 * - HOẠT ĐỘNG: Ghi đè vị trí cũ nhất trong median_buf theo chỉ số xoay vòng modulo, tính trung vị (hoặc min khi mới
 *   có 2 mẫu sau reset để phản xạ vật cản nhanh), rồi khóa us_mux để ghi filtered_cm và last_update_ms.
 */
static void pushSampleToChannel(uint8_t idx, float raw_cm, unsigned long now_ms) {
    // Tham chiếu trực tiếp tới kênh cảm biến tương ứng.
    UltrasonicChannelState& ch = channels[idx];
    // Lưu mẫu thô mới vào vị trí hiện tại của bộ đệm vòng.
    ch.median_buf[ch.median_idx] = raw_cm;
    // Tăng chỉ số ghi lên 1 và chia lấy dư (%) cho kích thước cửa sổ (3) để tự quay vòng: 0 -> 1 -> 2 -> 0.
    ch.median_idx = (ch.median_idx + 1) % ULTRASONIC_MEDIAN_WINDOW;
    // Tăng số lượng mẫu hợp lệ đã tích lũy cho tới khi đầy cửa sổ (tối đa = 3).
    if (ch.median_count < ULTRASONIC_MEDIAN_WINDOW) {
        ch.median_count++;
    }

    // Mặc định khi mới có 1 mẫu đầu tiên (median_count == 1): dùng ngay mẫu đó.
    float result_cm = raw_cm;
    if (ch.median_count == 2) {
        // Conservative min with 2 samples for fast obstacle reaction after reset
        // Khi mới có 2 mẫu sau lúc khởi động/reset: chọn giá trị NHỎ HƠN (fminf = float min) theo nguyên tắc an toàn
        // (thà báo gần sớm để kịp phanh còn hơn chậm phản ứng với vật cản ngay trước mũi).
        result_cm = fminf(ch.median_buf[0], ch.median_buf[1]);
    } else if (ch.median_count >= 3) {
        // Khi đã đủ 3 mẫu: tính trung vị 3 mẫu để triệt tiêu hoàn toàn nhiễu gai đơn lẻ.
        result_cm = computeMedian3(ch.median_buf[0], ch.median_buf[1], ch.median_buf[2]);
    }

    // Vào vùng găng (Critical Section) được bảo vệ bởi spinlock us_mux:
    // Đảm bảo task khác gọi getUltrasonicData() sẽ thấy bộ 3 biến (filtered_cm, last_update_ms, has_sample)
    // đồng nhất với nhau (atomic snapshot), không bị đọc nửa cũ nửa mới.
    portENTER_CRITICAL(&us_mux);
    ch.filtered_cm    = result_cm;
    ch.last_update_ms = now_ms;
    ch.has_sample     = true;
    // Thoát vùng găng, nhả spinlock và mở lại ngắt.
    portEXIT_CRITICAL(&us_mux);
}

/*
 * Hàm nội bộ: triggerSensorNonBlocking(uint8_t idx)
 * - TẠI SAO CẦN: Phát xung kích hoạt 10 micro-giây lên chân TRIG của một cảm biến HC-SR04 cụ thể
 *   và bật trạng thái chờ ngắt ISR cho cảm biến đó mà không chờ ECHO quay về.
 * - HOẠT ĐỘNG: Kiểm tra chân ECHO có đang bị kẹt mức HIGH không (bảo vệ chống dây tuột/cảm biến lỗi),
 *   reset cờ ISR và bật armed = true dưới spinlock, sau đó xuất xung vuông 10 us trên chân TRIG rồi thoát ngay.
 */
static void triggerSensorNonBlocking(uint8_t idx) {
    // Tra bảng cấu hình chân TRIG và ECHO của cảm biến số idx từ ESP32PinConfig.h.
    int trig_pin = TRIG_PINS[idx];
    int echo_pin = ECHO_PINS[idx];

    // Guard: if ECHO is already HIGH (stuck or disconnected wire), skip trigger
    // Lớp bảo vệ phần cứng: nếu trước khi phát xung mà chân ECHO đã đang ở mức HIGH (do dây bị hở/nhiễu kéo lên
    // hoặc cảm biến bị treo từ chu kỳ trước), bỏ qua không phát xung để tránh đo sai.
    if (gpio_get_level(static_cast<gpio_num_t>(echo_pin)) != 0) {
        return;
    }

    // Tham chiếu tới cấu trúc trạng thái kênh idx.
    UltrasonicChannelState& ch = channels[idx];
    // Khóa vùng găng khi reset các biến volatile dùng chung với ISR và bật cờ armed = true
    // (đảm bảo ISR không bao giờ đọc phải trạng thái dở dang).
    portENTER_CRITICAL(&us_mux);
    ch.rise_us     = 0;
    ch.pulse_us    = 0;
    ch.rising_seen = false;
    ch.echo_ready  = false;
    ch.armed       = true;
    portEXIT_CRITICAL(&us_mux);

    // Clean 10 us trigger pulse (~0.45 byte duration at 460800 bps -> safe for UART0)
    // Phát xung kích chuẩn theo datasheet HC-SR04: kéo LOW 2 us cho sạch cạnh, nâng HIGH đúng 10 us rồi hạ LOW.
    // Tổng thời gian bận CPU chỉ ~12 us (chưa bằng thời gian truyền nửa byte ở tốc độ 460800 bps của LiDAR,
    // trong khi FIFO phần cứng UART0 chứa được 128 byte) -> hoàn toàn an toàn, không bao giờ gây mất byte LiDAR!
    digitalWrite(trig_pin, LOW);
    delayMicroseconds(2);
    digitalWrite(trig_pin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trig_pin, LOW);

    // Ghi lại mốc thời gian vừa phát xung xong (micro-giây) để kiểm tra timeout nếu không có vật cản phản xạ.
    ping_trigger_us    = micros();
    // Đánh dấu kênh idx đang ở trạng thái chờ nhận echo.
    active_ping_idx    = static_cast<int8_t>(idx);
}

/*
 * Hàm công khai: resetUltrasonicFilter()
 * - TẠI SAO CẦN: Xóa sạch dữ liệu cũ trong cả 3 kênh (ví dụ ngay sau khi khởi tạo hoặc sau khi robot xoay góc lớn).
 * - HOẠT ĐỘNG: Khóa spinlock us_mux, tắt toàn bộ cờ ISR, xóa bộ đếm median và điền sẵn MAX_VALID_DISTANCE_CM
 *   (coi như thông thoáng) vào toàn bộ bộ đệm, sau đó đặt active_ping_idx = -1 (không có ping nào đang chạy).
 */
void resetUltrasonicFilter() {
    // Khóa spinlock vì ta đang thay đổi đồng thời cả biến của ISR (armed/rising_seen/echo_ready) lẫn biến đầu ra.
    portENTER_CRITICAL(&us_mux);
    // Duyệt qua từng cảm biến từ 0 đến NUM_ULTRASONIC_SENSORS - 1 (3 cảm biến).
    for (uint8_t i = 0; i < NUM_ULTRASONIC_SENSORS; i++) {
        channels[i].armed          = false;
        channels[i].rising_seen    = false;
        channels[i].echo_ready     = false;
        channels[i].median_count   = 0;
        channels[i].median_idx     = 0;
        channels[i].filtered_cm    = MAX_VALID_DISTANCE_CM;
        channels[i].last_update_ms = 0;
        channels[i].has_sample     = false;
        // Nạp lại toàn bộ 3 ô trong bộ đệm trung vị về khoảng cách tối đa hợp lệ (không có vật cản).
        for (uint8_t j = 0; j < ULTRASONIC_MEDIAN_WINDOW; j++) {
            channels[i].median_buf[j] = MAX_VALID_DISTANCE_CM;
        }
    }
    // Nhả spinlock.
    portEXIT_CRITICAL(&us_mux);
    // Hủy trạng thái chờ ping hiện tại.
    active_ping_idx = -1;
}

/*
 * Hàm công khai: initUltrasonicSensors()
 * - TẠI SAO CẦN: Thiết lập chân GPIO và đăng ký hàm ngắt ngoài cho 3 cảm biến HC-SR04 khi ESP32 khởi động.
 * - HOẠT ĐỘNG: Reset bộ lọc, đặt các chân TRIG là OUTPUT (mức LOW), ECHO là INPUT, gắn ngắt chế độ CHANGE
 *   (bắt cả cạnh lên lẫn cạnh xuống) bằng attachInterruptArg để truyền chỉ số i vào cùng 1 hàm ISR duy nhất.
 */
void initUltrasonicSensors() {
    // Đảm bảo mọi biến trạng thái và bộ lọc sạch sẽ trước khi kích hoạt ngắt phần cứng.
    resetUltrasonicFilter();

    // Cấu hình lần lượt cả 3 cảm biến (i = 0: Trái, 1: Giữa, 2: Phải).
    for (uint8_t i = 0; i < NUM_ULTRASONIC_SENSORS; i++) {
        // Đặt chân TRIG là ngõ ra và kéo xuống LOW ngay để tránh phát nhầm xung kích lúc khởi động.
        pinMode(TRIG_PINS[i], OUTPUT);
        digitalWrite(TRIG_PINS[i], LOW);
        // Đặt chân ECHO là ngõ vào để đọc tín hiệu phản hồi từ HC-SR04 (qua mạch chia áp 5V -> 3.3V).
        pinMode(ECHO_PINS[i], INPUT);
        // Đăng ký ngắt ngoài có kèm tham số (attachInterruptArg — hàm mở rộng của lõi ESP32 Arduino):
        //   - digitalPinToInterrupt(ECHO_PINS[i]): chuyển số chân GPIO thành số hiệu kênh ngắt tương ứng.
        //   - ultrasonicEchoISR                  : con trỏ hàm xử lý ngắt đặt trong IRAM.
        //   - reinterpret_cast<void*>(static_cast<uintptr_t>(i)): ép chỉ số i (0, 1, 2) thành con trỏ void* để truyền vào ISR,
        //     nhờ đó 3 chân ECHO dùng chung 1 hàm ISR duy nhất mà vẫn biết chính xác cảm biến nào vừa phát ngắt!
        //   - CHANGE                             : kích hoạt ngắt ở CẢ cạnh lên (LOW->HIGH) lẫn cạnh xuống (HIGH->LOW).
        attachInterruptArg(
            digitalPinToInterrupt(ECHO_PINS[i]),
            ultrasonicEchoISR,
            reinterpret_cast<void*>(static_cast<uintptr_t>(i)),
            CHANGE
        );
    }

    // Khởi tạo trạng thái bộ lập lịch xoay vòng từ bước 0 (cảm biến Trái).
    rr_step            = 0;
    active_ping_idx    = -1;
    last_ping_start_ms = 0;
}

/*
 * Hàm công khai: updateUltrasonicSensors()
 * - TẠI SAO CẦN: Đóng vai trò "nhịp tim" vận hành mảng cảm biến siêu âm theo mô hình máy trạng thái không chặn.
 * - HOẠT ĐỘNG gồm 2 pha rõ rệt mỗi lần được gọi:
 *     + Pha 1: Nếu đang có cảm biến chờ echo (active_ping_idx >= 0), kiểm tra xem ISR đã đo xong chưa.
 *       Nếu xong -> đổi pulse_us sang cm rồi nạp vào bộ lọc trung vị.
 *       Nếu quá thời gian ULTRASONIC_TIMEOUT_US mà chưa thấy echo -> tắt armed và coi như không gian trống.
 *     + Pha 2: Nếu không còn cảm biến nào đang chờ echo VÀ đã đủ khoảng nghỉ 35 ms từ lần ping trước ->
 *       kích xung cho cảm biến tiếp theo theo thứ tự L -> R -> C.
 */
void updateUltrasonicSensors() {
    // Lấy mốc thời gian hiện tại theo cả mili-giây (cho lập lịch 35 ms / freshness) và micro-giây (cho timeout echo).
    unsigned long now_ms = millis();
    uint32_t      now_us = micros();

    // 1. Check active ping completion or timeout
    // Pha 1: Kiểm tra xem cảm biến đang phát sóng có hoàn tất đo hoặc hết giờ chờ (timeout) chưa.
    if (active_ping_idx >= 0) {
        // Đổi chỉ số đang hoạt động sang kiểu không dấu uint8_t để truy cập mảng an toàn.
        uint8_t idx = static_cast<uint8_t>(active_ping_idx);
        bool     ready    = false;
        uint32_t pulse_us = 0;

        // Khóa spinlock ngắn gọn để đọc đồng bộ 2 biến volatile do ISR ghi.
        portENTER_CRITICAL(&us_mux);
        ready    = channels[idx].echo_ready;
        pulse_us = channels[idx].pulse_us;
        portEXIT_CRITICAL(&us_mux);

        if (ready) {
            // Công thức tính khoảng cách bằng sóng siêu âm trong không khí (~20°C):
            //   Vận tốc âm thanh ≈ 343 m/s = 0.0343 cm/us.
            //   Vì sóng âm đi từ cảm biến tới vật cản rồi dội ngược về (quãng đường gấp đôi),
            //   nên khoảng cách thực tế = (thời_gian_us * 0.0343) * 0.5.
            float dist_cm = (static_cast<float>(pulse_us) * 0.0343f) * 0.5f;
            // Loại bỏ giá trị ngoài dải đo hợp lệ của HC-SR04 (quá gần < MIN hoặc quá xa > MAX):
            // gán về MAX_VALID_DISTANCE_CM (coi như trống trải / ngoài tầm).
            if (dist_cm < MIN_VALID_DISTANCE_CM || dist_cm > MAX_VALID_DISTANCE_CM) {
                dist_cm = MAX_VALID_DISTANCE_CM;
            }
            // Đưa mẫu vào bộ đệm lọc trung vị 3 mẫu và cập nhật kết quả đã lọc của kênh idx.
            pushSampleToChannel(idx, dist_cm, now_ms);
            // Đánh dấu không còn cảm biến nào đang chờ echo.
            active_ping_idx = -1;
        // Nếu ISR chưa báo xong và thời gian trôi qua từ lúc phát xung >= ULTRASONIC_TIMEOUT_US:
        // (Ép kiểu uint32_t cho phép trừ đảm bảo không bị lỗi tràn bộ đếm micros()).
        } else if (static_cast<uint32_t>(now_us - ping_trigger_us) >= ULTRASONIC_TIMEOUT_US) {
            // Timed out waiting for echo -> treat as clear space
            // Quá thời gian chờ mà không có sóng phản hồi (vật cản ở quá xa hoặc không có vật cản) -> coi như đường thoáng.
            // Tắt cờ armed dưới spinlock để ISR không bất ngờ ghi đè sau khi đã timeout.
            portENTER_CRITICAL(&us_mux);
            channels[idx].armed = false;
            portEXIT_CRITICAL(&us_mux);

            // Nạp giá trị khoảng cách tối đa (đường thoáng) vào bộ lọc trung vị để làm sạch dần bộ đệm.
            pushSampleToChannel(idx, MAX_VALID_DISTANCE_CM, now_ms);
            // Giải phóng trạng thái bận để cho phép kích cảm biến kế tiếp.
            active_ping_idx = -1;
        }
    }

    // 2. Round-robin trigger next sensor every ULTRASONIC_PING_INTERVAL_MS (35 ms)
    // Pha 2: Khi không có cảm biến nào đang chờ echo và đã đủ khoảng cách 35 ms (đủ để sóng âm phản xạ
    // trong phòng tắt hẳn, chống nhiễu xuyên âm), kích phát cảm biến tiếp theo theo thứ tự L -> R -> C.
    if (active_ping_idx < 0 && (now_ms - last_ping_start_ms >= ULTRASONIC_PING_INTERVAL_MS)) {
        // Lấy chỉ số cảm biến cần phát từ bảng PING_ORDER.
        uint8_t next_idx = PING_ORDER[rr_step];
        // Tiến bước lập lịch xoay vòng: 0 -> 1 -> 2 -> 0.
        rr_step = (rr_step + 1) % NUM_ULTRASONIC_SENSORS;
        // Ghi nhớ thời điểm bắt đầu phát xung này để canh đủ 35 ms cho lần sau.
        last_ping_start_ms = now_ms;
        // Phát xung TRIG 10 us không chặn cho cảm biến next_idx.
        triggerSensorNonBlocking(next_idx);
    }
}

/*
 * Hàm công khai: getUltrasonicData()
 * - TẠI SAO CẦN: Cung cấp cho bộ tránh vật cản (ObstacleAvoidance) và Sensor Fusion một ảnh chụp nhất quán,
 *   an toàn đa luồng của cả 3 cảm biến kèm đánh giá độ tươi (fresh) và cờ dừng khẩn cấp độ trễ thấp (emergency_close).
 * - HOẠT ĐỘNG: Khóa spinlock để chép đồng thời 3 kênh vào biến cục bộ "out" (quy đổi cm -> mm), kiểm tra tuổi dữ liệu,
 *   nhả spinlock, điền các trường tiện ích (left_cm, center_cm, right_cm) rồi tính cờ emergency_close.
 */
UltrasonicArrayData getUltrasonicData() {
    // Biến cục bộ trên stack chứa ảnh chụp trả về.
    UltrasonicArrayData out;
    // Mốc thời gian hiện tại dùng để kiểm tra xem dữ liệu của từng cảm biến có quá hạn không.
    unsigned long now_ms = millis();

    // Khóa vùng găng để sao chép nhất quán cả 3 kênh (không bị pushSampleToChannel() xen giữa).
    portENTER_CRITICAL(&us_mux);
    for (uint8_t i = 0; i < NUM_ULTRASONIC_SENSORS; i++) {
        // Đọc khoảng cách đã lọc (đơn vị cm).
        float cm = channels[i].filtered_cm;
        // Quy đổi sang milimet (1 cm = 10 mm) để thống nhất đơn vị với dữ liệu LiDAR.
        out.dist_mm[i]        = cm * 10.0f;
        // Sao chép mốc thời gian cập nhật gần nhất.
        out.last_update_ms[i] = channels[i].last_update_ms;
        // Dữ liệu chỉ được coi là "tươi" (fresh) khi đã từng có mẫu VÀ tuổi dữ liệu <= ULTRASONIC_FRESH_MAX_AGE_MS.
        out.fresh[i]          = channels[i].has_sample &&
                                ((now_ms - channels[i].last_update_ms) <= ULTRASONIC_FRESH_MAX_AGE_MS);
    }
    // Nhả spinlock ngay khi chép xong để giữ thời gian tắt ngắt ngắn nhất có thể.
    portEXIT_CRITICAL(&us_mux);

    // Điền các trường cm tiện lợi bằng cách nhân 0.1f (nhân nhanh hơn phép chia / 10.0f trên vi điều khiển).
    out.left_cm   = out.dist_mm[US_LEFT_IDX]   * 0.1f;
    out.center_cm = out.dist_mm[US_CENTER_IDX] * 0.1f;
    out.right_cm  = out.dist_mm[US_RIGHT_IDX]  * 0.1f;

    // Direct hardware-latency emergency stop bypass (bumper-relative, does not wait for 100 ms LiDAR scan)
    // Cơ chế bỏ qua độ trễ LiDAR (phanh khẩn cấp trực tiếp theo khoảng cách tính từ cản trước):
    //   - center_emerg: cảm biến Giữa còn tươi, giá trị hợp lệ (>= US_FUSION_MIN_MM, lọc nhiễu 0 mm)
    //     và nhỏ hơn ngưỡng khẩn cấp US_EMERGENCY_BUMPER_MM.
    bool center_emerg = out.fresh[US_CENTER_IDX] &&
                        (out.dist_mm[US_CENTER_IDX] >= US_FUSION_MIN_MM) &&
                        (out.dist_mm[US_CENTER_IDX] < US_EMERGENCY_BUMPER_MM);
    //   - left_crit: cảm biến Trái (-60°) phát hiện vật cản cực sát (< US_SIDE_CRIT_BUMPER_MM).
    bool left_crit    = out.fresh[US_LEFT_IDX] &&
                        (out.dist_mm[US_LEFT_IDX] >= US_FUSION_MIN_MM) &&
                        (out.dist_mm[US_LEFT_IDX] < US_SIDE_CRIT_BUMPER_MM);
    //   - right_crit: cảm biến Phải (+60°) phát hiện vật cản cực sát (< US_SIDE_CRIT_BUMPER_MM).
    bool right_crit   = out.fresh[US_RIGHT_IDX] &&
                        (out.dist_mm[US_RIGHT_IDX] >= US_FUSION_MIN_MM) &&
                        (out.dist_mm[US_RIGHT_IDX] < US_SIDE_CRIT_BUMPER_MM);

    // Kích hoạt dừng khẩn cấp khi cảm biến Giữa chạm ngưỡng nguy hiểm HOẶC CẢ HAI bên Trái và Phải đều bị kẹp sát cùng lúc
    // (dùng (left_crit && right_crit) giúp xe vẫn đi lọt qua cạnh bàn/hành lang hẹp một bên mà không phanh giả).
    out.emergency_close = center_emerg || (left_crit && right_crit);
    // Trả về ảnh chụp dữ liệu hoàn chỉnh.
    return out;
}

/*
 * Hàm công khai: isObstacleDetected(float distance_cm, float threshold_cm)
 * - TẠI SAO CẦN: Gom gọn điều kiện kiểm tra "có vật cản trong ngưỡng an toàn" thành 1 hàm dễ đọc.
 * - HOẠT ĐỘNG: Trả về true khi khoảng cách dương (hợp lệ) và nhỏ hơn ngưỡng threshold_cm.
 */
bool isObstacleDetected(float distance_cm, float threshold_cm) {
    return (distance_cm > 0.0f && distance_cm < threshold_cm);
}

/*
 * Hàm công khai: projectUltrasonicTo2D(uint8_t sensor_index, float distance_cm, float& x_cm, float& y_cm)
 * - TẠI SAO CẦN: 3 cảm biến siêu âm gắn lệch góc (-60°, 0°, +60°). Để vẽ bản đồ hoặc tính khoảng cách
 *   ngang/dọc theo khung tọa độ robot, cần chiếu khoảng cách xiên đó sang hai trục vuông góc (x_cm, y_cm).
 * - HOẠT ĐỘNG: Đổi góc lắp cảm biến từ độ sang radian, áp dụng lượng giác cơ bản:
 *     x = d * sin(theta) (lệch ngang: âm bên trái, dương bên phải)
 *     y = d * cos(theta) (khoảng cách thẳng về phía trước).
 */
void projectUltrasonicTo2D(uint8_t sensor_index, float distance_cm, float& x_cm, float& y_cm) {
    // Nếu chỉ số cảm biến không hợp lệ hoặc không phát hiện vật cản (đạt khoảng cách tối đa),
    // trả về điểm mặc định ở xa thẳng phía trước (x = 0, y = MAX_VALID_DISTANCE_CM).
    if (sensor_index >= NUM_ULTRASONIC_SENSORS || distance_cm >= MAX_VALID_DISTANCE_CM) {
        x_cm = 0.0f;
        y_cm = MAX_VALID_DISTANCE_CM;
        return;
    }
    // Chuyển góc gắn cảm biến (độ) sang radian (DEG_TO_RAD = pi / 180 do Arduino định nghĩa sẵn).
    float rad = US_ANGLES_DEG[sensor_index] * DEG_TO_RAD;
    // Thành phần ngang x = d * sin(rad): với góc âm (-60°) -> sin < 0 (bên trái); góc dương (+60°) -> sin > 0 (bên phải).
    x_cm = distance_cm * sinf(rad);
    // Thành phần tiến thẳng y = d * cos(rad): với góc 0° -> cos(0) = 1; với ±60° -> cos(±60°) = 0.5.
    y_cm = distance_cm * cosf(rad);
}
