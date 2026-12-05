/*
 * ============================================================================
 * TỔNG QUAN FILE: src/ESP32_Brain/main.cpp (Chương trình chính Bộ não ESP32-C6)
 * ============================================================================
 * Vai trò trong hệ thống xe robot tự hành Mecanum:
 * - Đây là điểm khởi chạy (entry point: setup() và loop()) của vi điều khiển
 *   DFRobot FireBeetle 2 ESP32-C6 (chip RISC-V 32-bit ĐƠN NHÂN / Single-Core
 *   160 MHz) đóng vai trò "Bộ não cấp cao" (High-Level Brain).
 * - Hệ thống vận hành theo kiến trúc đa nhiệm thời gian thực FreeRTOS với 3 Task
 *   độc lập có mức độ ưu tiên (priority) phân tầng rõ ràng trên 1 nhân CPU:
 *   1. `lidarTask` (Ưu tiên CAO NHẤT = 4): liên tục hút luồng byte tốc độ rất cao
 *      460800 bps từ RPLiDAR C1 qua UART0 để tránh tràn bộ đệm phần cứng 4096 byte.
 *   2. `controlTask` (Ưu tiên TRUNG BÌNH = 2, chạy chính xác 100 Hz = mỗi 10 ms):
 *      là "chủ sở hữu duy nhất" điều phối 3 cảm biến siêu âm HC-SR04 (ngắt ISR),
 *      đọc phản hồi từ Arduino Uno (UART1), lấy ảnh chụp cảm biến, chạy thuật toán
 *      Sensor Fusion + VFH-lite trong `NavigationLogic`, và gửi lệnh vận tốc/xoay
 *      xuống Arduino Uno.
 *   3. `telemetryTask` (Ưu tiên THẤP NHẤT = 1, chạy 10 Hz = mỗi 100 ms): nhận phím
 *      điều khiển debug từ máy tính qua cổng USB-CDC ('p','s','g','z','l','r') và
 *      in dòng log trạng thái hoặc bản đồ radar ASCII ra Serial Monitor.
 * - Đồng bộ giữa các Task (Thread-Safety):
 *   * Do nhiều Task cùng truy cập vùng nhớ chung (`shared_telem`, `pending_ucmds`),
 *     code dùng khóa spinlock `portMUX_TYPE` (`portENTER_CRITICAL` / `portEXIT_CRITICAL`)
 *     để ngăn chặn tranh chấp dữ liệu (race condition) khi FreeRTOS chuyển ngữ cảnh.
 *   * `telemetryTask` KHÔNG gọi thẳng hàm điều khiển `NavigationLogic` hay `Serial1`,
 *     mà chỉ bật cờ bitmask (`UserCmdFlag`) vào `pending_ucmds`; đến chu kỳ 100 Hz
 *     tiếp theo `controlTask` sẽ đọc và thực thi tập trung -> đảm bảo kiến trúc
 *     "một chủ sở hữu duy nhất" (single-owner), cực kỳ an toàn không lo xung đột UART1.
 * ============================================================================
 */

// Nạp thư viện lõi Arduino (Serial, delay(), kiểu chuẩn...)
#include <Arduino.h>
// Nạp thư viện C chuẩn cung cấp hàm `snprintf()` để định dạng chuỗi log an toàn (chống tràn bộ đệm)
#include <stdio.h>
// Nạp thư viện C chuẩn cung cấp hàm `memset()` để xóa sạch (gán 0) vùng nhớ struct
#include <string.h>
// Nạp nhân hệ điều hành thời gian thực FreeRTOS tích hợp sẵn trong ESP-IDF / Arduino-ESP32
#include <freertos/FreeRTOS.h>
// Nạp API quản lý Task của FreeRTOS: xTaskCreate, vTaskDelay, vTaskDelayUntil, vTaskDelete, TickType_t...
#include <freertos/task.h>

// Nạp cấu hình chân GPIO, baudrate, thông số hình học, stack & ưu tiên của 3 FreeRTOS task
#include "ESP32PinConfig.h"
// Nạp định nghĩa giao thức truyền tin UART giữa ESP32-C6 và Arduino Uno
#include "RobotProtocol.h"
// Nạp module điều khiển 3 cảm biến siêu âm HC-SR04 không chặn (non-blocking ISR)
#include "UltrasonicSensor.h"
// Nạp module đọc & giải mã giao thức nhị phân RPLiDAR C1 (72 cung, double-buffer)
#include "LidarSensor.h"
// Nạp module giao tiếp UART1 với Arduino Uno (gửi lệnh vận tốc/xoay, nhận góc Yaw IMU)
#include "ArduinoLink.h"
// Nạp module thuật toán hợp nhất cảm biến, VFH-lite và máy trạng thái điều hướng FSM
#include "NavigationLogic.h"

// ============================================================================
// TRẠNG THÁI CHIA SẺ GIỮA CÁC TASK (ESP32-C6 ĐƠN NHÂN, BẢO VỆ BẰNG SPINLOCK)
// ============================================================================
// ============================================================================
// SHARED INTER-TASK STATE (SINGLE-CORE ESP32-C6, SPINLOCK PROTECTED)
// ============================================================================

/*
 * STRUCT SharedTelemetry: Hộp thư 1 chiều từ controlTask (100 Hz) -> telemetryTask (10 Hz).
 * Tại sao cần struct này?
 * - `controlTask` cập nhật trạng thái mới nhất vào đây 100 lần/giây.
 * - `telemetryTask` sao chép nhanh bản chụp này 10 lần/giây để in ra USB mà không
 *   làm gián đoạn hay khóa lâu vòng lặp điều khiển động cơ.
 */
struct SharedTelemetry {
    // Bản chụp chi tiết của thuật toán điều hướng (trạng thái, khoảng cách 4 phía, góc khe, lệnh PWM...)
    NavDebugSnapshot nav;
    // Bản chụp dữ liệu phản hồi từ Arduino Uno (kết nối sống/chết, chế độ driver, góc Yaw IMU)
    ArduinoTelemetry drv;
    // Cờ báo dữ liệu đã được `controlTask` ghi ít nhất 1 lần (tránh in rác lúc mới khởi động)
    bool             ready;
};

/*
 * ENUM UserCmdFlag: BỘ CỜ BITMASK CHO CÁC PHÍM LỆNH TỪ MÁY TÍNH (USB SERIAL)
 * Tại sao dùng phép dịch bit (1 << n) thay vì đánh số 1, 2, 3, 4, 5?
 * - Phép dịch trái `1 << k` đặt ĐÚNG 1 BIT ở vị trí thứ k lên 1 trong số nhị phân 8-bit:
 *     1 << 0 = 0b00000001 (1)
 *     1 << 1 = 0b00000010 (2)
 *     1 << 2 = 0b00000100 (4)
 *     1 << 3 = 0b00001000 (8)
 *     1 << 4 = 0b00010000 (16)
 * - Nhờ mỗi lệnh chiếm 1 bit riêng biệt, ta có thể dồn NHIỀU lệnh nhấn cùng lúc vào
 *   DUY NHẤT 1 biến `uint8_t pending_ucmds` bằng toán tử OR theo bit (`|=`), và kiểm tra
 *   từng lệnh bằng toán tử AND theo bit (`&`) mà không lệnh nào đè mất lệnh nào!
 */
enum UserCmdFlag : uint8_t {
    // 0b00000000: Không có lệnh nào đang chờ xử lý
    UCMD_NONE          = 0,
    // Bit 0 (giá trị 1): Phím 'p'/'P' -> Đảo trạng thái Tạm dừng <-> Chạy tiếp
    UCMD_TOGGLE_PAUSE  = 1 << 0,
    // Bit 1 (giá trị 2): Phím 's'/'S' -> Dừng khẩn cấp và chuyển sang PAUSED ngay lập tức
    UCMD_FORCE_STOP    = 1 << 1,
    // Bit 2 (giá trị 4): Phím 'g'/'G' -> Cho phép xe chạy tự hành trở lại (RESUMED)
    UCMD_FORCE_GO      = 1 << 2,
    // Bit 3 (giá trị 8): Phím 'z'/'Z' -> Gửi lệnh đặt lại góc Yaw IMU trên Arduino Uno về 0°
    UCMD_ZERO_YAW      = 1 << 3,
    // Bit 4 (giá trị 16): Phím 'l'/'L' -> Bật/tắt chế độ hợp nhất RPLiDAR C1 (so sánh Đa cảm biến vs Chỉ siêu âm)
    UCMD_TOGGLE_LIDAR  = 1 << 4
};

// `static` ở phạm vi toàn cục: giới hạn biến chỉ nhìn thấy trong file main.cpp này (tránh đụng tên file khác).
// `portMUX_TYPE` là kiểu khóa spinlock của FreeRTOS trên ESP32; khởi tạo bằng `portMUX_INITIALIZER_UNLOCKED` (trạng thái mở khóa).
static portMUX_TYPE    shared_mux      = portMUX_INITIALIZER_UNLOCKED;
// Biến toàn cục chứa gói dữ liệu telemetry dùng chung giữa controlTask (ghi) và telemetryTask (đọc).
static SharedTelemetry shared_telem;
// Biến bitmask 8-bit lưu tất cả các cờ phím người dùng vừa bấm chưa được controlTask xử lý.
static uint8_t         pending_ucmds   = UCMD_NONE;
// Cờ yêu cầu in dải radar ASCII 72 ký tự (chỉ dùng nội bộ trong telemetryTask nên không cần spinlock).
static bool            print_radar_req = false;

/*
 * Hàm queueUserCmd: Xếp thêm một cờ lệnh người dùng vào hàng đợi bitmask `pending_ucmds`.
 * Cách hoạt động:
 * - Được gọi từ `telemetryTask` khi người dùng gõ phím trên Serial Monitor.
 * - Dùng vùng găng (critical section) bằng `portENTER_CRITICAL` / `portEXIT_CRITICAL`:
 *   tạm thời khóa chuyển ngữ cảnh/ngắt trong vài nano-giây khi thực hiện phép đọc-sửa-ghi `|=`,
 *   đảm bảo `controlTask` không thể chen ngang vào giữa thao tác và làm mất cờ lệnh.
 */
static void queueUserCmd(uint8_t flag) {
    // Vào vùng găng: khóa spinlock `shared_mux` (truyền địa chỉ bằng toán tử `&`)
    portENTER_CRITICAL(&shared_mux);
    // Phép OR gán theo bit (`|=`): bật bit tương ứng của `flag` lên 1 mà vẫn giữ nguyên các bit lệnh khác
    pending_ucmds |= flag;
    // Rời vùng găng: mở khóa spinlock `shared_mux` ngay lập tức
    portEXIT_CRITICAL(&shared_mux);
}

/*
 * Hàm consumeUserCmds: Đọc toàn bộ cờ lệnh đang chờ và xóa trắng về 0 trong MỘT thao tác nguyên tử (atomic).
 * Tại sao phải đọc và xóa trong cùng 1 critical section?
 * - Nếu đọc trước rồi mới xóa bên ngoài khóa, một lệnh mới vừa đến giữa 2 bước sẽ bị xóa oan!
 */
static uint8_t consumeUserCmds() {
    // Vào vùng găng: khóa spinlock để không Task nào sửa `pending_ucmds` lúc ta đang lấy ra
    portENTER_CRITICAL(&shared_mux);
    // Sao chép toàn bộ mặt nạ bit các lệnh đang chờ vào biến cục bộ `flags`
    uint8_t flags = pending_ucmds;
    // Xóa sạch hàng đợi về UCMD_NONE (0) ngay bên trong khóa để mỗi lệnh chỉ chạy đúng 1 lần
    pending_ucmds = UCMD_NONE;
    // Mở khóa spinlock
    portEXIT_CRITICAL(&shared_mux);
    // Trả về các cờ lệnh vừa lấy được cho `controlTask` xử lý
    return flags;
}

// ============================================================================
// TASK 1 (ƯU TIÊN CAO NHẤT = 4): ĐỌC & GIẢI MÃ LUỒNG UART0 TỪ RPLIDAR C1 (460800 BPS)
// ============================================================================
// ============================================================================
// TASK 1 (HIGHEST PRIORITY): RPLIDAR C1 UART0 STREAM PARSER (460800 BPS)
// ============================================================================
/*
 * Tại sao lidarTask có ưu tiên cao nhất (4) và có giới hạn MAX_BURSTS_BEFORE_YIELD?
 * - RPLiDAR C1 bắn dữ liệu ở tốc độ 460800 baud (~46.080 byte/giây = ~46 byte/ms).
 * - Nếu không hút sớm, bộ đệm RX 4096 byte của UART0 có thể tràn (overflow) làm vỡ gói tin.
 * - Ngược lại, vì ESP32-C6 chỉ có 1 nhân CPU, nếu `lidarTask` chạy vòng `while` mãi không nghỉ
 *   thì sẽ làm "chết đói" (starve) `controlTask` (ưu tiên 2). Do đó ta giới hạn tối đa 4 đợt đọc
 *   rồi chủ động nhường CPU 2 ms bằng `vTaskDelay`.
 * - Cú pháp `void*` với tên tham số `param` bị comment lại: chuẩn chữ ký hàm Task của FreeRTOS yêu cầu nhận 1 con trỏ `void*`
 *   (dù không dùng nên comment tên tham số để trình biên dịch không cảnh báo unused parameter).
 */
static void lidarTask(void* /*param*/) {
    // `constexpr`: hằng số tính ngay lúc biên dịch. Tối đa chạy 4 lượt poll liên tiếp trước khi nhường CPU.
    constexpr uint8_t MAX_BURSTS_BEFORE_YIELD = 4;

    // `for (;;)`: vòng lặp vô hạn chuẩn của mọi FreeRTOS task (một task không bao giờ được tự return).
    for (;;) {
        // Biến đếm số đợt (burst) đọc dữ liệu LiDAR đã chạy trong chu kỳ thức dậy này
        uint8_t bursts = 0;
        // Gọi `pollLidarSensor()` để rút & giải mã byte từ UART0; lặp tiếp nếu vẫn còn nhiều dữ liệu VÀ chưa quá 4 đợt
        while (pollLidarSensor() && bursts < MAX_BURSTS_BEFORE_YIELD) {
            // Tăng bộ đếm số đợt đọc lên 1
            bursts++;
        }
        // Nhường CPU 2 ms (`pdMS_TO_TICKS(2)` đổi 2 mili-giây sang số tick nhịp hệ thống của FreeRTOS).
        // Trong 2 ms, ở tốc độ 460800 bps chỉ có ~92 byte mới đổ về (rất nhỏ so với bộ đệm RX 4096 byte),
        // nên vừa đảm bảo UART0 không bao giờ tràn, vừa nhường đủ thời gian CPU cho controlTask và telemetryTask.
        // 2 ms yield (~92 bytes at 460800 bps vs 4096-byte RX ring buffer)
        // keeps UART0 overflow-free while giving ample CPU to control & telemetry.
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// ============================================================================
// TASK 2 (ƯU TIÊN TRUNG BÌNH = 2, CHẠY 100 HZ): SIÊU ÂM ISR + FUSION + VFH-LITE + UNO
// ============================================================================
// ============================================================================
// TASK 2 (MEDIUM PRIORITY, 100 HZ): ULTRASONIC ISR + FUSION + VFH-LITE + UNO
// ============================================================================
/*
 * Đây là "trái tim điều khiển thời gian thực" của robot, chạy đều đặn mỗi 10 ms (100 Hz).
 * Tại sao dùng `vTaskDelayUntil` thay vì `vTaskDelay`?
 * - `vTaskDelay(10ms)` ngủ ĐÚNG 10 ms SAU KHI làm xong -> nếu tính toán mất 2 ms thì chu kỳ thật là 12 ms (bị trôi nhịp).
 * - `vTaskDelayUntil(&last_wake, 10ms)` tự trừ đi thời gian tính toán để đánh thức đúng mốc t0 + 10ms, t0 + 20ms...
 *   giúp duy trì tần số điều khiển ổn định chính xác 100 Hz!
 */
static void controlTask(void* /*param*/) {
    // Lưu lại mốc thời gian (theo tick FreeRTOS) lúc Task bắt đầu chạy làm mốc cho `vTaskDelayUntil`
    TickType_t last_wake = xTaskGetTickCount();
    // Quy đổi chu kỳ điều khiển `CONTROL_TASK_PERIOD_MS` (10 ms) sang đơn vị tick của FreeRTOS (hằng số `const`)
    const TickType_t period_ticks = pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS);

    // Khai báo `static` bên trong hàm: biến `perception` nằm trên vùng nhớ tĩnh (BSS/DRAM toàn cục)
    // chứ KHÔNG nằm trên ngăn xếp (stack 4096 byte) của Task, tránh nguy cơ tràn stack (stack overflow)
    // vì `PerceptionInput` chứa mảng 72 số float của LiDAR (~300+ byte).
    // Static struct keeps large 72-sector scan off the task stack
    static PerceptionInput perception;

    // Vòng lặp điều khiển vô hạn chạy ở tần số 100 Hz
    for (;;) {
        // BƯỚC 1: Nhận và áp dụng tất cả cờ lệnh người dùng từ USB ngay trong Task duy nhất sở hữu Serial1 & NavigationLogic
        // 1. Apply any USB debug command flags safely inside the single owner of Serial1/Nav
        uint8_t cmds = consumeUserCmds();
        // Kiểm tra bit UCMD_FORCE_STOP (phím 's') bằng phép AND bit `&` (khác 0 nghĩa là bit đó đang bật) -> ưu tiên cao nhất là DỪNG!
        if (cmds & UCMD_FORCE_STOP) {
            // Tạm dừng điều hướng và lập tức gửi lệnh STOP xuống Arduino Uno
            setNavigationPaused(true);
        // Nếu không bấm dừng khẩn cấp mà bấm 'g' (UCMD_FORCE_GO)
        } else if (cmds & UCMD_FORCE_GO) {
            // Tiếp tục cho xe chạy tự hành trở lại
            setNavigationPaused(false);
        // Nếu bấm 'p' (UCMD_TOGGLE_PAUSE)
        } else if (cmds & UCMD_TOGGLE_PAUSE) {
            // Đảo ngược trạng thái hiện tại: đang chạy -> dừng, đang dừng -> chạy (`!` là toán tử phủ định logic)
            setNavigationPaused(!isNavigationPaused());
        }
        // Kiểm tra độc lập phím 'z' (có thể bấm kết hợp với các phím khác trong cùng 10 ms)
        if (cmds & UCMD_ZERO_YAW) {
            // Gửi lệnh qua UART1 yêu cầu Arduino Uno đặt lại góc Yaw của cảm biến IMU về 0.0°
            sendZeroYawCmd();
        }
        // Kiểm tra độc lập phím 'l'
        if (cmds & UCMD_TOGGLE_LIDAR) {
            // Đảo bật/tắt hợp nhất dữ liệu LiDAR (để kiểm thử so sánh chế độ Đa cảm biến vs Chỉ dùng 3 siêu âm)
            setLidarFusionEnabled(!isLidarFusionEnabled());
        }

        // BƯỚC 2: Cập nhật bộ lập lịch xoay vòng 3 cảm biến siêu âm HC-SR04 bằng ngắt phần cứng ISR (KHÔNG dùng pulseIn gây đứng chip)
        // 2. Non-blocking round-robin HC-SR04 ISR scheduler (ZERO pulseIn)
        updateUltrasonicSensors();

        // BƯỚC 3: Đọc hết các gói phản hồi (góc Yaw, trạng thái driver, cờ DONE xoay xong) từ Arduino Uno trên UART1 (Serial1)
        // 3. Drain non-blocking telemetry from Arduino Uno (Serial1)
        pollArduinoLink();

        // BƯỚC 4: Chụp đồng bộ dữ liệu mới nhất từ cả 2 hệ cảm biến vào gói `perception`
        // 4. Snapshot latest sensors (ultrasonic + double-buffered 72-sector LiDAR)
        // Lấy bản chụp dữ liệu 3 siêu âm đã lọc trung vị
        perception.us = getUltrasonicData();
        // Lấy bản chụp 72 cung LiDAR từ cơ chế đệm kép (double-buffer) để không bị rách khung hình khi lidarTask đang ghi
        getLidarScanSnapshot(perception.lidar);

        // BƯỚC 5: Chạy thuật toán Hợp nhất cảm biến (Conservative Minimum Fusion) + làm phồng bất đối xứng + VFH-lite + FSM điều hướng
        // 5. Run Conservative Minimum Fusion + VFH-lite obstacle avoidance
        // Hàm này đồng thời gửi lệnh vận tốc/xoay sang Arduino Uno và trả về gói chẩn đoán `nav`
        NavDebugSnapshot nav = updateNavigation(perception);
        // Lấy bản chụp trạng thái mới nhất của Arduino Uno để đính kèm vào gói telemetry
        ArduinoTelemetry drv = getArduinoTelemetry();

        // BƯỚC 6: Đăng tải bản chụp trạng thái mới nhất vào biến chung `shared_telem` cho telemetryTask (10 Hz) đọc
        // 6. Publish snapshot for low-priority 10 Hz telemetryTask
        // Khóa spinlock để đảm bảo telemetryTask không đọc phải dữ liệu nửa cũ nửa mới (torn read)
        portENTER_CRITICAL(&shared_mux);
        // Ghi bản chụp điều hướng
        shared_telem.nav   = nav;
        // Ghi bản chụp từ Arduino Uno
        shared_telem.drv   = drv;
        // Đánh dấu dữ liệu đã sẵn sàng để in ra Serial Monitor
        shared_telem.ready = true;
        // Mở khóa spinlock
        portEXIT_CRITICAL(&shared_mux);

        // Ngủ chính xác cho đến mốc thời gian tiếp theo (mỗi 10 ms -> đúng 100 Hz) và tự động cập nhật lại `last_wake`
        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

// ============================================================================
// TASK 3 (ƯU TIÊN THẤP NHẤT = 1, CHẠY 10 HZ): LOG USB-CDC & NHẬN PHÍM ĐIỀU KHIỂN
// ============================================================================
// ============================================================================
// TASK 3 (LOWEST PRIORITY, 10 HZ): USB-CDC TELEMETRY & INTERACTIVE DEBUG KEYS
// ============================================================================

/*
 * Hàm handleUsbDebugCommands: Đọc từng ký tự người dùng gửi từ PC qua Serial Monitor.
 * Cách hoạt động:
 * - Chạy vòng `while (Serial.available() > 0)` để xử lý sạch tất cả ký tự đang nằm trong bộ đệm nhận USB.
 * - Hỗ trợ cả chữ thường lẫn chữ HOA (`'p' || 'P'`).
 * - Chỉ đẩy cờ vào `queueUserCmd()` (trừ phím 'r' in radar chạy trực tiếp ngay trong telemetryTask).
 */
static void handleUsbDebugCommands() {
    // Lặp chừng nào cổng USB Serial vẫn còn ít nhất 1 byte chưa đọc
    while (Serial.available() > 0) {
        // Đọc 1 byte từ bộ đệm USB (trả về kiểu int) và ép kiểu an toàn sang `char` bằng `static_cast<char>`
        char ch = static_cast<char>(Serial.read());
        // Phím 'p' hoặc 'P': đảo Tạm dừng <-> Chạy tiếp
        if (ch == 'p' || ch == 'P') {
            queueUserCmd(UCMD_TOGGLE_PAUSE);
            Serial.println("[CMD] Toggle Pause/Resume requested.");
        // Phím 's' hoặc 'S': dừng khẩn cấp (Emergency Stop) và khóa ở trạng thái PAUSED
        } else if (ch == 's' || ch == 'S') {
            queueUserCmd(UCMD_FORCE_STOP);
            Serial.println("[CMD] EMERGENCY STOP & PAUSED.");
        // Phím 'g' hoặc 'G': ra lệnh xuất phát / tiếp tục chạy tự hành
        } else if (ch == 'g' || ch == 'G') {
            queueUserCmd(UCMD_FORCE_GO);
            Serial.println("[CMD] GO / RESUMED.");
        // Phím 'z' hoặc 'Z': yêu cầu Arduino Uno reset góc Yaw IMU về 0°
        } else if (ch == 'z' || ch == 'Z') {
            queueUserCmd(UCMD_ZERO_YAW);
            Serial.println("[CMD] Requested Arduino IMU Yaw zero.");
        // Phím 'l' hoặc 'L': bật/tắt sử dụng LiDAR trong sensor fusion
        } else if (ch == 'l' || ch == 'L') {
            queueUserCmd(UCMD_TOGGLE_LIDAR);
            Serial.println("[CMD] Toggled RPLiDAR C1 sensor fusion (Multisensor <-> US-Only).");
        // Phím 'r' hoặc 'R': bật cờ yêu cầu in 1 lần dải bản đồ radar ASCII 360° ra màn hình
        } else if (ch == 'r' || ch == 'R') {
            print_radar_req = true;
        }
    }
}

/*
 * Hàm printPolarRadarStrip: Vẽ bản đồ radar 360° dạng 1 dòng chữ ASCII (72 ký tự = 72 cung x 5°).
 * Cách đọc trên Serial Monitor:
 * - Cột 0 là góc -180° (sau lưng), cột 18 là -90° (bên trái), cột 36 ở chính giữa là 0° (thẳng trước), cột 54 là +90° (bên phải).
 * - Ký hiệu mức độ gần (tính từ tâm LiDAR):
 *     '#' : Rất nguy hiểm (< D_STOP_MM = 360 mm, tương đương < 20 cm từ cản trước)
 *     '!' : Gần (< 650 mm = 65 cm)
 *     ':' : Trong vùng cảnh báo tránh (< D_AVOID_MM = 960 mm = 96 cm)
 *     '.' : Thoáng (>= 960 mm)
 */
static void printPolarRadarStrip() {
    // Mảng tĩnh lưu bản sao 72 khoảng cách đã hợp nhất (đơn vị mm) để không tốn stack
    static float sec_mm[LIDAR_NUM_SECTORS];
    // Chuỗi ký tự tĩnh dài 72 + 1 = 73 byte (thêm 1 byte cuối cho ký tự kết thúc chuỗi '\0' của C)
    static char  bar[LIDAR_NUM_SECTORS + 1];
    // Gọi hàm an toàn thread-safe của NavigationLogic để copy 72 cung gần nhất vào `sec_mm`
    getLastFusedSectorsMm(sec_mm);

    // Compact 72-char polar bar (LiDAR-center distances): idx 0 = -180 deg, idx 36 = 0 deg (front)
    // Legend: '#' < D_STOP (36cm / 20cm bumper), '!' < 65cm, ':' < D_AVOID (96cm), '.' clear
    // Duyệt qua toàn bộ 72 cung từ i = 0 (-180°) đến i = 71 (+175°)
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        // Lấy khoảng cách đo được (mm) tại cung thứ i
        float d = sec_mm[i];
        // Nếu gần hơn ngưỡng dừng nguy hiểm (< 360 mm) -> ký tự '#'
        if (d < D_STOP_MM)       bar[i] = '#';
        // Nếu gần hơn 650 mm (65 cm) -> ký tự '!'
        else if (d < 650.0f)     bar[i] = '!';
        // Nếu nằm trong vùng bắt đầu tránh (< 960 mm) -> ký tự ':'
        else if (d < D_AVOID_MM) bar[i] = ':';
        // Ngược lại đường thoáng -> ký tự '.'
        else                     bar[i] = '.';
    }
    // Đặt ký tự null-terminator '\0' ở cuối mảng để `Serial.println(bar)` biết điểm dừng chuỗi
    bar[LIDAR_NUM_SECTORS] = '\0';

    // In tiêu đề chú giải các ký hiệu và thước đo góc tương ứng ngay dưới thanh radar
    Serial.println("[RADAR -180..0..+175 deg] (#<36cm !<65cm :<96cm .clear | LiDAR center)");
    Serial.print("  ");
    Serial.println(bar);
    Serial.println("  ^                 ^                 ^                 ^");
    Serial.println(" -180              -90                0                +90");
}

/*
 * Hàm telemetryTask: Task ưu tiên thấp nhất (1), chạy đều đặn 10 Hz (mỗi 100 ms).
 * Nhiệm vụ:
 * 1. Đọc phím điều khiển từ máy tính qua USB.
 * 2. Kiểm tra bộ đệm gửi USB-CDC có rảnh >= 96 byte hay không (tránh bị treo/block nếu xe chạy
 *    bằng pin mà KHÔNG cắm cáp USB vào máy tính!).
 * 3. Định dạng gọn 1 dòng telemetry đầy đủ (trạng thái, khoảng cách 4 phía, siêu âm, LiDAR,
 *    góc khe VFH, trạng thái Uno + góc Yaw, và lệnh vận tốc/góc xoay) rồi in ra Serial.
 */
static void telemetryTask(void* /*param*/) {
    // Mốc thời gian bắt đầu chu kỳ cho `vTaskDelayUntil`
    TickType_t last_wake = xTaskGetTickCount();
    // Chu kỳ 100 ms (`TELEMETRY_TASK_PERIOD_MS`) đổi sang số tick FreeRTOS -> tần số 10 Hz
    const TickType_t period_ticks = pdMS_TO_TICKS(TELEMETRY_TASK_PERIOD_MS);
    // Bộ đệm chuỗi tĩnh 224 byte để `snprintf` ghép toàn bộ dòng log trước khi xuất 1 lần
    static char line[224];

    // Vòng lặp vô hạn của telemetryTask
    for (;;) {
        // Kiểm tra xem có phím điều khiển nào được gửi từ PC không
        handleUsbDebugCommands();

        // Bảo vệ chống treo cổng USB-CDC trên ESP32-C6: nếu không mở Serial Monitor trên PC,
        // bộ đệm TX USB sẽ đầy; chỉ in khi còn trống tối thiểu 96 byte (`availableForWrite() >= 96`).
        // Guard against USB-CDC blocking if PC Serial Monitor is not connected
        if (Serial.availableForWrite() >= 96) {
            // Nếu người dùng vừa bấm phím 'r', reset cờ và in thanh radar ASCII 360°
            if (print_radar_req) {
                print_radar_req = false;
                printPolarRadarStrip();
            }

            // Tạo bản sao cục bộ `snap` rồi copy nhanh từ `shared_telem` trong vùng găng spinlock
            // (giúp giữ khóa cực ngắn, không bao giờ giữ khóa trong lúc chạy `snprintf` hay `Serial.println`!)
            SharedTelemetry snap;
            portENTER_CRITICAL(&shared_mux);
            snap = shared_telem;
            portEXIT_CRITICAL(&shared_mux);

            // Chỉ in log khi `controlTask` đã cập nhật ít nhất 1 khung hình hợp lệ
            if (snap.ready) {
                // Lấy thông tin sức khỏe LiDAR (trạng thái kết nối, tần số quét Hz, số điểm/vòng, số lần resync)
                LidarDiagnostics ld = getLidarDiagnostics();
                // Tạo tham chiếu hằng (`const ...&`) để truy cập ngắn gọn vào `snap.nav` và `snap.drv` mà không tốn công copy thêm
                const NavDebugSnapshot& nav = snap.nav;
                const ArduinoTelemetry& drv = snap.drv;

                // Biến lưu số ký tự mà `snprintf` đã ghi vào mảng `line`
                int n = 0;
                // Nếu xe đang ở trạng thái xoay tại chỗ theo IMU -> cuối dòng in `ROT=<góc độ>`
                if (nav.state == NAV_ROTATING) {
                    // `snprintf` ghép chuỗi định dạng vào `line`, tối đa `sizeof(line)` byte (chống tràn bộ đệm):
                    // [%-9s]: tên trạng thái căn trái 9 ký tự; %.0f: số thực làm tròn nguyên; %.1f: 1 số lẻ; %u/%lu: nguyên không dấu
                    n = snprintf(
                        line, sizeof(line),
                        "[%-9s] F=%.0f L=%.0f R=%.0f B=%.0fcm | US(%.0f,%.0f,%.0f)%s | "
                        "LiDAR=%s(%.1fHz,%up,rs=%lu)%s | Gap=%.0f | Uno=%s(%c,Y=%.1f) | ROT=%.0f",
                        navStateToString(nav.state),
                        nav.eff_center_cm, nav.eff_left_cm, nav.eff_right_cm, nav.eff_rear_cm,
                        nav.us_left_cm, nav.us_center_cm, nav.us_right_cm,
                        // Toán tử 3 ngôi (`điều_kiện ? nếu_đúng : nếu_sai`): gắn chữ "!EMERG" nếu siêu âm báo khẩn cấp
                        nav.us_emergency ? "!EMERG" : "",
                        lidarStateToString(ld.state), ld.scan_hz,
                        static_cast<unsigned>(ld.last_valid_points),
                        static_cast<unsigned long>(ld.resync_count),
                        nav.lidar_used ? "[ON]" : "[OFF]",
                        nav.target_gap_deg,
                        drv.link_alive ? "OK" : "NO", drv.driver_mode, drv.yaw_deg,
                        nav.cmd_rot_deg
                    );
                // Các trạng thái còn lại -> cuối dòng in bộ vận tốc Mecanum `V=(vx,vy,omega)`
                } else {
                    n = snprintf(
                        line, sizeof(line),
                        "[%-9s] F=%.0f L=%.0f R=%.0f B=%.0fcm | US(%.0f,%.0f,%.0f)%s | "
                        "LiDAR=%s(%.1fHz,%up,rs=%lu)%s | Gap=%.0f | Uno=%s(%c,Y=%.1f) | V=(%d,%d,%d)",
                        navStateToString(nav.state),
                        nav.eff_center_cm, nav.eff_left_cm, nav.eff_right_cm, nav.eff_rear_cm,
                        nav.us_left_cm, nav.us_center_cm, nav.us_right_cm,
                        nav.us_emergency ? "!EMERG" : "",
                        lidarStateToString(ld.state), ld.scan_hz,
                        static_cast<unsigned>(ld.last_valid_points),
                        static_cast<unsigned long>(ld.resync_count),
                        nav.lidar_used ? "[ON]" : "[OFF]",
                        nav.target_gap_deg,
                        drv.link_alive ? "OK" : "NO", drv.driver_mode, drv.yaw_deg,
                        nav.cmd_vx, nav.cmd_vy, nav.cmd_omega
                    );
                }

                // Nếu `snprintf` định dạng thành công (n > 0) thì gửi cả dòng ra cổng USB Serial
                if (n > 0) {
                    Serial.println(line);
                }
            }
        }

        // Ngủ đến đúng mốc chu kỳ 100 ms tiếp theo (duy trì chính xác 10 Hz)
        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

// ============================================================================
// HÀM ARDUINO SETUP & LOOP (ESP32-C6 ĐƠN NHÂN: CHỈ DÙNG xTaskCreate())
// ============================================================================
// ============================================================================
// ARDUINO SETUP & LOOP (ESP32-C6 SINGLE-CORE: xTaskCreate() ONLY)
// ============================================================================

/*
 * Hàm setup(): Chạy đúng 1 lần khi ESP32-C6 cấp nguồn hoặc nhấn Reset.
 * Nhiệm vụ: khởi động USB debug, in bảng sơ đồ đấu dây & phím tắt, khởi tạo 4 phân hệ
 * phần cứng/thuật toán, rồi tạo 3 FreeRTOS Task chạy song song.
 */
void setup() {
    // Khởi động cổng USB-CDC Serial ở tốc độ baud cấu hình (115200 bps) để giao tiếp với PC
    Serial.begin(DEBUG_SERIAL_BAUD);
    // Đợi ngắn 400 ms lúc mới boot cho giao tiếp USB-CDC ổn định trước khi in banner khởi động
    delay(400);

    // In thông tin phiên bản firmware, sơ đồ đấu dây UART0/UART1, chân siêu âm và danh sách phím tắt
    Serial.println("====================================================================");
    Serial.println("  FireBeetle 2 ESP32-C6 Brain: RPLiDAR C1 + 3x ISR HC-SR04 VFH-lite ");
    Serial.println("====================================================================");
    Serial.println("MCU           : ESP32-C6 Single-Core RISC-V 160 MHz (xTaskCreate)");
    Serial.println("RPLiDAR UART0 : RX=GPIO17 (Yellow TX) | TX=GPIO16 (Green RX) @ 460800");
    Serial.println("Arduino UART1 : RX=GPIO4  (Uno D4 TX) | TX=GPIO5  (Uno D7 RX) @ 19200");
    Serial.println("Ultrasonics   : L=(3,2) -60deg | C=(18,6) 0deg | R=(19,20) +60deg (ISR)");
    Serial.println("USB Keys      : [p]=Pause [s]=Stop [g]=Go [z]=ZeroYaw [l]=LiDAR On/Off [r]=Radar");

    // Xóa sạch toàn bộ vùng nhớ struct `shared_telem` về 0 (`ready = false`) trước khi khởi chạy các Task
    memset(&shared_telem, 0, sizeof(shared_telem));

    // Khởi tạo chân TRIG/ECHO và gắn ngắt phần cứng (ISR) cho 3 cảm biến siêu âm HC-SR04
    initUltrasonicSensors();
    // Khởi tạo cổng UART1 (Serial1 @ 19200 bps) nối với Arduino Uno
    initArduinoLink();
    // Khởi tạo cổng UART0 (Serial0 @ 460800 bps, bộ đệm RX 4096 byte) và quy trình khởi động RPLiDAR C1
    initLidarSensor();
    // Khởi tạo trạng thái ban đầu của bộ điều hướng tự hành (NAV_WAIT_DRIVER) và mảng 72 cung
    initNavigation();

    // Khởi chạy 3 FreeRTOS Task bằng `xTaskCreate()` (TUYỆT ĐỐI không dùng `xTaskCreatePinnedToCore(..., 1)`
    // vì ESP32-C6 chỉ có duy nhất 1 nhân RISC-V là Core 0, ghim vào Core 1 sẽ gây lỗi crash!).
    // Tham số xTaskCreate(hàm_task, tên_debug, kích_thước_stack_byte, tham_số_truyền_vào, độ_ưu_tiên, con_trỏ_nhận_handle):
    // Launch FreeRTOS tasks strictly with xTaskCreate() (ESP32-C6 has no Core 1)
    xTaskCreate(lidarTask,     "LidarTask",     TASK_STACK_LIDAR,     nullptr, TASK_PRIO_LIDAR,     nullptr);
    xTaskCreate(controlTask,   "ControlTask",   TASK_STACK_CONTROL,   nullptr, TASK_PRIO_CONTROL,   nullptr);
    xTaskCreate(telemetryTask, "TelemetryTask", TASK_STACK_TELEMETRY, nullptr, TASK_PRIO_TELEMETRY, nullptr);
}

/*
 * Hàm loop(): Vòng lặp mặc định của framework Arduino (chạy trong `loopTask` mặc định).
 * - Vì toàn bộ công việc đã được chia gọn cho 3 FreeRTOS Task chuyên biệt ở trên,
 *   ta gọi `vTaskDelete(nullptr)` (`nullptr` nghĩa là "chính Task đang gọi") để tự hủy `loopTask`,
 *   thu hồi lại ~8 KB RAM stack và tránh CPU phải tốn nhịp chuyển ngữ cảnh vào một vòng loop rỗng.
 */
void loop() {
    // All work runs in dedicated FreeRTOS tasks; remove default loopTask to free RAM.
    vTaskDelete(nullptr);
}
