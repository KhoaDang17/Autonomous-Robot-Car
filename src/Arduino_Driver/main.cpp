// ============================================================================
// TỔNG QUAN FILE: src/Arduino_Driver/main.cpp
// ============================================================================
// Vai trò trong hệ thống Arduino Uno Driver:
//   Đây là chương trình chính (chứa 2 hàm bắt buộc của Arduino là `setup()` và
//   `loop()`) chạy trên vi điều khiển **Arduino Uno (ATmega328P, 16 MHz, 2 KB SRAM)**.
//   Trong kiến trúc 2 vi điều khiển của xe robot tự hành:
//     - ESP32-C6 đóng vai trò "Bộ não" (đọc LiDAR 2D, xử lý thuật toán tránh vật
//       cản / điều hướng và gửi lệnh cấp cao xuống Uno).
//     - Arduino Uno đóng vai trò "Bộ lái động cơ thời gian thực (Driver)":
//       chạy vòng điều khiển 100 Hz đọc Grove IMU 9-DOF, trộn động học 4 bánh
//       Mecanum (qua mạch STC8), giữ hướng thẳng PD, xoay góc vòng kín và phản
//       hồi trạng thái về ESP32-C6.
//
// File này hỗ trợ 4 chế độ chạy (chọn bằng macro `ACTIVE_RUN_MODE` lúc biên dịch):
//   1. MODE_IMU_CALIBRATE (1): Tắt động cơ; xoay tay xe 360° trên sàn phẳng để
//      tính các hằng số hiệu chuẩn từ kế AK09918 (Hard-Iron offset & bán kính).
//   2. MODE_DEMO_LOOP (2): Tự động lặp bài chạy thử 6 động tác (tiến, lùi, trượt
//      phải/trái 30 cm, xoay phải/trái 90°) có IMU giữ hướng.
//   3. MODE_SERIAL_TEST (3): Điều khiển tương tác trực tiếp bằng gõ lệnh qua
//      Serial Monitor USB (F, B, SR, SL, TR, TL, IMU, ZERO, DEMO, STOP, HELP).
//   4. MODE_UART_CONTROL (4 - Mặc định sản phẩm): Nhận lệnh ASCII qua UART
//      SoftwareSerial (chân D7 RX / D4 TX @ 19200 bps) từ ESP32-C6 với các gói
//      tin `V,`, `R,`, `S`, `Z`, `H`; có watchdog an toàn 600 ms tự dừng xe khi
//      mất liên lạc; chạy vòng điều khiển 100 Hz không chặn và gửi telemetry
//      `ST,...` 5 Hz + `DONE,R,...` về lại ESP32-C6.
// ============================================================================

// Thư viện lõi Arduino (Serial, millis, micros, pinMode, constrain, F(...),...).
#include <Arduino.h>
// Thư viện Hardware I2C của Arduino Uno (chân A4 = SDA, A5 = SCL) dùng cho cảm biến Grove IMU.
#include <Wire.h>
// Thư viện giả lập cổng UART bằng phần mềm trên bất kỳ chân digital nào (ở đây dùng D7 RX / D4 TX)
// để tránh xung đột với cổng Hardware Serial (D0/D1) đang nối với chip USB nạp code & debug PC.
#include <SoftwareSerial.h>
// Thư viện chuẩn C cung cấp các hàm chuyển chuỗi ký tự sang số: `atoi`, `atol`, `atof`.
#include <stdlib.h>
// Thư viện chuẩn C cung cấp các hàm thao tác chuỗi kiểu C (C-string): `strtok`, `strcasecmp`.
#include <string.h>

// Nạp cấu hình chân cắm, tham số PID/PD, tốc độ hiệu chuẩn và hằng số thời gian của Arduino Uno.
#include "ArduinoPinConfig.h"
// Nạp định nghĩa giao thức gói tin UART giữa ESP32-C6 và Arduino Uno (`INTER_MCU_UART_BAUD`, ký tự mode...).
#include "RobotProtocol.h"
// Nạp giao diện điều khiển chuyển động 4 bánh Mecanum (blocking + non-blocking 100 Hz).
#include "CarMotion.h"
// Nạp giao diện đọc/lọc/reset góc hướng từ cảm biến Grove IMU 9-DOF.
#include "ImuHeading.h"

// ============================================================================
// RUN MODE SELECTOR (CHANGE ACTIVE_RUN_MODE AND RE-UPLOAD AS NEEDED)
// ============================================================================
// BỘ CHỌN CHẾ ĐỘ HOẠT ĐỘNG (ĐỔI `ACTIVE_RUN_MODE` RỒI NẠP LẠI CODE KHI CẦN)
// ============================================================================
// `#define` là chỉ thị tiền xử lý (preprocessor macro): thay thế văn bản trước khi biên dịch.
// Nhờ dùng `#if ACTIVE_RUN_MODE == ...`, trình biên dịch CHỈ biên dịch code của đúng 1 chế độ,
// giúp tiết kiệm tối đa bộ nhớ Flash (32 KB) và SRAM (2 KB) hạn chế của Arduino Uno.
#define MODE_IMU_CALIBRATE 1  // Motors OFF: spin car 360 deg by hand to get AK09918 min/max
// Chế độ 1: Động cơ tắt hẳn; người dùng xoay xe bằng tay đủ 360° để thu min/max của la bàn AK09918.
#define MODE_DEMO_LOOP     2  // Repeats closed-loop demo sequence continuously
// Chế độ 2: Chạy lặp vô hạn chu trình trình diễn 6 động tác vòng kín có IMU hỗ trợ.
#define MODE_SERIAL_TEST   3  // Interactive Serial Monitor command prompt
// Chế độ 3: Nhận lệnh văn bản trực tiếp từ Serial Monitor trên máy tính để kiểm thử từng động tác.
#define MODE_UART_CONTROL  4  // Production mode: ESP32-C6 Brain over UART (D0 RX / D1 TX)
// Chế độ 4 (sản phẩm): Nhận lệnh từ bộ não ESP32-C6 qua liên kết UART (thực tế nối SoftwareSerial D7 RX / D4 TX).

// `#ifndef ACTIVE_RUN_MODE`: nếu chưa được định nghĩa ở nơi khác (ví dụ cờ `-DACTIVE_RUN_MODE=3`
// trong `platformio.ini`), thì mặc định chọn `MODE_UART_CONTROL` (chế độ chạy thật với ESP32-C6).
#ifndef ACTIVE_RUN_MODE
#define ACTIVE_RUN_MODE    MODE_UART_CONTROL
#endif

// ============================================================================
// DEFAULT TEST PARAMETERS (FOR MODES 1..3)
// ============================================================================
// THAM SỐ THỬ NGHIỆM MẶC ĐỊNH (DÙNG CHO CHẾ ĐỘ 1..3 VÀ PWM MẶC ĐỊNH CỦA LỆNH R)
// ============================================================================
// CÚ PHÁP `constexpr` (C++11): khai báo hằng số có kiểu dữ liệu rõ ràng và được tính ngay lúc
// biên dịch (compile-time constant) — vừa an toàn kiểu hơn `#define`, vừa KHÔNG tốn SRAM!

// Mức xung PWM mặc định (100/255 ≈ 39% công suất) khi thử nghiệm hoặc khi lệnh không ghi PWM.
constexpr uint8_t       DEFAULT_TEST_PWM = 100;
// Quãng đường di chuyển mẫu trong bài Demo (30.0 cm).
constexpr float         DEMO_DIST_CM     = 30.0f;
// Góc xoay mẫu trong bài Demo (90.0 độ).
constexpr float         DEMO_ROTATE_DEG  = 90.0f;
// Thời gian nghỉ giữa các bước trong bài Demo (800 ms = 0.8 giây) để quan sát góc Yaw.
constexpr unsigned long STEP_PAUSE_MS    = 800;
// Thời gian nghỉ giữa 2 chu kỳ Demo liên tiếp (3000 ms = 3 giây).
constexpr unsigned long CYCLE_PAUSE_MS   = 3000;

// Khối hàm tiện ích in log & chạy Demo này CHỈ được biên dịch ở các chế độ 1, 2, 3
// (khi `ACTIVE_RUN_MODE != MODE_UART_CONTROL`) nhằm giữ firmware chế độ sản phẩm thật gọn nhẹ.
#if ACTIVE_RUN_MODE != MODE_UART_CONTROL
// TẠI SAO CẦN: In nhanh toàn bộ trạng thái cảm biến IMU (góc Yaw, vận tốc góc Gyro Z, góc từ kế,
//   cường độ từ trường ngang B_xy và cờ từ trường sạch) lên Serial Monitor để kiểm tra/debug.
// HOẠT ĐỘNG: Lấy bản sao `ImuState` hiện tại rồi in từng trường; dùng macro `F("...")` cho mọi
//   chuỗi cố định để lưu chúng trong bộ nhớ Flash (PROGMEM) thay vì chiếm dụng 2 KB SRAM của Uno!
static void printImuSnapshot() {
    // Lấy trạng thái mới nhất của bộ lọc IMU đang lưu trong RAM.
    ImuState st = getImuState();
    // `F("...")` báo trình biên dịch cất chuỗi vào Flash thay vì sao chép lên SRAM lúc khởi động.
    Serial.print(F("IMU ready="));
    // Toán tử 3 ngôi: nếu `st.imu_ready` đúng thì in "YES", sai thì in "NO".
    Serial.print(st.imu_ready ? F("YES") : F("NO"));
    Serial.print(F(" | Yaw="));
    // Tham số thứ 2 (`1`) của `Serial.print(float, 1)` quy định in 1 chữ số sau dấu thập phân.
    Serial.print(st.yaw_deg, 1);
    Serial.print(F(" deg | Gz="));
    // In vận tốc góc trục Z hiện tại (đơn vị độ/giây - dps).
    Serial.print(st.gyro_z_dps, 1);
    Serial.print(F(" dps | MagYaw="));
    // In góc hướng thô đo từ la bàn số AK09918 (độ).
    Serial.print(st.mag_yaw_deg, 1);
    Serial.print(F(" deg | B_xy="));
    // In cường độ từ trường ngang `B_xy` (micro-Tesla - uT) để kiểm tra nhiễu sắt/động cơ.
    Serial.print(st.mag_field_ut, 1);
    Serial.print(F(" uT | Clean="));
    // `println` giống `print` nhưng tự động xuống dòng (`\r\n`) ở cuối.
    Serial.println(st.mag_clean ? F("YES") : F("NO"));
}

// TẠI SAO CẦN: Khi cần tạm dừng xe giữa các bước Demo mà KHÔNG dùng `delay()`, bởi vì `delay()`
//   sẽ làm ngừng việc đọc IMU 100 Hz khiến bộ lọc Yaw bị gián đoạn.
// HOẠT ĐỘNG: Lặp trong `pause_ms` mili-giây bằng `millis()`, cứ mỗi 10 ms (`CONTROL_LOOP_PERIOD_US`)
//   lại tính `dt` và gọi `updateImuHeading(dt)` để góc Yaw luôn được cập nhật mượt mà.
static void pauseWithImuTracking(unsigned long pause_ms) {
    // Mốc thời điểm bắt đầu nghỉ (ms).
    unsigned long start_ms = millis();
    // Mốc thời điểm đọc IMU gần nhất (us).
    unsigned long prev_us  = micros();
    // Chờ cho đủ khoảng thời gian `pause_ms`.
    while (millis() - start_ms < pause_ms) {
        // Đọc thời gian hiện tại (micro-giây).
        unsigned long now_us = micros();
        // Nếu đã trôi qua ít nhất 1 chu kỳ 100 Hz (10.000 us = 10 ms)...
        if (now_us - prev_us >= CONTROL_LOOP_PERIOD_US) {
            // Đổi hiệu micro-giây sang giây (`dt`) bằng cách nhân $10^{-6}$.
            float dt = static_cast<float>(now_us - prev_us) * 1e-6f;
            // Cập nhật lại mốc thời gian cho nhịp sau.
            prev_us = now_us;
            // Cập nhật bộ lọc IMU trong lúc xe đang đứng nghỉ.
            updateImuHeading(dt);
        }
    }
}

// TẠI SAO CẦN: Gói gọn quy trình lặp đi lặp lại của mỗi bước trong bài Demo:
//   in tên động tác + góc đầu -> chạy hàm di chuyển -> in góc cuối -> nghỉ có theo dõi IMU.
// CÚ PHÁP NÂNG CAO CHO NGƯỜI MỚI:
//   - `const char* label`: con trỏ trỏ tới chuỗi ký tự hằng (không được sửa nội dung chuỗi).
//   - `void (*move_fn)(float, uint8_t)`: **Con trỏ hàm (function pointer)**!
//     `move_fn` là tên tham số có thể nhận vào BẤT KỲ hàm nào nhận `(float, uint8_t)` và trả về `void`
//     (như `moveForwardCm`, `strafeLeftCm`, `rotateRightDeg`...). Nhờ vậy 6 bước Demo chỉ cần viết 1 hàm chung!
static void runTargetDemoStep(const char* label, float target, const char* unit,
                              void (*move_fn)(float, uint8_t)) {
    // In tiêu đề bước thử nghiệm, ví dụ: "  -> Move Forward (30.0 cm, pwm=100) | start_yaw=0.2"
    Serial.print(F("  -> "));
    Serial.print(label);
    Serial.print(F(" ("));
    Serial.print(target, 1);
    Serial.print(F(" "));
    Serial.print(unit);
    Serial.print(F(", pwm="));
    Serial.print(DEFAULT_TEST_PWM);
    Serial.print(F(") | start_yaw="));
    // Ghi nhận góc hướng trước khi chạy để so sánh độ lệch sau khi chạy xong.
    Serial.print(getImuState().yaw_deg, 1);

    // Gọi hàm di chuyển được truyền vào thông qua con trỏ hàm `move_fn`.
    move_fn(target, DEFAULT_TEST_PWM);

    // In góc hướng sau khi kết thúc động tác: với đi thẳng/ngang, `end_yaw` lý tưởng phải gần bằng `start_yaw`;
    // với xoay 90°, `end_yaw` phải lệch đúng ±90° so với `start_yaw`.
    Serial.print(F(" -> end_yaw="));
    Serial.println(getImuState().yaw_deg, 1);
    // Nghỉ 800 ms giữa các động tác nhưng vẫn cập nhật IMU 100 Hz.
    pauseWithImuTracking(STEP_PAUSE_MS);
}

// TẠI SAO CẦN: Chạy trọn bộ 1 chu kỳ Demo kiểm tra đủ cả 6 bậc tự do của xe Mecanum + IMU.
// HOẠT ĐỘNG: Gọi lần lượt `runTargetDemoStep` với 6 hàm di chuyển khác nhau, cuối cùng dừng hẳn xe.
static void executeDemoCycle() {
    Serial.println(F("\n[Demo Cycle] Starting IMU-assisted Mecanum moves..."));
    // Bước 1: Tiến thẳng 30 cm (truyền tên hàm `moveForwardCm` làm con trỏ hàm).
    runTargetDemoStep("Move Forward",  DEMO_DIST_CM,    "cm",  moveForwardCm);
    // Bước 2: Lùi thẳng 30 cm.
    runTargetDemoStep("Move Backward", DEMO_DIST_CM,    "cm",  moveBackwardCm);
    // Bước 3: Trượt ngang sang phải 30 cm (vẫn giữ thẳng mũi xe bằng PD).
    runTargetDemoStep("Strafe Right",  DEMO_DIST_CM,    "cm",  strafeRightCm);
    // Bước 4: Trượt ngang sang trái 30 cm.
    runTargetDemoStep("Strafe Left",   DEMO_DIST_CM,    "cm",  strafeLeftCm);
    // Bước 5: Xoay phải 90° vòng kín IMU.
    runTargetDemoStep("Rotate Right",  DEMO_ROTATE_DEG, "deg", rotateRightDeg);
    // Bước 6: Xoay trái 90° vòng kín IMU (trở về hướng ban đầu).
    runTargetDemoStep("Rotate Left",   DEMO_ROTATE_DEG, "deg", rotateLeftDeg);
    // Chốt an toàn tắt toàn bộ 4 động cơ.
    stopCar();
    Serial.println(F("[Demo Cycle] Complete."));
}
// Kết thúc khối biên dịch có điều kiện cho các chế độ không phải `MODE_UART_CONTROL`.
#endif

// ============================================================================
// MODE 1: IMU CALIBRATION HELPER (HAND-SPIN 360 DEG)
// ============================================================================
// CHẾ ĐỘ 1: CÔNG CỤ HIỆU CHUẨN TỪ KẾ AK09918 (XOAY XE BẰNG TAY 360 ĐỘ)
// ============================================================================
// Khối này chỉ được biên dịch khi `ACTIVE_RUN_MODE == MODE_IMU_CALIBRATE`.
#if ACTIVE_RUN_MODE == MODE_IMU_CALIBRATE
// Khởi tạo giá trị nhỏ nhất của trục X rất lớn (+9999) và lớn nhất rất nhỏ (-9999)
// để mẫu đo hợp lệ đầu tiên lập tức cập nhật lại `mx_min` và `mx_max`.
static float mx_min =  9999.0f;
static float mx_max = -9999.0f;
// Tương tự cho trục Y của từ kế AK09918 (đơn vị micro-Tesla - uT).
static float my_min =  9999.0f;
static float my_max = -9999.0f;
// Mốc thời gian lần in thông số trực tiếp gần nhất (mỗi 250 ms = 4 lần/giây).
static unsigned long last_print_ms   = 0;
// Mốc thời gian lần in khối `#define` kết quả hiệu chuẩn gần nhất (mỗi 2500 ms = 2.5 giây).
static unsigned long last_summary_ms = 0;

// TẠI SAO CẦN: Trên khung xe có sắt, nam châm động cơ và dây dẫn tạo ra nhiễu từ tính
//   làm hình tròn từ trường Trái Đất bị lệch tâm (Hard-Iron offset) và méo thành hình elip
//   (Soft-Iron scale). Khi người dùng quay tay xe đủ 360° trên mặt phẳng, hàm này thu thập
//   cực trị min/max để tính tâm `(ox, oy)` và 2 bán trục `(rx, ry)` cho người dùng chép vào file cấu hình.
// HOẠT ĐỘNG: Đọc IMU mỗi 10 ms (100 Hz) -> cập nhật min/max -> in số đo mỗi 250 ms -> in sẵn
//   5 dòng `#define` chuẩn mỗi 2.5 giây để copy-paste vào `include/ArduinoPinConfig.h`.
static void runCalibrateLoop() {
    // CÚ PHÁP QUAN TRỌNG: Biến `static` khai báo BÊN TRONG HÀM chỉ được gán `micros()` ĐÚNG 1 LẦN
    // ở lượt chạy đầu tiên, và giữ nguyên giá trị đó qua tất cả các lần gọi `runCalibrateLoop()` tiếp theo!
    static unsigned long prev_us = micros();
    // Đọc thời điểm hiện tại theo micro-giây.
    unsigned long now_us = micros();
    // Chưa tới nhịp 100 Hz (10 ms) thì thoát ngay, không đọc I2C quá nhanh.
    if (now_us - prev_us < CONTROL_LOOP_PERIOD_US) {
        return;
    }
    // Tính khoảng thời gian `dt` (giây) và cập nhật mốc thời gian cũ.
    float dt = static_cast<float>(now_us - prev_us) * 1e-6f;
    prev_us = now_us;

    // Cập nhật IMU để nhận cả Gyro Z lẫn số đo thô từ kế (`mag_raw_x_ut`, `mag_raw_y_ut`).
    ImuState st = updateImuHeading(dt);
    // Chỉ ghi nhận khi có số đo khác (0, 0) để tránh nhiễu giá trị 0 làm hỏng min/max nếu cảm biến chưa sẵn sàng.
    if (st.mag_raw_x_ut != 0.0f || st.mag_raw_y_ut != 0.0f) {
        // Cập nhật giá trị cực tiểu trục X nếu số đo mới nhỏ hơn.
        if (st.mag_raw_x_ut < mx_min) mx_min = st.mag_raw_x_ut;
        // Cập nhật giá trị cực đại trục X nếu số đo mới lớn hơn.
        if (st.mag_raw_x_ut > mx_max) mx_max = st.mag_raw_x_ut;
        // Cập nhật giá trị cực tiểu trục Y.
        if (st.mag_raw_y_ut < my_min) my_min = st.mag_raw_y_ut;
        // Cập nhật giá trị cực đại trục Y.
        if (st.mag_raw_y_ut > my_max) my_max = st.mag_raw_y_ut;
    }

    // Lấy thời gian hiện tại (ms) để định nhịp in lên Serial Monitor.
    unsigned long now_ms = millis();
    // Cứ mỗi 250 ms (`250UL`: hậu tố `UL` = unsigned long) in 1 dòng số đo thời gian thực.
    if (now_ms - last_print_ms >= 250UL) {
        last_print_ms = now_ms;
        Serial.print(F("Gz="));     Serial.print(st.gyro_z_dps, 1);
        Serial.print(F(" | Yaw=")); Serial.print(st.yaw_deg, 1);
        Serial.print(F(" | mx="));  Serial.print(st.mag_raw_x_ut, 1);
        Serial.print(F(" my="));    Serial.print(st.mag_raw_y_ut, 1);
        Serial.print(F(" | MagYaw=")); Serial.println(st.mag_yaw_deg, 1);
    }

    // Cứ mỗi 2.5 giây (và đã thu được ít nhất 1 khoảng biến thiên `max > min` trên cả 2 trục)
    // thì tính và in sẵn khối cấu hình để người dùng dán trực tiếp vào `ArduinoPinConfig.h`.
    if (now_ms - last_summary_ms >= 2500UL && mx_max > mx_min && my_max > my_min) {
        last_summary_ms = now_ms;
        // Tâm dịch chuyển Hard-Iron trục X = trung bình cộng của max và min.
        float ox = 0.5f * (mx_max + mx_min);
        // Tâm dịch chuyển Hard-Iron trục Y = trung bình cộng của max và min.
        float oy = 0.5f * (my_max + my_min);
        // Bán trục elip theo X = một nửa bề rộng `(mx_max - mx_min)`.
        float rx = 0.5f * (mx_max - mx_min);
        // Bán trục elip theo Y = một nửa bề rộng `(my_max - my_min)`.
        float ry = 0.5f * (my_max - my_min);
        // Cường độ từ trường ngang chuẩn (`B_ref`) = trung bình 2 bán trục, dùng cho bộ lọc phát hiện nhiễu sắt.
        float bref = 0.5f * (rx + ry);

        // In các dòng `#define` hoàn chỉnh (2 chữ số thập phân + hậu tố `f`) ra Serial Monitor.
        Serial.println(F("\n--- Paste into include/ArduinoPinConfig.h after spinning 360 deg ---"));
        Serial.println(F("#define MAG_CALIBRATED           1"));
        Serial.print(F("#define MAG_OFFSET_X_UT          ")); Serial.print(ox, 2);   Serial.println(F("f"));
        Serial.print(F("#define MAG_OFFSET_Y_UT          ")); Serial.print(oy, 2);   Serial.println(F("f"));
        Serial.print(F("#define MAG_RADIUS_X_UT          ")); Serial.print(rx, 2);   Serial.println(F("f"));
        Serial.print(F("#define MAG_RADIUS_Y_UT          ")); Serial.print(ry, 2);   Serial.println(F("f"));
        Serial.print(F("#define MAG_REF_FIELD_UT         ")); Serial.print(bref, 2); Serial.println(F("f\n"));
    }
}
#endif

// ============================================================================
// MODE 3: INTERACTIVE SERIAL COMMAND PARSER
// ============================================================================
// CHẾ ĐỘ 3: BỘ PHÂN TÍCH LỆNH TƯƠNG TÁC QUA SERIAL MONITOR MÁY TÍNH
// ============================================================================
#if ACTIVE_RUN_MODE == MODE_SERIAL_TEST
// Bộ đệm (buffer) cố định 40 byte lưu từng ký tự người dùng gõ trên Serial Monitor cho tới khi nhấn Enter.
// Dùng mảng `char[]` tĩnh thay vì đối tượng `String` của Arduino để tránh phân mảnh bộ nhớ trên 2 KB SRAM!
static char   cmd_buf[40];
// `size_t` là kiểu số nguyên không dấu chuẩn dùng để lưu độ dài hiện tại của chuỗi trong `cmd_buf`.
static size_t cmd_len = 0;

// TẠI SAO CẦN: In bảng hướng dẫn cú pháp tất cả các lệnh thử nghiệm lên Serial Monitor.
// HOẠT ĐỘNG: In từng dòng hướng dẫn (tất cả chuỗi đều bọc `F(...)` để tiết kiệm SRAM).
static void printSerialHelp() {
    Serial.println(F("\nCommands (newline terminated):"));
    Serial.println(F("  F/B/SR/SL <cm> <pwm>    : Distance move with IMU heading hold"));
    Serial.println(F("  TR/TL <deg> <pwm>       : Closed-loop IMU rotation"));
    Serial.println(F("  FT/BT/SRT/SLT <ms> <pwm>: Timed move with IMU heading hold"));
    Serial.println(F("  TRT/TLT <ms> <pwm>      : Timed rotation"));
    Serial.println(F("  IMU | ZERO | DEMO | STOP | HELP"));
}

// TẠI SAO CẦN: Chuyển đối số PWM dạng chuỗi (ví dụ `"120"`) thành `uint8_t` (0..255) một cách an toàn;
//   nếu người dùng bỏ trống không gõ PWM (ví dụ chỉ gõ `F 30`) thì dùng mặc định `DEFAULT_TEST_PWM`.
// HOẠT ĐỘNG: Kiểm tra `tok == nullptr` -> đổi chuỗi sang số nguyên bằng `atoi()` -> kẹp [0, 255].
static uint8_t parsePwmArg(const char* tok) {
    // `nullptr` là con trỏ rỗng chuẩn C++11, báo rằng không có tham số PWM được truyền vào.
    if (tok == nullptr) {
        return DEFAULT_TEST_PWM;
    }
    // `atoi` (ASCII to integer): đổi chuỗi ký tự số (như `"120"`) thành số nguyên `int` (120).
    int v = atoi(tok);
    // Kẹp giá trị trong khoảng hợp lệ [0, 255] rồi ép kiểu sang `uint8_t` (1 byte không dấu).
    return static_cast<uint8_t>(constrain(v, 0, 255));
}

// TẠI SAO CẦN: Tách và thực thi một dòng lệnh hoàn chỉnh người dùng gửi từ Serial Monitor
//   (ví dụ `"F 30 120"` -> tiến 30 cm với PWM 120, hoặc `"TR 90"` -> xoay phải 90°).
// HOẠT ĐỘNG: Dùng `strtok()` tách dòng thành tối đa 3 phần (`cmd`, `arg1`, `arg2`), chuyển `arg1`/`arg2`
//   sang số (`atof`/`atol`/`atoi`), rồi so sánh `cmd` không phân biệt hoa/thường bằng `strcasecmp()`.
static void handleSerialLine(char* line) {
    // `strtok(line, " \t\r\n")`: cắt token đầu tiên (tên lệnh) dựa trên dấu cách, tab, xuống dòng.
    // Lưu ý: `strtok` ghi đè `'\0'` trực tiếp vào mảng `line` để kết thúc mỗi token.
    char* cmd  = strtok(line, " \t\r\n");
    // Nếu dòng trống (chỉ có khoảng trắng) thì thoát ngay.
    if (cmd == nullptr) return;
    // Truyền `nullptr` ở các lần gọi `strtok` tiếp theo để cắt tiếp từ vị trí dở dang của chuỗi `line`:
    // lấy tham số 1 (quãng đường cm, góc độ, hoặc thời gian ms).
    char* arg1 = strtok(nullptr, " \t\r\n");
    // Lấy tham số 2 (tốc độ PWM, không bắt buộc).
    char* arg2 = strtok(nullptr, " \t\r\n");

    // Chuyển `arg1` sang số thực `float` bằng `atof()` (ASCII to float); nếu không có `arg1` thì gán 0.0f.
    float val = (arg1 != nullptr) ? static_cast<float>(atof(arg1)) : 0.0f;
    // Chuyển `arg1` sang `unsigned long` bằng `atol()` (ASCII to long) để dùng cho các lệnh theo thời gian (ms).
    unsigned long ms = (arg1 != nullptr) ? static_cast<unsigned long>(atol(arg1)) : 0UL;
    // Phân tích tham số PWM (mặc định 100 nếu bỏ trống).
    uint8_t pwm = parsePwmArg(arg2);

    // `strcasecmp(a, b) == 0`: so sánh 2 chuỗi KHÔNG phân biệt chữ hoa/thường (ví dụ "f" hay "F" đều khớp).
    if      (strcasecmp(cmd, "F")   == 0) moveForwardCm(val, pwm);       // Tiến `val` cm
    else if (strcasecmp(cmd, "B")   == 0) moveBackwardCm(val, pwm);      // Lùi `val` cm
    else if (strcasecmp(cmd, "SR")  == 0) strafeRightCm(val, pwm);       // Trượt ngang phải `val` cm
    else if (strcasecmp(cmd, "SL")  == 0) strafeLeftCm(val, pwm);        // Trượt ngang trái `val` cm
    else if (strcasecmp(cmd, "TR")  == 0) rotateRightDeg(val, pwm);      // Xoay phải `val` độ (vòng kín IMU)
    else if (strcasecmp(cmd, "TL")  == 0) rotateLeftDeg(val, pwm);       // Xoay trái `val` độ (vòng kín IMU)
    else if (strcasecmp(cmd, "FT")  == 0) moveForwardForMs(ms, pwm);     // Tiến trong `ms` mili-giây
    else if (strcasecmp(cmd, "BT")  == 0) moveBackwardForMs(ms, pwm);    // Lùi trong `ms` mili-giây
    else if (strcasecmp(cmd, "SRT") == 0) strafeRightForMs(ms, pwm);     // Trượt phải trong `ms` mili-giây
    else if (strcasecmp(cmd, "SLT") == 0) strafeLeftForMs(ms, pwm);      // Trượt trái trong `ms` mili-giây
    else if (strcasecmp(cmd, "TRT") == 0) rotateRightForMs(ms, pwm);     // Xoay phải trong `ms` mili-giây
    else if (strcasecmp(cmd, "TLT") == 0) rotateLeftForMs(ms, pwm);      // Xoay trái trong `ms` mili-giây
    // Lệnh xem nhanh thông số IMU rồi thoát (`return`) để không in dòng "Done." thừa.
    else if (strcasecmp(cmd, "IMU") == 0) { printImuSnapshot(); return; }
    // Lệnh đặt lại góc Yaw hiện tại về 0.0 độ làm gốc tọa độ mới.
    else if (strcasecmp(cmd, "ZERO")== 0) { resetImuYaw(0.0f); Serial.println(F("Yaw reset to 0.0")); return; }
    // Lệnh chạy trọn bộ chu trình Demo 6 bước.
    else if (strcasecmp(cmd, "DEMO")== 0) { executeDemoCycle(); return; }
    // Lệnh dừng khẩn cấp 4 bánh xe.
    else if (strcasecmp(cmd, "STOP")== 0) { stopCar(); Serial.println(F("Stopped.")); return; }
    // Lệnh in lại danh sách hướng dẫn.
    else if (strcasecmp(cmd, "HELP")== 0) { printSerialHelp(); return; }
    // Lệnh không nhận diện được -> thông báo lỗi và gợi ý gõ HELP.
    else { Serial.println(F("Unknown command. Type HELP.")); return; }

    // Sau khi hoàn tất một lệnh di chuyển ở trên, in "Done." kèm trạng thái IMU mới nhất để kiểm tra sai số.
    Serial.print(F("Done. "));
    printImuSnapshot();
}

// TẠI SAO CẦN: Vòng lặp chính của chế độ Serial Test — vừa duy trì cập nhật IMU 100 Hz trong lúc
//   chờ người dùng gõ lệnh, vừa gom từng ký tự đến từ Serial Monitor thành một dòng hoàn chỉnh.
// HOẠT ĐỘNG: Kiểm tra `micros()` để gọi `updateImuHeading(dt)` mỗi 10 ms; đồng thời đọc toàn bộ
//   byte đang có trong bộ đệm `Serial` cho đến khi gặp ký tự xuống dòng `'\n'` hoặc `'\r'`.
static void runSerialLoop() {
    // Biến `static` trong hàm: lưu mốc thời gian 100 Hz xuyên suốt các vòng `loop()`.
    static unsigned long prev_us = micros();
    unsigned long now_us = micros();
    // Nếu đã đủ 10 ms (100 Hz) thì cập nhật bộ lọc IMU để góc Yaw không bị trễ khi xe đứng chờ lệnh.
    if (now_us - prev_us >= CONTROL_LOOP_PERIOD_US) {
        float dt = static_cast<float>(now_us - prev_us) * 1e-6f;
        prev_us = now_us;
        updateImuHeading(dt);
    }

    // Đọc hết các ký tự đang nằm trong bộ đệm nhận USB Serial (`Serial.available() > 0`).
    while (Serial.available() > 0) {
        // Đọc 1 byte và ép sang kiểu ký tự `char`.
        char ch = static_cast<char>(Serial.read());
        // Gặp ký tự kết thúc dòng (`\n` = Line Feed hoặc `\r` = Carriage Return):
        if (ch == '\n' || ch == '\r') {
            // Chỉ xử lý nếu bộ đệm đang chứa ít nhất 1 ký tự (bỏ qua dòng trống hoặc cặp `\r\n`).
            if (cmd_len > 0) {
                // BẮT BUỘC VỚI CHUỖI C: ghi ký tự kết thúc chuỗi `'\0'` (null terminator) vào cuối mảng
                // để các hàm `strtok`, `strcasecmp` biết chuỗi kết thúc ở đâu.
                cmd_buf[cmd_len] = '\0';
                // Phân tích và thực thi dòng lệnh vừa gom xong.
                handleSerialLine(cmd_buf);
                // Xóa độ dài về 0 để sẵn sàng nhận dòng lệnh tiếp theo.
                cmd_len = 0;
            }
        // Nếu chưa gặp xuống dòng và bộ đệm vẫn còn chỗ (luôn chừa 1 byte cuối cho `'\0'`):
        } else if (cmd_len < sizeof(cmd_buf) - 1) {
            // Lưu ký tự vào `cmd_buf[cmd_len]` rồi tăng `cmd_len` lên 1 (hậu tố `++`).
            cmd_buf[cmd_len++] = ch;
        }
    }
}
#endif

// ============================================================================
// MODE 4: ESP32-C6 SOFTWARESERIAL BRIDGE (D7 RX / D4 TX, NON-BLOCKING 100 HZ)
// ============================================================================
// CHẾ ĐỘ 4 (SẢN PHẨM): CẦU NỐI UART SOFTWARESERIAL VỚI ESP32-C6 (KHÔNG CHẶN 100 HZ)
// ============================================================================
#if ACTIVE_RUN_MODE == MODE_UART_CONTROL
// Khởi tạo đối tượng `SoftwareSerial` tên `espSerial` trên chân D7 (RX nhận từ ESP32 TX GPIO 5)
// và chân D4 (TX gửi tới ESP32 RX GPIO 4 qua cầu phân áp 5V -> 3.3V).
static SoftwareSerial espSerial(UNO_ESP_RX_PIN, UNO_ESP_TX_PIN);
// Bộ đệm 48 byte gom từng ký tự gói tin ASCII nhận từ ESP32-C6 cho đến khi gặp `'\n'`.
static char           uart_buf[48];
// Số byte hiện đã gom được trong `uart_buf`.
static size_t         uart_len       = 0;
// Mốc thời gian (ms) của gói lệnh hợp lệ gần nhất nhận từ ESP32 — dùng cho Watchdog an toàn 600 ms.
static unsigned long  last_cmd_ms    = 0;
// Mốc thời gian (ms) của gói trạng thái `ST,...` gần nhất gửi lên ESP32 — giữ nhịp 5 Hz (200 ms).
static unsigned long  last_status_ms = 0;
// Bộ đếm tổng số gói tin hợp lệ đã phân tích thành công (gửi ngược lại ESP32 để chẩn đoán kết nối).
static unsigned long  uart_rx_count  = 0;
// Bộ đếm tổng số byte thô nhận được trên chân RX (giúp phát hiện lỗi dây/baudrate nếu `raw > 0` mà `rx == 0`).
static unsigned long  uart_raw_bytes = 0;

// TẠI SAO CẦN: Giao thức UART giữa Uno và ESP32 dùng 1 ký tự ASCII duy nhất (`'I'`, `'V'`, `'R'`)
//   để biểu diễn chế độ hiện tại cho bản tin `ST,...` thật ngắn gọn, giảm thời gian chiếm bus SoftwareSerial.
// HOẠT ĐỘNG: Ánh xạ `enum CarControlMode` nội bộ sang ký tự chuẩn định nghĩa trong `RobotProtocol.h`.
static char modeToChar(CarControlMode mode) {
    switch (mode) {
        // Cả 2 chế độ vận tốc (vòng hở OPEN và giữ hướng HOLD) đều báo là `'V'` (Velocity).
        case CAR_MODE_VELOCITY_OPEN:
        case CAR_MODE_VELOCITY_HOLD:
            return DRIVER_MODE_VELOCITY;
        // Chế độ đang xoay theo góc báo là `'R'` (Rotating).
        case CAR_MODE_ROTATING:
            return DRIVER_MODE_ROTATING;
        // Đứng yên (hoặc trường hợp mặc định phòng hờ) báo là `'I'` (Idle).
        case CAR_MODE_IDLE:
        default:
            return DRIVER_MODE_IDLE;
    }
}

// TẠI SAO CẦN: Gửi gói tin telemetry định kỳ `ST,<mode>,<yaw>,<imu>,<rx>,<raw>\n` lên ESP32-C6
//   để bộ não ESP32 biết xe đang đứng yên/chạy/xoay, góc Yaw hiện tại bao nhiêu độ, IMU có ổn không,
//   và Uno đã nhận được bao nhiêu gói tin.
// CÚ PHÁP: `const CarControlStatus& st` là **tham chiếu hằng** (pass by const reference):
//   dấu `&` tránh sao chép toàn bộ struct tốn RAM/CPU, từ khóa `const` đảm bảo hàm chỉ đọc chứ không sửa `st`.
static void sendStatusLine(const CarControlStatus& st) {
    // Tiền tố gói trạng thái "ST," (cất trong Flash bằng `F(...)`).
    espSerial.print(F("ST,"));
    // Ký tự trạng thái: 'I' (Idle), 'V' (Velocity), hoặc 'R' (Rotating).
    espSerial.print(modeToChar(st.mode));
    // Dấu phẩy ngăn cách các trường theo định dạng CSV (Comma-Separated Values).
    espSerial.print(',');
    // Góc Yaw hiện tại làm tròn 1 chữ số thập phân (ví dụ "-45.2").
    espSerial.print(st.yaw_deg, 1);
    espSerial.print(',');
    // Trạng thái IMU dưới dạng số nhị phân ngắn gọn: 1 = sẵn sàng, 0 = lỗi/chưa kết nối.
    espSerial.print(st.imu_ready ? 1 : 0);
    espSerial.print(',');
    // Số gói tin hợp lệ Uno đã nhận từ lúc khởi động (ESP32 nhìn số này tăng để biết lệnh đã tới).
    espSerial.print(uart_rx_count);
    espSerial.print(',');
    // Tổng số byte thô đã nhận, kèm `println` để tự động kết thúc gói tin bằng ký tự xuống dòng.
    espSerial.println(uart_raw_bytes);
}

// TẠI SAO CẦN: Ngay khi lệnh xoay vòng kín `R,<deg>,<pwm>` hoàn thành (hoặc chạm timeout),
//   Arduino Uno phải báo ngay sự kiện `DONE,R,<yaw_deg>\n` để ESP32-C6 biết đã xoay xong và chuyển bước tiếp theo.
// HOẠT ĐỘNG: In chuỗi `DONE,R,` nối với góc Yaw kết thúc (1 số thập phân) và xuống dòng.
static void sendRotateDoneLine(float yaw_deg) {
    espSerial.print(F("DONE,R,"));
    espSerial.println(yaw_deg, 1);
}

// TẠI SAO CẦN: Bộ giải mã giao thức UART (Packet Parser) xử lý mọi gói lệnh ASCII từ ESP32-C6:
//   - `V,<vx>,<vy>,<omega>,<hold>`: Chạy vận tốc liên tục (-255..255), `hold=1` bật giữ thẳng PD khi omega=0.
//   - `R,<delta_deg>,<pwm>`       : Xoay tại chỗ không chặn theo góc (+CCW trái / -CW phải).
//   - `S`                         : Dừng khẩn cấp và hủy mọi chuyển động hiện tại.
//   - `Z`                         : Đặt lại góc Yaw IMU về 0.0° và trả về ngay gói `ST,...`.
//   - `H`                         : Nhịp tim (Heartbeat) giữ watchdog không timeout + yêu cầu gửi ngay `ST,...`.
// HOẠT ĐỘNG: Tách token đầu tiên bằng `strtok` với bộ dấu phân tách `", \t\r\n"`, kiểm tra đúng 1 ký tự
//   lệnh (`cmd[0] == '...' && cmd[1] == '\0'`), lấy các đối số còn lại, gọi API `CarMotion`, cập nhật
//   mốc thời gian watchdog `last_cmd_ms = millis()` và tăng bộ đếm `uart_rx_count`.
static void handleUartPacket(char* line) {
    // Tách mã lệnh đầu tiên của gói tin (cho phép ngăn cách bằng dấu phẩy `,` hoặc khoảng trắng).
    char* cmd = strtok(line, ", \t\r\n");
    // Nếu dòng rỗng không có token -> bỏ qua.
    if (cmd == nullptr) {
        return;
    }

    // Kiểm tra chính xác mã lệnh 1 ký tự `'V'` (`cmd[1] == '\0'` đảm bảo không nhận nhầm chuỗi dài như "VX").
    if (cmd[0] == 'V' && cmd[1] == '\0') {
        // Cắt lần lượt 4 đối số: vx, vy, omega, và cờ hold_heading (tùy chọn).
        char* s_vx    = strtok(nullptr, ", \t\r\n");
        char* s_vy    = strtok(nullptr, ", \t\r\n");
        char* s_omega = strtok(nullptr, ", \t\r\n");
        char* s_hold  = strtok(nullptr, ", \t\r\n");
        // Bắt buộc phải có đủ tối thiểu 3 tham số vận tốc (vx, vy, omega) mới coi là gói `V` hợp lệ.
        if (s_vx != nullptr && s_vy != nullptr && s_omega != nullptr) {
            // Chuyển 3 chuỗi vận tốc sang số nguyên có dấu `int`.
            int  vx    = atoi(s_vx);
            int  vy    = atoi(s_vy);
            int  omega = atoi(s_omega);
            // Nếu có tham số thứ 4 `s_hold` thì `!= 0` là true, `== 0` là false; nếu bỏ trống thì mặc định `true` (bật giữ hướng).
            bool hold  = (s_hold != nullptr) ? (atoi(s_hold) != 0) : true;
            // Kích hoạt chế độ chạy vận tốc không chặn (sẽ chạy PD 100 Hz nếu hold=true && omega==0).
            startVelocityDrive(vx, vy, omega, hold);
            // Làm mới đồng hồ watchdog an toàn vì vừa nhận lệnh hợp lệ từ ESP32.
            last_cmd_ms = millis();
            // Tăng bộ đếm gói tin hợp lệ đã xử lý.
            uart_rx_count++;
        }
    // Mã lệnh `'R'`: xoay tại chỗ theo góc `R,<delta_deg>,<pwm>`.
    } else if (cmd[0] == 'R' && cmd[1] == '\0') {
        // Cắt tham số góc xoay (`s_deg`) và tốc độ PWM tối đa (`s_pwm`, không bắt buộc).
        char* s_deg = strtok(nullptr, ", \t\r\n");
        char* s_pwm = strtok(nullptr, ", \t\r\n");
        // Chỉ cần có góc xoay `s_deg` là hợp lệ.
        if (s_deg != nullptr) {
            // Đổi chuỗi góc xoay sang số thực `float` (+ quay trái CCW, - quay phải CW).
            float   delta_deg = static_cast<float>(atof(s_deg));
            // Nếu có tham số PWM thì đổi sang `int`, kẹp [0, 255] và ép `uint8_t`; nếu không có thì dùng mặc định 100.
            uint8_t pwm       = (s_pwm != nullptr)
                                    ? static_cast<uint8_t>(constrain(atoi(s_pwm), 0, 255))
                                    : DEFAULT_TEST_PWM;
            // Khởi động máy trạng thái xoay không chặn (kết quả sẽ báo qua `DONE,R,<yaw>` khi xoay xong).
            startRotateByDeg(delta_deg, pwm);
            // Làm mới đồng hồ watchdog.
            last_cmd_ms = millis();
            // Tăng bộ đếm gói tin hợp lệ.
            uart_rx_count++;
        }
    // Mã lệnh `'S'`: dừng khẩn cấp ngay lập tức.
    } else if (cmd[0] == 'S' && cmd[1] == '\0') {
        // Hủy mọi lệnh chạy/xoay đang diễn ra và tắt 4 động cơ ngay lập tức.
        cancelMotion();
        // Làm mới đồng hồ watchdog và đếm gói tin.
        last_cmd_ms = millis();
        uart_rx_count++;
    // Mã lệnh `'Z'`: reset góc Yaw IMU về 0.0 độ.
    } else if (cmd[0] == 'Z' && cmd[1] == '\0') {
        // Đặt góc chuẩn hiện tại của bộ lọc IMU thành 0.0°.
        resetImuYaw(0.0f);
        // Làm mới watchdog và tăng bộ đếm.
        last_cmd_ms = millis();
        uart_rx_count++;
        // Phản hồi ngay 1 gói trạng thái `ST,...` để ESP32 xác nhận góc Yaw đã về 0.0.
        sendStatusLine(getCarControlStatus());
    // Mã lệnh `'H'`: nhịp tim (Heartbeat) kiểm tra kết nối sống và hỏi trạng thái.
    } else if (cmd[0] == 'H' && cmd[1] == '\0') {
        // Làm mới watchdog (giữ xe không bị tự dừng) và tăng bộ đếm.
        last_cmd_ms = millis();
        uart_rx_count++;
        // Gửi ngay ảnh chụp trạng thái hiện tại về ESP32-C6.
        sendStatusLine(getCarControlStatus());
    }
}

// TẠI SAO CẦN: Vòng lặp chính không chặn của chế độ sản phẩm `MODE_UART_CONTROL`.
//   Nó điều phối 4 tác vụ thời gian thực song song trên 1 nhân CPU Arduino Uno mà không tác vụ nào
//   làm treo tác vụ khác:
//     (1) Rút sạch bộ đệm UART nhận từ ESP32 -> (2) Kiểm tra Watchdog an toàn 600 ms ->
//     (3) Chạy bước điều khiển IMU/PD/Xoay 100 Hz -> (4) Gửi phản hồi `DONE,R` / telemetry `ST` 5 Hz.
static void runUartControlLoop() {
    // 1. Drain incoming SoftwareSerial commands from ESP32-C6 without blocking
    // BƯỚC 1: Đọc toàn bộ byte đang chờ trong bộ đệm nhận `espSerial` (không dùng hàm chặn như `readStringUntil`).
    while (espSerial.available() > 0) {
        // Đọc 1 ký tự từ đường RX D7.
        char ch = static_cast<char>(espSerial.read());
        // Tăng bộ đếm byte thô (phục vụ chẩn đoán dây nối & baudrate trên phía ESP32).
        uart_raw_bytes++;
        // Gặp ký tự xuống dòng (`\n` hoặc `\r`) -> đánh dấu kết thúc 1 gói tin hoàn chỉnh.
        if (ch == '\n' || ch == '\r') {
            if (uart_len > 0) {
                // Ghi ký tự kết thúc chuỗi C `'\0'` vào cuối gói tin.
                uart_buf[uart_len] = '\0';
                // Giải mã và thực thi gói tin ngay lập tức.
                handleUartPacket(uart_buf);
                // Reset chỉ số ghi bộ đệm về 0 cho gói tin mới.
                uart_len = 0;
            }
        // Nếu bộ đệm vẫn còn chỗ (chừa 1 byte cho `'\0'`), nối tiếp ký tự vào `uart_buf`.
        } else if (uart_len < sizeof(uart_buf) - 1) {
            uart_buf[uart_len++] = ch;
        } else {
            // Nếu dòng rác quá dài (>= 47 ký tự mà không có `\n`), xóa bỏ toàn bộ bộ đệm để tự hồi phục
            // và tránh tràn mảng (buffer overflow).
            uart_len = 0;
        }
    }

    // 2. Safety watchdog: stop velocity driving if ESP32 link goes silent
    // BƯỚC 2: WATCHDOG AN TOÀN — bảo vệ chống "xe chạy mất kiểm soát" (runaway robot)!
    // Lấy trạng thái điều khiển hiện tại trước khi bước vào nhịp tiếp theo.
    CarControlStatus before = getCarControlStatus();
    // Nếu xe ĐANG ở chế độ chạy vận tốc liên tục (`VELOCITY_OPEN` hoặc `VELOCITY_HOLD`)
    // VÀ đã quá `UART_COMMAND_TIMEOUT_MS` (600 ms) không nhận được bất kỳ gói lệnh nào từ ESP32
    // (ví dụ ESP32 bị treo, khởi động lại, hay tuột dây UART) -> LẬP TỨC DỪNG XE!
    // Lưu ý: KHÔNG áp dụng watchdog 600 ms cho `CAR_MODE_ROTATING` vì lệnh xoay `R` có thể kéo dài 1-3 giây
    // và đã có `ROTATE_TIMEOUT_MS` (4.5 giây) bảo vệ riêng bên trong `CarMotion.cpp`.
    if ((before.mode == CAR_MODE_VELOCITY_OPEN || before.mode == CAR_MODE_VELOCITY_HOLD) &&
        (millis() - last_cmd_ms > UART_COMMAND_TIMEOUT_MS)) {
        cancelMotion();
    }

    // 3. Advance 100 Hz IMU heading hold & closed-loop rotation controller
    // BƯỚC 3: Thực thi bộ lọc IMU + bộ điều khiển PD giữ thẳng + bộ xoay vòng kín đúng nhịp 100 Hz (10 ms).
    CarControlStatus st = updateCarControlLoop();

    // Nếu lệnh xoay `R` vừa mới hoàn thành đúng ở nhịp này (`rotate_just_finished == true`):
    if (st.rotate_just_finished) {
        // Gửi ngay bản tin `DONE,R,<yaw>` về ESP32-C6.
        sendRotateDoneLine(st.yaw_deg);
        // Cập nhật luôn `last_status_ms` để giãn khoảng cách với gói `ST,...` kế tiếp, tránh gửi dồn 2 dòng sát nhau.
        last_status_ms = millis();
    }

    // 4. Periodic 5 Hz status telemetry back to ESP32-C6 when RX is idle
    // BƯỚC 4: Gửi gói telemetry định kỳ `ST,...` ở tần số 5 Hz (mỗi `UART_STATUS_PERIOD_MS` = 200 ms).
    unsigned long now_ms = millis();
    // CHI TIẾT PHẦN CỨNG QUAN TRỌNG: Kiểm tra `espSerial.available() == 0` trước khi phát TX!
    // Bởi vì `SoftwareSerial` trên Arduino Uno là bán song công (half-duplex): trong lúc nó đang gửi byte ra chân TX,
    // nó phải TẮT ngắt (interrupt) để giữ chuẩn timing 19200 bps, nên bất kỳ byte nào ESP32 gửi vào chân RX cùng lúc đó
    // sẽ bị hỏng hoặc mất! Chỉ gửi khi bộ đệm RX đang rảnh giúp giảm tối đa xung đột truyền/nhận.
    if (espSerial.available() == 0 && (now_ms - last_status_ms >= UART_STATUS_PERIOD_MS)) {
        // Cập nhật mốc thời gian gửi telemetry gần nhất.
        last_status_ms = now_ms;
        // Gửi dòng `ST,<mode>,<yaw>,<imu>,<rx>,<raw>\n` lên ESP32-C6.
        sendStatusLine(st);
    }
}
#endif

// ============================================================================
// ARDUINO SETUP & LOOP
// ============================================================================
// HAI HÀM TIÊU CHUẨN CỦA ARDUINO: `setup()` (CHẠY 1 LẦN KHI BẬT NGUỒN) VÀ `loop()` (CHẠY LẶP VÔ HẠN)
// ============================================================================

// TẠI SAO CẦN: Khởi tạo cổng USB Serial debug, khởi động mạch động cơ STC8 + hiệu chuẩn IMU (~2.5s),
//   và thiết lập riêng cho chế độ chạy đang được chọn bởi `ACTIVE_RUN_MODE`.
void setup() {
    // Khởi động cổng USB Hardware Serial (D0/D1) ở tốc độ 115200 bps để in log ra máy tính (Serial Monitor).
    Serial.begin(ARDUINO_SERIAL_BAUD);

// Nhánh khởi động dành riêng cho CHẾ ĐỘ 4 (sản phẩm giao tiếp ESP32-C6):
#if ACTIVE_RUN_MODE == MODE_UART_CONTROL
    // In biểu ngữ khởi động ra máy tính (tất cả chuỗi dùng `F(...)` để nằm ở Flash).
    Serial.println(F("=================================================="));
    Serial.println(F("  Arduino Uno Driver (ESP32 Link on D7 RX / D4 TX)"));
    Serial.println(F("=================================================="));
    Serial.println(F("Calibrating STC8 + Grove IMU (~2.5s)..."));

    // Khởi tạo mạch động cơ STC8 (Software I2C D3/D5) và cảm biến Grove IMU (Hardware I2C A4/A5 + đo bias ~1.5s).
    initCarMotion();
    // Đưa máy trạng thái không chặn về `CAR_MODE_IDLE` và chắc chắn 4 bánh đang dừng.
    cancelMotion();

    // Khởi động cổng `SoftwareSerial` nối với ESP32-C6 ở 19200 bps (tốc độ ổn định nhất cho RX phần mềm trên Uno 16 MHz).
    espSerial.begin(INTER_MCU_UART_BAUD);
    // Kích hoạt lắng nghe ngắt chân RX (D7) của `espSerial`.
    espSerial.listen();
    // Xả sạch mọi byte rác có thể xuất hiện trên đường dây trong lúc ESP32 hoặc Uno đang bật nguồn/khởi động.
    while (espSerial.available() > 0) {
        espSerial.read();
    }
    // Khởi tạo đồng hồ watchdog và đồng hồ gửi telemetry bằng thời điểm hiện tại.
    last_cmd_ms    = millis();
    last_status_ms = millis();

    // Gửi gói tin bắt tay `RDY,<0|1>\n` sang ESP32-C6 báo rằng Arduino Uno đã hiệu chuẩn IMU xong và sẵn sàng nhận lệnh!
    espSerial.print(F("RDY,"));
    espSerial.println(isCarImuReady() ? 1 : 0);

    // In xác nhận hoàn tất khởi động ra Serial Monitor trên PC để người vận hành theo dõi.
    Serial.print(F("Ready! IMU="));
    Serial.print(isCarImuReady() ? F("YES") : F("NO"));
    Serial.println(F(" | ESP32 SoftwareSerial @ 19200 bps (D7=RX, D4=TX)"));
#else
    // Nhánh khởi động dùng chung cho các chế độ thử nghiệm / hiệu chuẩn (MODE 1, 2, 3):
    Serial.println(F("=================================================="));
    Serial.println(F("  Arduino Uno Mecanum Car + Grove IMU 9-DOF       "));
    Serial.println(F("=================================================="));
    // Nhắc người dùng giữ xe đứng yên hoàn toàn trong ~2.5 giây đầu để đo độ lệch tĩnh (bias) của Gyro Z chính xác.
    Serial.println(F("Keep car still for ~2.5s (driver + Gyro Z bias calibration)..."));

    // Khởi tạo mạch động cơ và hiệu chuẩn cảm biến IMU.
    initCarMotion();
    // In ngay ảnh chụp thông số IMU sau khi hiệu chuẩn xong để kiểm tra.
    printImuSnapshot();

    // Cảnh báo nếu không tìm thấy cảm biến IMU trên bus I2C A4/A5 (xe sẽ tự động chuyển sang chạy vòng hở dự phòng).
    if (!isCarImuReady()) {
        Serial.println(F("WARNING: Grove IMU not detected on A4/A5 -> Open-loop fallback active."));
    // Nếu có IMU nhưng người dùng chưa bật `MAG_CALIBRATED` = 1, nhắc rằng xe đang chỉ dùng Gyro Z (chưa trộn la bàn).
    } else if (!MAG_CALIBRATED) {
        Serial.println(F("NOTE: MAG_CALIBRATED=0 -> Running Gyro Z only. Run MODE_IMU_CALIBRATE to calibrate AK09918."));
    }

// In thông báo hướng dẫn riêng theo từng chế độ 1, 2, hoặc 3:
#if ACTIVE_RUN_MODE == MODE_IMU_CALIBRATE
    Serial.println(F("\n[MODE_IMU_CALIBRATE] Motors OFF. Slowly rotate the car 360 deg on a flat floor!"));
#elif ACTIVE_RUN_MODE == MODE_DEMO_LOOP
    Serial.println(F("\n[MODE_DEMO_LOOP] Starting closed-loop demo in 2 seconds..."));
    // Chờ 2 giây trước khi bắt đầu chạy Demo (vẫn đọc IMU 100 Hz trong lúc chờ).
    pauseWithImuTracking(2000);
#elif ACTIVE_RUN_MODE == MODE_SERIAL_TEST
    Serial.println(F("\n[MODE_SERIAL_TEST] Ready for commands."));
    // In danh sách các lệnh có thể gõ vào Serial Monitor.
    printSerialHelp();
#endif
#endif
}

// TẠI SAO CẦN: Vòng lặp vô hạn của Arduino, được gọi lặp đi lặp lại ngay sau khi `setup()` kết thúc.
// HOẠT ĐỘNG: Dựa trên `ACTIVE_RUN_MODE` lúc biên dịch để gọi đúng vòng xử lý của chế độ tương ứng.
void loop() {
#if ACTIVE_RUN_MODE == MODE_IMU_CALIBRATE
    // Chế độ 1: liên tục đọc min/max từ kế 100 Hz và in khối `#define` hiệu chuẩn.
    runCalibrateLoop();
#elif ACTIVE_RUN_MODE == MODE_DEMO_LOOP
    // Chế độ 2: chạy 1 chu trình Demo 6 động tác, nghỉ 3 giây (có theo dõi IMU) rồi lặp lại.
    executeDemoCycle();
    Serial.println(F("Pausing 3 seconds before next cycle..."));
    pauseWithImuTracking(CYCLE_PAUSE_MS);
#elif ACTIVE_RUN_MODE == MODE_SERIAL_TEST
    // Chế độ 3: vừa cập nhật IMU 100 Hz vừa lắng nghe lệnh gõ từ Serial Monitor PC.
    runSerialLoop();
#elif ACTIVE_RUN_MODE == MODE_UART_CONTROL
    // Chế độ 4 (sản phẩm): chạy vòng điều khiển không chặn 100 Hz + cầu nối UART ESP32-C6 + watchdog an toàn.
    runUartControlLoop();
#endif
}
