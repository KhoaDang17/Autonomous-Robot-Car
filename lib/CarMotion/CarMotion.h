// ============================================================================
// TỔNG QUAN FILE: lib/CarMotion/CarMotion.h
// ============================================================================
// Vai trò trong hệ thống Arduino Uno Driver:
//   Đây là file tiêu đề (header file - .h) khai báo toàn bộ giao diện lập trình
//   (API) điều khiển chuyển động của xe robot tự hành 4 bánh Mecanum.
//   Trong C++, file .h đóng vai trò như "bản mục lục / hợp đồng": nó khai báo
//   tên hàm, kiểu dữ liệu, tham số đầu vào/đầu ra để các file khác (như
//   src/Arduino_Driver/main.cpp) có thể #include và gọi dùng; còn phần code
//   thực thi chi tiết nằm trong file CarMotion.cpp.
//
// Hệ thống Arduino Uno Driver gồm 5 lớp chức năng được khai báo tại đây:
//   1. Khởi tạo & động học 4 bánh Mecanum mức thấp:
//      - Giao tiếp mạch điều khiển động cơ STC8 qua Software I2C (chân D3/D5).
//      - Giao tiếp cảm biến Grove IMU 9-DOF qua Hardware I2C (chân A4/A5).
//      - Trộn vận tốc (vx, vy, omega) ra 4 bánh Mecanum, tự chuẩn hóa khi > 255.
//   2. Điều khiển vòng kín bằng IMU tần số 100 Hz (chu kỳ 10 ms):
//      - Bộ điều khiển PD giữ hướng thẳng khi tiến/lùi/đi ngang.
//      - Xoay góc tại chỗ vòng kín có giảm tốc tỷ lệ (P), chống trượt và timeout.
//   3. Các hàm di chuyển dạng CHẶN (blocking) theo thời gian (ms):
//      - Dùng trong chế độ kiểm thử (MODE_DEMO_LOOP, MODE_SERIAL_TEST).
//   4. Các hàm di chuyển theo quãng đường (cm) / góc xoay (độ):
//      - Quy đổi cm -> ms dựa trên tốc độ hiệu chuẩn và vùng chết PWM deadzone.
//   5. API điều khiển thời gian thực KHÔNG CHẶN (non-blocking) cho ESP32-C6:
//      - Dùng máy trạng thái (enum CarControlMode) chạy bên trong loop() để
//        vừa điều khiển PD / xoay góc 100 Hz vừa nhận lệnh UART SoftwareSerial
//        từ bộ não ESP32-C6 (chế độ MODE_UART_CONTROL) mà không bao giờ bị treo.
// ============================================================================

// Cơ chế Include Guard (bảo vệ chống nạp trùng):
// #ifndef ("if not defined"): nếu macro CAR_MOTION_H chưa từng được định nghĩa
// thì mới biên dịch phần nội dung bên trong. Nếu file này lỡ bị #include nhiều
// lần ở nhiều nơi khác nhau, trình biên dịch sẽ bỏ qua các lần sau để tránh lỗi
// khai báo trùng lặp (redefinition error).
#ifndef CAR_MOTION_H
// Định nghĩa macro CAR_MOTION_H để đánh dấu file này đã được nạp rồi.
#define CAR_MOTION_H

// Dấu ngoặc nhọn <...> dùng để nạp thư viện hệ thống / thư viện chuẩn.
// Arduino.h cung cấp các kiểu dữ liệu cơ bản (uint8_t, bool...) và hàm Arduino
// (millis, micros, delay, constrain, abs, max...).
#include <Arduino.h>
// Dấu ngoặc kép "..." dùng để nạp file header nằm trong chính dự án này.
// ArduinoPinConfig.h chứa các hằng số cấu hình chân cắm (D3/D5, D7/D4), tham số
// PID/PD, ROTATE_TIMEOUT_MS, tốc độ hiệu chuẩn...
#include "ArduinoPinConfig.h"

// ============================================================================
// INITIALIZATION & LOW-LEVEL MECANUM KINEMATICS
// ============================================================================
// NHÓM 1: KHỞI TẠO HỆ THỐNG & ĐỘNG HỌC BÁNH MECANUM MỨC THẤP
// ============================================================================

/**
 * Initialize the MecanumCar_v2 motor driver (Software I2C on D3/D5) and
 * the Grove IMU 9-DOF sensor fusion module (Hardware I2C on A4/A5).
 */
// TẠI SAO CẦN: Phải khởi động phần cứng mạch lái động cơ STC8 và hiệu chuẩn
//   điểm 0 (bias) của con quay hồi chuyển IMU trước khi xe bắt đầu chạy.
// HOẠT ĐỘNG: Gọi car.Init(), dừng an toàn 4 bánh, rồi gọi initImuHeading()
//   để cấu hình ICM20600 + AK09918 và đo bias lúc đứng yên (~1.5 - 2.5 giây).
// CÚ PHÁP: `void` nghĩa là hàm không trả về giá trị nào; `()` không có tham số.
void initCarMotion();

/** Return true if the Grove IMU 9-DOF was detected and calibrated on startup. */
// TẠI SAO CẦN: Cho phép các module khác (như main.cpp) kiểm tra xem cảm biến
//   IMU có hoạt động bình thường không để báo về ESP32 hoặc chuyển sang chạy
//   vòng hở (open-loop) dự phòng nếu IMU bị lỏng dây / lỗi.
// HOẠT ĐỘNG: Trả về giá trị của biến nội bộ `imu_available`.
// CÚ PHÁP: `bool` là kiểu logic chỉ có 2 giá trị `true` (đúng) hoặc `false` (sai).
bool isCarImuReady();

/** Immediately stop all four Mecanum wheels. */
// TẠI SAO CẦN: Cần một lệnh dừng khẩn cấp gọn nhẹ ở mức thấp cho cả 4 động cơ.
// HOẠT ĐỘNG: Gửi lệnh PWM = 0 tới cả 4 bánh thông qua `car.Stop()`.
void stopCar();

/** Apply the same PWM speed (0 - 255) to all four Mecanum wheels. */
// TẠI SAO CẦN: Tương thích với các hàm tiện ích của thư viện MecanumCar_v2 khi
//   muốn đặt cùng một tốc độ PWM cho cả 4 bánh xe.
// HOẠT ĐỘNG: Gán cùng giá trị `pwm` cho 4 biến tốc độ toàn cục của thư viện xe.
// CÚ PHÁP: `uint8_t` là số nguyên không dấu 8-bit (unsigned 8-bit integer),
//   lưu được giá trị từ 0 đến 255 — khớp chính xác dải xung PWM của Arduino.
void setAllWheelSpeeds(uint8_t pwm);

/**
 * Drive all 4 Mecanum wheels from signed velocity commands:
 *   vx    : +forward / -backward (-255 .. +255)
 *   vy    : +strafe right / -strafe left (-255 .. +255)
 *   omega : +rotate left CCW / -rotate right CW (-255 .. +255)
 * Automatically normalizes wheel outputs proportionally if any wheel > 255.
 */
// TẠI SAO CẦN: Xe Mecanum có thể đồng thời đi tới/lùi (vx), trượt ngang (vy)
//   và xoay quanh trục (omega). Hàm này biến 3 thành phần vận tốc trực quan đó
//   thành chiều quay + tốc độ PWM riêng cho từng bánh (trước-trái, sau-trái,
//   trước-phải, sau-phải).
// HOẠT ĐỘNG: Áp dụng ma trận động học ngược Mecanum; nếu tổng tín hiệu bánh nào
//   vượt quá 255 thì chia tỷ lệ cả 4 bánh cùng lúc để giữ đúng hướng di chuyển
//   thay vì cắt cụt (clipping) gây méo quỹ đạo.
// CÚ PHÁP: `int` trên Arduino Uno là số nguyên có dấu 16-bit (-32768..+32767),
//   dùng dấu âm/dương để biểu diễn chiều chuyển động của vx, vy, omega.
void driveMecanum(int vx, int vy, int omega);

/**
 * Estimate motor run duration (ms) for a target distance (cm) or angle (deg)
 * at the given PWM, scaled from the reference speed measured at CALIBRATION_REF_PWM.
 */
// TẠI SAO CẦN: Xe không gắn encoder đo vòng quay bánh xe, nên để đi được một
//   quãng đường (cm) hoặc góc quay (độ, khi mất IMU), ta phải ước lượng thời
//   gian cần cấp điện cho động cơ (tính bằng mili-giây).
// HOẠT ĐỘNG: Quy đổi tốc độ từ mức PWM chuẩn (CALIBRATION_REF_PWM) sang mức
//   `pwm` hiện tại có trừ vùng chết ma sát tĩnh (MOTOR_PWM_DEADZONE), sau đó
//   tính thời gian = (mục tiêu / tốc độ ước lượng) * 1000 ms.
// CÚ PHÁP:
//   - `unsigned long`: số nguyên không dấu 32-bit (0 .. ~4.29 tỷ), kiểu chuẩn
//     để lưu thời gian mili-giây/micro-giây trong Arduino (khớp `millis()`).
//   - `float`: số thực dấu phẩy động 32-bit (có phần thập phân, ví dụ 30.5f).
unsigned long estimateDurationMs(float target_amount, float speed_at_ref_pwm, uint8_t pwm);

// ============================================================================
// CLOSED-LOOP IMU MOVEMENT HELPERS
// ============================================================================
// NHÓM 2: CÁC HÀM HỖ TRỢ DI CHUYỂN VÒNG KÍN DÙNG CẢM BIẾN IMU (DẠNG BLOCKING)
// ============================================================================

/**
 * Drive at (vx, vy) for duration_ms while holding the starting heading with
 * a 100 Hz PD controller using fused IMU Yaw & Gyro Z.
 * Falls back to open-loop driving if the IMU is not connected.
 */
// TẠI SAO CẦN: Bánh Mecanum rất dễ bị lệch hướng do sàn trơn không đều hoặc
//   4 động cơ có ma sát khác nhau. Hàm này tự động bẻ lái bù (omega) để xe đi
//   thẳng tắp hoặc trượt ngang không bị xoay mũi.
// HOẠT ĐỘNG: Khóa góc Yaw ban đầu làm mục tiêu; cứ mỗi 10 ms (100 Hz) đọc IMU,
//   tính sai số góc và dùng bộ điều khiển PD (tỷ lệ P + đạo hàm giảm chấn D
//   từ vận tốc góc Gyro Z) để tạo lệnh xoay bù `omega`. Nếu không có IMU thì
//   tự hạ cấp xuống chạy vòng hở theo `delay(duration_ms)`.
void moveWithHeadingHoldMs(int vx, int vy, unsigned long duration_ms);

/**
 * Rotate in place by delta_deg (+CCW left / -CW right) using closed-loop
 * IMU feedback, proportional ramp-down, and safety timeout.
 * Falls back to open-loop timed rotation if the IMU is not connected.
 */
// TẠI SAO CẦN: Xoay xe tại chỗ một góc chính xác (ví dụ 90 độ) bất kể pin yếu
//   hay sàn ma sát cao — điều mà xoay theo thời gian (open-loop) rất dễ sai lệch.
// HOẠT ĐỘNG: Tính góc đích `target_yaw = yaw_hiện_tại + delta_deg`. Chạy vòng
//   lặp 100 Hz giảm dần tốc độ PWM theo tỷ lệ với sai số góc (P-controller),
//   dừng lại khi sai số nằm trong ngưỡng dung sai đủ `ROTATE_SETTLE_TICKS` nhịp
//   liên tiếp, hoặc cưỡng bức dừng nếu quá thời gian an toàn `timeout_ms`.
// CÚ PHÁP: `unsigned long timeout_ms = ROTATE_TIMEOUT_MS` là tham số có giá trị
//   mặc định (default argument): người gọi có thể bỏ qua tham số thứ 3, trình
//   biên dịch sẽ tự điền `ROTATE_TIMEOUT_MS` (4500 ms).
void rotateByDegClosedLoop(float delta_deg, uint8_t max_pwm,
                           unsigned long timeout_ms = ROTATE_TIMEOUT_MS);

// ============================================================================
// TIME-BASED MOVEMENT FUNCTIONS (DURATION IN MILLISECONDS + PWM)
// ============================================================================
// NHÓM 3: CÁC HÀM DI CHUYỂN THEO THỜI GIAN (MS) + TỐC ĐỘ PWM (DẠNG BLOCKING)
// ============================================================================
// TẠI SAO CẦN: Cung cấp giao diện thân thiện, dễ đọc cho người dùng khi test
//   trực tiếp qua Serial Monitor hoặc chạy bài Demo.
// HOẠT ĐỘNG: Các hàm này đều là lớp bọc (wrapper) gọi xuống
//   `moveWithHeadingHoldMs(...)` (cho 4 hướng tịnh tiến có giữ thẳng) hoặc
//   `executeOpenOrTrackedSpin(...)` (cho 2 hướng xoay theo thời gian).

/** Move straight forward for duration_ms at the given PWM (0 - 255), then stop. */
// Tiến thẳng trong `duration_ms` mili-giây ở tốc độ `pwm` (có giữ hướng IMU), rồi dừng.
void moveForwardForMs(unsigned long duration_ms, uint8_t pwm);

/** Move straight backward for duration_ms at the given PWM (0 - 255), then stop. */
// Lùi thẳng trong `duration_ms` mili-giây ở tốc độ `pwm` (có giữ hướng IMU), rồi dừng.
void moveBackwardForMs(unsigned long duration_ms, uint8_t pwm);

/** Strafe sideways to the right for duration_ms at the given PWM (0 - 255), then stop. */
// Trượt ngang sang phải trong `duration_ms` mili-giây ở tốc độ `pwm` (giữ thẳng mũi), rồi dừng.
void strafeRightForMs(unsigned long duration_ms, uint8_t pwm);

/** Strafe sideways to the left for duration_ms at the given PWM (0 - 255), then stop. */
// Trượt ngang sang trái trong `duration_ms` mili-giây ở tốc độ `pwm` (giữ thẳng mũi), rồi dừng.
void strafeLeftForMs(unsigned long duration_ms, uint8_t pwm);

/** Rotate clockwise (right) in place for duration_ms at the given PWM (0 - 255), then stop. */
// Xoay tại chỗ sang phải (cùng chiều kim đồng hồ - CW) trong `duration_ms` ms ở tốc độ `pwm`.
void rotateRightForMs(unsigned long duration_ms, uint8_t pwm);

/** Rotate counter-clockwise (left) in place for duration_ms at the given PWM (0 - 255), then stop. */
// Xoay tại chỗ sang trái (ngược chiều kim đồng hồ - CCW) trong `duration_ms` ms ở tốc độ `pwm`.
void rotateLeftForMs(unsigned long duration_ms, uint8_t pwm);

// ============================================================================
// DISTANCE / ANGLE-BASED MOVEMENT FUNCTIONS
// ============================================================================
// NHÓM 4: CÁC HÀM DI CHUYỂN THEO QUÃNG ĐƯỜNG (CM) / GÓC XOAY (ĐỘ)
// ============================================================================
// TẠI SAO CẦN: Cho phép ra lệnh theo đơn vị vật lý trực quan (cm, độ) thay vì
//   phải tự nhẩm mili-giây.
// HOẠT ĐỘNG: Với tiến/lùi/ngang, gọi `estimateDurationMs()` đổi cm -> ms rồi
//   chạy có giữ hướng IMU. Với xoay trái/phải, gọi thẳng `rotateByDegClosedLoop()`.

/** Move straight forward by approximately distance_cm at PWM (IMU heading-held), then stop. */
// Tiến thẳng một khoảng xấp xỉ `distance_cm` cm ở tốc độ `pwm` (giữ hướng bằng IMU), rồi dừng.
void moveForwardCm(float distance_cm, uint8_t pwm);

/** Move straight backward by approximately distance_cm at PWM (IMU heading-held), then stop. */
// Lùi thẳng một khoảng xấp xỉ `distance_cm` cm ở tốc độ `pwm` (giữ hướng bằng IMU), rồi dừng.
void moveBackwardCm(float distance_cm, uint8_t pwm);

/** Strafe sideways to the right by approximately distance_cm at PWM (IMU heading-held), then stop. */
// Trượt ngang sang phải xấp xỉ `distance_cm` cm ở tốc độ `pwm` (giữ hướng bằng IMU), rồi dừng.
void strafeRightCm(float distance_cm, uint8_t pwm);

/** Strafe sideways to the left by approximately distance_cm at PWM (IMU heading-held), then stop. */
// Trượt ngang sang trái xấp xỉ `distance_cm` cm ở tốc độ `pwm` (giữ hướng bằng IMU), rồi dừng.
void strafeLeftCm(float distance_cm, uint8_t pwm);

/** Rotate clockwise (right) in place by angle_deg (IMU closed-loop if ready), then stop. */
// Xoay phải (CW) tại chỗ đúng `angle_deg` độ (vòng kín IMU nếu sẵn sàng), rồi dừng.
void rotateRightDeg(float angle_deg, uint8_t pwm);

/** Rotate counter-clockwise (left) in place by angle_deg (IMU closed-loop if ready), then stop. */
// Xoay trái (CCW) tại chỗ đúng `angle_deg` độ (vòng kín IMU nếu sẵn sàng), rồi dừng.
void rotateLeftDeg(float angle_deg, uint8_t pwm);

// ============================================================================
// NON-BLOCKING REAL-TIME CONTROL API (FOR ESP32-C6 UART BRIDGE)
// ============================================================================
// NHÓM 5: API ĐIỀU KHIỂN THỜI GIAN THỰC KHÔNG CHẶN (CHO CẦU NỐI UART ESP32-C6)
// ============================================================================
// TẠI SAO CẦN: Khi Arduino Uno làm Driver nhận lệnh liên tục từ ESP32-C6 (lệnh
//   dừng khẩn cấp `S`, đổi vận tốc `V,...` khi LiDAR thấy vật cản), ta KHÔNG
//   ĐƯỢC dùng vòng lặp `while` hay `delay()` chặn CPU, vì làm vậy sẽ bỏ lỡ gói
//   tin SoftwareSerial gửi tới. Nhóm API này dùng máy trạng thái (State Machine)
//   chạy từng bước siêu nhanh bên trong `loop()`.

// TẠI SAO CẦN `enum CarControlMode`: Liệt kê 4 trạng thái hoạt động có thể có
//   của máy trạng thái điều khiển không chặn, giúp code dễ đọc và tránh nhầm số.
// CÚ PHÁP: `enum Tên : uint8_t` là cú pháp C++11 quy định kiểu lưu trữ bên dưới
//   chỉ chiếm 1 byte (`uint8_t`) thay vì mặc định 2 byte (`int`), giúp tiết kiệm
//   bộ nhớ SRAM (chỉ có 2 KB) trên vi điều khiển ATmega328P của Arduino Uno.
enum CarControlMode : uint8_t {
    // 0: Trạng thái đứng yên (nhàn rỗi), 4 động cơ đều tắt.
    CAR_MODE_IDLE          = 0,
    // 1: Chạy vận tốc vòng hở (nhận trực tiếp vx, vy, omega mà không khóa hướng PD).
    CAR_MODE_VELOCITY_OPEN = 1,
    // 2: Chạy vận tốc có khóa giữ hướng PD 100 Hz (dùng IMU tự bù omega khi đi thẳng/ngang).
    CAR_MODE_VELOCITY_HOLD = 2,
    // 3: Đang thực hiện lệnh xoay tại chỗ theo góc đặt trước (vòng kín IMU hoặc dự phòng vòng hở).
    CAR_MODE_ROTATING      = 3
};

// TẠI SAO CẦN `struct CarControlStatus`: Gom tất cả thông tin trạng thái mới
//   nhất của bộ điều khiển thành 1 cấu trúc duy nhất để hàm `updateCarControlLoop()`
//   và `getCarControlStatus()` trả về gọn gàng cho `main.cpp` gửi về ESP32-C6.
// CÚ PHÁP: `struct` (cấu trúc) là kiểu dữ liệu do người dùng tự định nghĩa, chứa
//   nhiều trường (field) có thể khác kiểu dữ liệu nằm liền kề nhau.
struct CarControlStatus {
    // Trạng thái hiện tại của máy trạng thái (IDLE / VELOCITY_OPEN / VELOCITY_HOLD / ROTATING).
    CarControlMode mode;
    // Góc hướng hiện tại (Yaw, đơn vị độ, trong khoảng (-180, +180]) đã lọc từ IMU.
    float          yaw_deg;
    // Cờ báo cảm biến IMU có sẵn sàng hay không (true = có IMU, false = chạy dự phòng).
    bool           imu_ready;
    // Cờ xung (one-shot flag): chỉ bằng `true` đúng 1 lần ngay khi lệnh xoay `R` vừa hoàn tất
    // để `main.cpp` gửi bản tin `DONE,R,<yaw>` báo cho ESP32-C6 biết.
    bool           rotate_just_finished;
};

/**
 * Command continuous velocity (vx, vy, omega) without blocking loop().
 * When hold_heading is true and omega == 0 (and IMU is ready), latches the
 * current heading on entry and runs 100 Hz PD heading hold continuously.
 */
// TẠI SAO CẦN: Xử lý gói tin `V,<vx>,<vy>,<omega>,<hold>` từ ESP32-C6 mà trả
//   về ngay lập tức (không chờ động cơ chạy xong).
// HOẠT ĐỘNG: Lưu vận tốc mục tiêu (đã ép vào [-255, 255]). Nếu `hold_heading`
//   bật, `omega == 0` và IMU sẵn sàng thì chốt góc Yaw hiện tại (chỉ chốt lúc
//   mới bước vào chế độ HOLD) để bộ PD 100 Hz giữ thẳng liên tục; ngược lại
//   xuất trực tiếp ra 4 bánh ở chế độ OPEN.
void startVelocityDrive(int vx, int vy, int omega, bool hold_heading);

/**
 * Start a non-blocking closed-loop IMU rotation by delta_deg (+CCW left / -CW right).
 * Falls back to non-blocking open-loop timed rotation if the IMU is unavailable.
 */
// TẠI SAO CẦN: Xử lý gói tin `R,<delta_deg>,<pwm>` từ ESP32-C6 theo kiểu không
//   chặn, để trong lúc xe đang xoay, ESP32 vẫn có thể gửi lệnh `S` dừng khẩn cấp
//   hoặc nhận telemetry trạng thái.
// HOẠT ĐỘNG: Khởi tạo góc đích `nb_target_yaw`, đồng hồ timeout và chuyển máy
//   trạng thái sang `CAR_MODE_ROTATING`. Các bước xoay thực tế sẽ được cập nhật
//   dần mỗi 10 ms trong `updateCarControlLoop()`.
void startRotateByDeg(float delta_deg, uint8_t max_pwm,
                      unsigned long timeout_ms = ROTATE_TIMEOUT_MS);

/** Immediately cancel any active non-blocking command and stop all motors. */
// TẠI SAO CẦN: Hủy ngay mọi lệnh vận tốc hoặc lệnh xoay đang chạy (dùng khi
//   nhận lệnh `S`, khi vận tốc toàn 0, hoặc khi watchdog timeout mất sóng ESP32).
// HOẠT ĐỘNG: Đưa máy trạng thái về `CAR_MODE_IDLE`, xóa vận tốc về 0 và dừng 4 bánh.
void cancelMotion();

/**
 * Must be called repeatedly from Arduino loop().
 * Advances the 100 Hz IMU filter and executes active velocity heading-hold
 * or closed-loop rotation controllers without blocking UART reception.
 */
// TẠI SAO CẦN: Đây là "nhịp tim" thời gian thực 100 Hz của bộ điều khiển không chặn.
// HOẠT ĐỘNG: Được gọi liên tục ở mỗi vòng `loop()`. Dùng `micros()` kiểm tra xem
//   đã đủ chu kỳ 10 ms (`CONTROL_LOOP_PERIOD_US`) chưa; nếu chưa thì trả về ngay
//   (không chặn UART); nếu đủ thì cập nhật bộ lọc IMU và thực thi bộ điều khiển
//   PD giữ hướng hoặc xoay góc vòng kín tùy theo `nb_mode`, rồi trả về `CarControlStatus`.
CarControlStatus updateCarControlLoop();

/** Read latest controller status snapshot without waiting for the next 100 Hz tick. */
// TẠI SAO CẦN: Cho phép `main.cpp` lấy nhanh ảnh chụp trạng thái hiện tại
//   (ví dụ khi nhận lệnh hỏi `H`, reset góc `Z`, hoặc kiểm tra watchdog) mà
//   không cần đợi tới chu kỳ 10 ms tiếp theo hay đọc lại I2C.
// HOẠT ĐỘNG: Đóng gói các biến trạng thái đang lưu sẵn trong RAM vào `CarControlStatus` và trả về.
CarControlStatus getCarControlStatus();

// Kết thúc khối Include Guard tương ứng với `#ifndef CAR_MOTION_H` ở đầu file.
#endif // CAR_MOTION_H
