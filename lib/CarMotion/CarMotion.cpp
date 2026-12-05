// ============================================================================
// TỔNG QUAN FILE: lib/CarMotion/CarMotion.cpp
// ============================================================================
// Vai trò trong hệ thống Arduino Uno Driver:
//   Đây là file cài đặt chi tiết (implementation - .cpp) cho toàn bộ các hàm
//   đã khai báo trong CarMotion.h. File này là "bộ não điều khiển chuyển động
//   tầng thấp" trên Arduino Uno, trực tiếp điều khiển 4 bánh xe Mecanum thông
//   qua mạch lái STC8 và cảm biến quán tính Grove IMU 9-DOF.
//
// Các cơ chế kỹ thuật chính được cài đặt trong file này:
//   1. Động học ngược 4 bánh Mecanum (`driveMecanum`):
//      - Trộn 3 thành phần vận tốc (vx tiến/lùi, vy ngang, omega xoay) ra 4 bánh.
//      - Chuẩn hóa tỷ lệ (proportional normalization) bằng số nguyên 32-bit `long`
//        khi có bánh vượt 255 để không làm tràn `int` 16-bit và giữ đúng hướng đi.
//   2. Ước lượng thời gian di chuyển vòng hở (`estimateDurationMs`):
//      - Bù vùng chết PWM ma sát tĩnh (`MOTOR_PWM_DEADZONE`) để ước lượng thời
//        gian chạy gần đúng cho khoảng cách (cm) hoặc góc (độ) khi không có encoder.
//   3. Điều khiển vòng kín IMU tần số 100 Hz (chu kỳ 10.000 us = 10 ms):
//      - Bộ điều khiển PD giữ thẳng hướng (`moveWithHeadingHoldMs`): P sửa sai số
//        góc Yaw, D lấy vận tốc góc Gyro Z để giảm chấn chống lắc đuôi.
//      - Bộ điều khiển xoay góc tại chỗ (`rotateByDegClosedLoop`): giảm tốc tỷ lệ
//        khi gần đích, giữ tốc độ tối thiểu vượt ma sát (`ROTATE_MIN_PWM`), đếm số
//        nhịp ổn định (`ROTATE_SETTLE_TICKS`) và giới hạn thời gian an toàn (`timeout_ms`).
//   4. Máy trạng thái KHÔNG CHẶN 100 Hz (`updateCarControlLoop` và các biến `nb_*`):
//      - Phục vụ chế độ sản phẩm `MODE_UART_CONTROL`, giúp Arduino Uno vừa nhận
//        lệnh UART SoftwareSerial từ ESP32-C6 liên tục, vừa duy trì vòng điều khiển
//        PD / xoay góc đúng nhịp 100 Hz mà không bao giờ dừng CPU bằng `delay()`.
// ============================================================================

// Nạp file header tương ứng của chính module này để kiểm tra khớp chữ ký hàm.
#include "CarMotion.h"
// Nạp module cảm biến IMU để gọi `initImuHeading`, `updateImuHeading`, `getImuState`, `wrapAngle180`.
#include "ImuHeading.h"
// Nạp thư viện mạch lái 4 động cơ Mecanum dùng chip STC8 qua Software I2C.
#include "MecanumCar_v2.h"

// Nạp thư viện toán học chuẩn C (<math.h>) để dùng hàm `fabsf()` (trị tuyệt đối kiểu float).
#include <math.h>

// Single static driver instance using Software I2C pins from ArduinoPinConfig.h
// Giải thích: Tạo duy nhất 1 đối tượng `car` thuộc lớp `mecanumCar`, truyền vào 2 chân
// Software I2C (D3 = SDA, D5 = SCL) lấy từ ArduinoPinConfig.h.
// CÚ PHÁP: Từ khóa `static` ở phạm vi ngoài hàm (file scope) giới hạn biến này CHỈ nhìn
// thấy bên trong file CarMotion.cpp (internal linkage), tránh xung đột tên với file khác.
static mecanumCar car(CAR_I2C_SDA_PIN, CAR_I2C_SCL_PIN);
// Biến cờ nội bộ lưu trạng thái cảm biến IMU đã phát hiện và hiệu chuẩn thành công hay chưa.
// Khởi tạo mặc định là `false` (chưa sẵn sàng) cho đến khi `initCarMotion()` chạy xong.
static bool imu_available = false;

/**
 * Run a constant (vx, vy, omega) drive for duration_ms while keeping the
 * 100 Hz IMU heading filter updated when the IMU is connected.
 */
// TẠI SAO CẦN HÀM NÀY: Khi xoay xe theo thời gian cố định (`rotateRightForMs` / `rotateLeftForMs`)
//   hoặc xoay vòng hở dự phòng, nếu dùng `delay(duration_ms)` thì CPU bị ngủ hoàn toàn và
//   bộ lọc tích phân góc Yaw của IMU sẽ bị "mù" trong lúc xe đang quay, làm sai lệch góc Yaw
//   sau đó. Hàm này giúp vẫn xoay đều theo thời gian nhưng vẫn đọc IMU liên tục 100 Hz.
// HOẠT ĐỘNG: Nếu không có IMU thì chạy `driveMecanum` + `delay`. Nếu có IMU thì dùng vòng
//   `while` kiểm tra `millis()` và gọi `updateImuHeading(dt)` đúng mỗi 10 ms qua `micros()`.
// CÚ PHÁP: `static void` nghĩa là hàm hỗ trợ nội bộ (private helper), chỉ dùng trong file này.
static void executeOpenOrTrackedSpin(int omega, unsigned long duration_ms) {
    // Kiểm tra điều kiện biên: nếu thời gian bằng 0 hoặc tốc độ xoay bằng 0 thì dừng xe và thoát ngay.
    if (duration_ms == 0 || omega == 0) {
        // Dừng cả 4 bánh xe qua mạch STC8.
        car.Stop();
        // Kết thúc hàm sớm (early return).
        return;
    }

    // Nhánh dự phòng vòng hở: dấu `!` là phép phủ định (NOT) -> nếu KHÔNG có IMU.
    if (!imu_available) {
        // Cấp lệnh xoay tại chỗ (vx=0, vy=0, chỉ có omega).
        driveMecanum(0, 0, omega);
        // Chờ đủ `duration_ms` mili-giây (chặn CPU vì không có IMU để cập nhật).
        delay(duration_ms);
        // Hết thời gian thì dừng cả 4 bánh.
        car.Stop();
        // Thoát hàm.
        return;
    }

    // Ghi mốc thời gian bắt đầu tính bằng mili-giây (`millis()`) để đo tổng thời gian xoay.
    unsigned long start_ms = millis();
    // Ghi mốc thời gian vòng lặp gần nhất tính bằng micro-giây (`micros()`) để giữ nhịp 100 Hz.
    unsigned long prev_us  = micros();
    // Bắt đầu xoay tại chỗ với vận tốc góc `omega` (không tiến, không đi ngang).
    driveMecanum(0, 0, omega);

    // Vòng lặp chạy cho đến khi thời gian trôi qua >= `duration_ms`.
    // LƯU Ý KỸ THUẬT: Luôn dùng phép trừ `millis() - start_ms < duration_ms` (số không dấu)
    // thay vì `millis() < start_ms + duration_ms` để an toàn ngay cả khi `millis()` tràn số sau ~49 ngày.
    while (millis() - start_ms < duration_ms) {
        // Đọc thời điểm hiện tại theo micro-giây.
        unsigned long now_us = micros();
        // Nếu chưa đủ 1 chu kỳ điều khiển (`CONTROL_LOOP_PERIOD_US` = 10.000 us = 10 ms)...
        if (now_us - prev_us < CONTROL_LOOP_PERIOD_US) {
            // ...thì nhảy sang lượt lặp tiếp theo để chờ đúng nhịp 100 Hz.
            continue;
        }
        // Tính khoảng thời gian thực tế `dt` (đơn vị giây): ép hiệu micro-giây sang `float`
        // rồi nhân `1e-6f` (tức $10^{-6}$, đổi từ micro-giây sang giây; hậu tố `f` báo kiểu float).
        float dt = static_cast<float>(now_us - prev_us) * 1e-6f;
        // Cập nhật mốc thời gian cũ thành thời điểm hiện tại cho chu kỳ tiếp theo.
        prev_us = now_us;
        // Cập nhật bộ lọc IMU với bước thời gian `dt` để góc Yaw luôn bám sát góc quay thực của xe.
        updateImuHeading(dt);
    }
    // Hết thời gian xoay -> dừng tất cả 4 động cơ.
    car.Stop();
}

// TẠI SAO CẦN: Hàm khởi tạo tổng cho toàn bộ hệ thống chuyển động, gọi 1 lần trong `setup()`.
// HOẠT ĐỘNG: Khởi tạo mạch động cơ STC8 -> đảm bảo động cơ tắt -> khởi tạo & hiệu chuẩn IMU.
void initCarMotion() {
    // Khởi tạo giao tiếp Software I2C với mạch điều khiển động cơ Mecanum (STC8).
    car.Init();
    // Dừng ngay lập tức 4 bánh để tránh xe tự chạy khi vừa cấp nguồn hoặc reset.
    car.Stop();
    // Khởi tạo cảm biến Grove IMU 9-DOF (ICM20600 + AK09918), đo độ lệch tĩnh Gyro Z (~1.5s)
    // và lưu kết quả (true/false) vào biến cờ `imu_available`.
    imu_available = initImuHeading();
}

// TẠI SAO CẦN: Cung cấp quyền đọc (getter) cho trạng thái `imu_available` mà không cho file ngoài sửa trực tiếp.
// HOẠT ĐỘNG: Trả về giá trị boolean hiện tại của `imu_available`.
bool isCarImuReady() {
    // Trả về true nếu IMU đã sẵn sàng, ngược lại trả về false.
    return imu_available;
}

// TẠI SAO CẦN: Dừng tức thời toàn bộ 4 bánh xe (wrapper gọi từ các file khác mà không cần lộ biến `car`).
// HOẠT ĐỘNG: Gọi thẳng phương thức `Stop()` của đối tượng `car`.
void stopCar() {
    // Gửi lệnh PWM = 0 tới cả 4 kênh động cơ.
    car.Stop();
}

// TẠI SAO CẦN: Đặt tốc độ mặc định giống nhau cho cả 4 biến tốc độ toàn cục của thư viện `MecanumCar_v2`.
// HOẠT ĐỘNG: Gán `pwm` (0..255) lần lượt vào 4 bánh: Trước-Trái, Sau-Trái, Trước-Phải, Sau-Phải.
void setAllWheelSpeeds(uint8_t pwm) {
    // Tốc độ bánh Trước-Trái (Upper Left).
    speed_Upper_L = pwm;
    // Tốc độ bánh Sau-Trái (Lower Left).
    speed_Lower_L = pwm;
    // Tốc độ bánh Trước-Phải (Upper Right).
    speed_Upper_R = pwm;
    // Tốc độ bánh Sau-Phải (Lower Right).
    speed_Lower_R = pwm;
}

// TẠI SAO CẦN: Đây là hàm cốt lõi biến lệnh vận tốc thân xe (vx, vy, omega) thành lệnh quay
//   cho từng bánh Mecanum. Mọi chế độ đi thẳng, trượt ngang, xoay góc đều đi qua hàm này.
// HOẠT ĐỘNG:
//   1. Áp dụng ma trận động học ngược Mecanum (cấu hình con lăn chữ X tiêu chuẩn):
//      - Tiến (`+vx`): cả 4 bánh cùng quay tới (+, +, +, +).
//      - Trượt phải (`+vy`): UL(+), LL(-), UR(-), LR(+) tạo lực đẩy ngang sang phải.
//      - Xoay trái CCW (`+omega`): 2 bánh trái quay lùi (-, -), 2 bánh phải quay tới (+, +).
//   2. Nếu bánh nào có độ lớn > 255, chia đều cả 4 bánh theo tỷ lệ `255 / max_val` để
//      không bị bão hòa lệch hướng.
//   3. Gửi chiều quay (`>= 0` là tiến, `< 0` là lùi) và độ lớn PWM (`abs(...)`) ra mạch STC8.
void driveMecanum(int vx, int vy, int omega) {
    // Bánh Trước-Trái (Upper Left): tiến +vx, trượt phải +vy, xoay trái -omega.
    int u_ul = vx + vy - omega;
    // Bánh Sau-Trái (Lower Left): tiến +vx, trượt phải -vy, xoay trái -omega.
    int u_ll = vx - vy - omega;
    // Bánh Trước-Phải (Upper Right): tiến +vx, trượt phải -vy, xoay trái +omega.
    int u_ur = vx - vy + omega;
    // Bánh Sau-Phải (Lower Right): tiến +vx, trượt phải +vy, xoay trái +omega.
    int u_lr = vx + vy + omega;

    // Normalize proportionally if any wheel command exceeds 255 to preserve direction
    // Tìm độ lớn tuyệt đối lớn nhất trong 4 bánh bằng cách lồng hàm `max()` và `abs()`.
    // Ví dụ: nếu vx=200, vy=150 -> u_ul=350 > 255 (vượt ngưỡng PWM tối đa 8-bit).
    int max_val = max(max(abs(u_ul), abs(u_ll)), max(abs(u_ur), abs(u_lr)));
    // Chỉ chuẩn hóa khi có ít nhất 1 bánh vượt quá giới hạn phần cứng 255.
    if (max_val > 255) {
        // QUAN TRỌNG VỀ KIỂU DỮ LIỆU TRÊN ARDUINO UNO:
        // Trên Uno, `int` chỉ có 16-bit (tối đa 32.767). Nếu u_ul = 300 thì `300 * 255 = 76.500`
        // sẽ BỊ TRÀN SỐ (integer overflow) nếu tính bằng `int`!
        // Do đó phải ép `u_ul` sang `long` (32-bit) và nhân với `255L` (hằng `long`), rồi mới
        // chia cho `max_val` và ép ngược về `int`. Nhờ vậy tỷ lệ giữa 4 bánh được giữ nguyên vẹn.
        u_ul = static_cast<int>((static_cast<long>(u_ul) * 255L) / max_val);
        // Chuẩn hóa tỷ lệ cho bánh Sau-Trái.
        u_ll = static_cast<int>((static_cast<long>(u_ll) * 255L) / max_val);
        // Chuẩn hóa tỷ lệ cho bánh Trước-Phải.
        u_ur = static_cast<int>((static_cast<long>(u_ur) * 255L) / max_val);
        // Chuẩn hóa tỷ lệ cho bánh Sau-Phải.
        u_lr = static_cast<int>((static_cast<long>(u_lr) * 255L) / max_val);
    }

    // Xuất lệnh tới động cơ Trước-Trái: tham số 1 là chiều (`true` nếu >= 0), tham số 2 là tốc độ (0..255).
    car.Motor_Upper_L(u_ul >= 0, abs(u_ul));
    // Xuất lệnh tới động cơ Sau-Trái.
    car.Motor_Lower_L(u_ll >= 0, abs(u_ll));
    // Xuất lệnh tới động cơ Trước-Phải.
    car.Motor_Upper_R(u_ur >= 0, abs(u_ur));
    // Xuất lệnh tới động cơ Sau-Phải.
    car.Motor_Lower_R(u_lr >= 0, abs(u_lr));
}

// TẠI SAO CẦN: Chuyển đổi mục tiêu vật lý (quãng đường cm hoặc góc độ) thành thời gian chạy (ms)
//   vì xe không có cảm biến encoder.
// HOẠT ĐỘNG: Động cơ DC thực tế có "vùng chết" (`MOTOR_PWM_DEADZONE` = 25): dưới mức PWM này xe
//   không thắng nổi ma sát tĩnh để lăn bánh. Vì thế vận tốc tỷ lệ với phần PWM VƯỢT TRÊN vùng chết
//   `(pwm - deadzone) / (ref_pwm - deadzone)` chứ không tỷ lệ trực tiếp với `pwm / ref_pwm`.
//   Sau khi ước lượng được tốc độ thực ở mức `pwm` hiện tại, ta tính `t = (quãng_đường / tốc_độ) * 1000`.
unsigned long estimateDurationMs(float target_amount, float speed_at_ref_pwm, uint8_t pwm) {
    // Kiểm tra dữ liệu đầu vào hợp lệ: mục tiêu <= 0, tốc độ tham chiếu <= 0, hoặc pwm == 0
    // thì không thể di chuyển -> trả về 0 ms ngay để tránh lỗi chia cho 0 (division by zero).
    if (target_amount <= 0.0f || speed_at_ref_pwm <= 0.0f || pwm == 0) {
        return 0;
    }

    // Biến lưu tỷ lệ tốc độ giữa mức `pwm` yêu cầu và mức PWM chuẩn đã hiệu chuẩn (`CALIBRATION_REF_PWM`).
    float speed_ratio;
    // Nếu cả `pwm` lẫn `CALIBRATION_REF_PWM` đều lớn hơn ngưỡng vùng chết ma sát tĩnh (25)...
    if (pwm > MOTOR_PWM_DEADZONE && CALIBRATION_REF_PWM > MOTOR_PWM_DEADZONE) {
        // ...áp dụng mô hình tuyến tính có trừ vùng chết (deadzone) để ước lượng chính xác hơn.
        // Phải ép sang `float` trước khi chia, nếu không phép chia 2 số nguyên sẽ bị làm tròn thành 0!
        speed_ratio = static_cast<float>(pwm - MOTOR_PWM_DEADZONE) /
                      static_cast<float>(CALIBRATION_REF_PWM - MOTOR_PWM_DEADZONE);
    } else {
        // Ngược lại (PWM quá nhỏ nằm trong vùng chết), dùng tỷ lệ tuyến tính đơn giản để tránh chia âm/0.
        speed_ratio = static_cast<float>(pwm) / static_cast<float>(CALIBRATION_REF_PWM);
    }

    // Tính tốc độ ước lượng ở mức `pwm` hiện tại (đơn vị cm/s hoặc độ/s).
    float estimated_speed = speed_at_ref_pwm * speed_ratio;
    // Chốt an toàn chống chia cho 0 nếu tốc độ ước lượng <= 0.
    if (estimated_speed <= 0.0f) {
        return 0;
    }

    // Công thức vật lý cơ bản: thời gian (giây) = quãng đường / tốc độ -> nhân 1000.0f để đổi sang mili-giây.
    float duration_ms_f = (target_amount / estimated_speed) * 1000.0f;
    // Cộng thêm 0.5f trước khi ép sang `unsigned long` để làm tròn đến số nguyên gần nhất
    // (ví dụ: 120.7f + 0.5f = 121.2f -> ép kiểu thành 121 thay vì bị cắt cụt xuống 120).
    return static_cast<unsigned long>(duration_ms_f + 0.5f);
}

// TẠI SAO CẦN: Giúp xe đi thẳng (tiến/lùi) hoặc trượt ngang (trái/phải) trong `duration_ms`
//   mà KHÔNG bị xoay mũi lệch hướng do lực kéo 4 bánh không đều.
// HOẠT ĐỘNG:
//   - Khóa góc Yaw ban đầu (`target_yaw`).
//   - Vòng lặp 100 Hz (mỗi 10 ms): đọc IMU -> tính sai số góc `err = wrapAngle180(target_yaw - yaw)`
//     -> tính lệnh bẻ lái bù `omega = Kp * err - Kd * gyro_z` (bộ điều khiển PD) -> kẹp biên
//     trong `[-HEADING_HOLD_MAX_CORR, +HEADING_HOLD_MAX_CORR]` -> gửi ra `driveMecanum`.
//   - Lưu ý hàm này là BLOCKING (chờ đến khi hết `duration_ms` mới trả về), dùng cho Demo/Serial Test.
void moveWithHeadingHoldMs(int vx, int vy, unsigned long duration_ms) {
    // Nếu thời gian chạy = 0 hoặc cả vx và vy đều = 0 (không có lệnh tịnh tiến) thì dừng và thoát.
    if (duration_ms == 0 || (vx == 0 && vy == 0)) {
        car.Stop();
        return;
    }

    // Nếu cảm biến IMU chưa kết nối/chưa sẵn sàng thì hạ cấp sang chạy vòng hở (open-loop) theo thời gian.
    if (!imu_available) {
        // Chạy thẳng/ngang với omega = 0 (không có lực bù hướng).
        driveMecanum(vx, vy, 0);
        // Chờ hết khoảng thời gian yêu cầu.
        delay(duration_ms);
        // Dừng 4 bánh và thoát.
        car.Stop();
        return;
    }

    // Chốt góc hướng hiện tại của xe làm góc mục tiêu cần giữ cố định trong suốt quãng đường.
    float target_yaw = getImuState().yaw_deg;
    // Mốc bắt đầu tính thời gian tổng (ms).
    unsigned long start_ms = millis();
    // Mốc thời gian nhịp điều khiển 100 Hz (us).
    unsigned long prev_us  = micros();

    // Khởi phát chuyển động ngay lập tức trước khi chờ nhịp 10 ms đầu tiên để xe phản hồi không bị trễ.
    driveMecanum(vx, vy, 0);

    // Lặp cho tới khi đủ thời gian `duration_ms`.
    while (millis() - start_ms < duration_ms) {
        // Lấy thời gian hiện tại (micro-giây).
        unsigned long now_us = micros();
        // Chỉ chạy tính toán đúng mỗi 10.000 us (100 Hz) để bộ lọc IMU và hệ số PD ổn định.
        if (now_us - prev_us < CONTROL_LOOP_PERIOD_US) {
            continue;
        }
        // Tính chu kỳ thực tế `dt` (giây).
        float dt = static_cast<float>(now_us - prev_us) * 1e-6f;
        // Lưu lại mốc thời gian cho nhịp kế tiếp.
        prev_us = now_us;

        // Cập nhật bộ lọc bổ sung IMU (tích phân Gyro Z + hiệu chỉnh từ kế nếu sạch) và nhận trạng thái mới `st`.
        ImuState st = updateImuHeading(dt);
        // Tính sai số góc có xử lý điểm gãy ±180° bằng `wrapAngle180`:
        // Ví dụ: target = +179°, yaw = -179° -> hiệu thô = +358°, sau khi wrap = -2° (lệch rất nhỏ, không bị quay vòng!).
        // Dấu: err > 0 nghĩa là xe đang lệch sang PHẢI -> cần omega > 0 (xoay TRÁI CCW) để kéo về.
        float err = wrapAngle180(target_yaw - st.yaw_deg);
        // Bộ điều khiển PD giữ hướng (Proportional - Derivative):
        //   - Thành phần P (`HEADING_HOLD_KP * err`): sai lệch càng lớn thì bẻ lái bù càng mạnh.
        //   - Thành phần D (`- HEADING_HOLD_KD * st.gyro_z_dps`): trừ theo vận tốc xoay hiện tại
        //     (damping / giảm chấn) giúp hãm đà khi xe đang quay về gần góc chuẩn, chống lắc qua lại (overshoot).
        //   - `constrain(..., -60, +60)`: giới hạn lực xoay bù tối đa để không cướp hết công suất đi thẳng.
        int omega = constrain(
            static_cast<int>(HEADING_HOLD_KP * err - HEADING_HOLD_KD * st.gyro_z_dps),
            -HEADING_HOLD_MAX_CORR,
            HEADING_HOLD_MAX_CORR
        );
        // Trộn vận tốc mong muốn (vx, vy) với lực xoay bù `omega` rồi xuất ra 4 bánh Mecanum.
        driveMecanum(vx, vy, omega);
    }

    // Hết thời gian di chuyển -> dừng hẳn 4 động cơ.
    car.Stop();
}

// TẠI SAO CẦN: Xoay xe tại chỗ một góc chính xác `delta_deg` (+ sang trái CCW, - sang phải CW)
//   bằng phản hồi vòng kín IMU, có cơ chế giảm tốc dần khi gần tới đích để không quay lố.
// HOẠT ĐỘNG:
//   1. Nếu góc xoay nhỏ hơn dung sai (`1.5°`) hoặc `max_pwm == 0` -> dừng ngay.
//   2. Nếu không có IMU -> ước lượng thời gian xoay vòng hở rồi gọi `executeOpenOrTrackedSpin`.
//   3. Nếu có IMU -> chạy vòng lặp 100 Hz tính sai số `err`, giảm PWM theo tỷ lệ `|err| * ROTATE_KP`
//      nhưng kẹp tối thiểu `min_pwm` (55) để thắng ma sát tĩnh. Khi `|err| <= 1.5°` liên tiếp đủ
//      `ROTATE_SETTLE_TICKS` (3 nhịp = 30 ms) hoặc quá `timeout_ms` (4.5 giây) thì dừng hẳn.
void rotateByDegClosedLoop(float delta_deg, uint8_t max_pwm, unsigned long timeout_ms) {
    // Nếu góc cần xoay đã nhỏ hơn hoặc bằng sai số cho phép (`ROTATE_TOLERANCE_DEG` = 1.5°)
    // hoặc tốc độ tối đa bằng 0 -> không cần xoay, dừng xe và thoát ngay.
    if (fabsf(delta_deg) <= ROTATE_TOLERANCE_DEG || max_pwm == 0) {
        car.Stop();
        return;
    }

    // Fallback to open-loop timed rotation when IMU is absent
    // Nhánh dự phòng vòng hở khi không có cảm biến IMU:
    if (!imu_available) {
        // Ước lượng thời gian xoay (ms) từ độ lớn góc `fabsf(delta_deg)` và tốc độ xoay tham chiếu (90 độ/s).
        unsigned long duration_ms = estimateDurationMs(
            fabsf(delta_deg), ROTATE_SPEED_DEG_PER_SEC, max_pwm
        );
        // Toán tử 3 ngôi (`điều_kiện ? giá_trị_đúng : giá_trị_sai`):
        // Nếu `delta_deg >= 0` (xoay trái CCW) -> `omega` dương; ngược lại (xoay phải CW) -> `omega` âm.
        int omega = (delta_deg >= 0.0f) ? static_cast<int>(max_pwm) : -static_cast<int>(max_pwm);
        // Thực hiện xoay trong khoảng thời gian đã ước lượng rồi dừng.
        executeOpenOrTrackedSpin(omega, duration_ms);
        return;
    }

    // Tính góc đích tuyệt đối và gói lại vào khoảng (-180, +180] độ (xử lý mượt khi quay qua mốc ±180°).
    float target_yaw = wrapAngle180(getImuState().yaw_deg + delta_deg);
    // Chọn mức PWM tối thiểu để thắng ma sát tĩnh (`ROTATE_MIN_PWM` = 55), nhưng không được lớn hơn `max_pwm`
    // mà người dùng truyền vào (tránh lỗi `constrain(val, min, max)` khi `min > max`).
    int min_pwm = min(static_cast<int>(ROTATE_MIN_PWM), static_cast<int>(max_pwm));
    // Bộ đếm số nhịp 10 ms liên tiếp mà góc xe đã nằm gọn trong vùng dung sai ±1.5°.
    int settled_ticks = 0;

    // Ghi mốc thời gian bắt đầu để kiểm tra quá giờ an toàn (`timeout_ms`).
    unsigned long start_ms = millis();
    // Ghi mốc thời gian điều khiển 100 Hz.
    unsigned long prev_us  = micros();

    // Chạy vòng lặp xoay vòng kín miễn là chưa vượt quá thời gian bảo vệ `timeout_ms` (tránh kẹt bánh cháy motor).
    while (millis() - start_ms < timeout_ms) {
        // Đọc thời điểm hiện tại (micro-giây).
        unsigned long now_us = micros();
        // Đợi đủ chu kỳ 10 ms (100 Hz).
        if (now_us - prev_us < CONTROL_LOOP_PERIOD_US) {
            continue;
        }
        // Tính `dt` theo đơn vị giây.
        float dt = static_cast<float>(now_us - prev_us) * 1e-6f;
        // Cập nhật mốc thời gian cũ.
        prev_us = now_us;

        // Cập nhật IMU và đọc góc Yaw mới nhất.
        ImuState st = updateImuHeading(dt);
        // Tính sai số góc còn lại ngắn nhất từ hướng hiện tại tới `target_yaw` trong (-180, +180].
        float err = wrapAngle180(target_yaw - st.yaw_deg);

        // Kiểm tra xem xe đã vào vùng đích (|err| <= 1.5 độ) hay chưa.
        if (fabsf(err) <= ROTATE_TOLERANCE_DEG) {
            // Tắt động cơ để xe triệt tiêu quán tính.
            car.Stop();
            // `++settled_ticks`: tăng biến đếm trước rồi mới so sánh với `ROTATE_SETTLE_TICKS` (3 nhịp = 30 ms).
            // TẠI SAO CẦN ĐẾM 3 NHỊP? Nếu xe chỉ lướt nhanh qua vùng đích rồi trôi lố do quán tính,
            // nó sẽ chưa thoát ngay mà quay ngược lại sửa sai; chỉ khi đứng yên hẳn trong vùng đích
            // đủ 30 ms liên tiếp thì mới thoát vòng lặp (`break`).
            if (++settled_ticks >= ROTATE_SETTLE_TICKS) {
                break;
            }
            // Chưa đủ 3 nhịp ổn định -> tiếp tục vòng lặp để theo dõi xem xe có bị trôi lố không.
            continue;
        }
        // Nếu xe vẫn ngoài vùng đích (hoặc bị trôi lố ra ngoài), đặt lại bộ đếm ổn định về 0.
        settled_ticks = 0;

        // Bộ điều khiển tỷ lệ (P) giảm tốc mượt khi tiến gần góc đích:
        //   - Xa đích (|err| lớn): PWM đạt tối đa `max_pwm` để xoay nhanh.
        //   - Gần đích (|err| nhỏ): PWM giảm dần theo `|err| * ROTATE_KP`, nhưng không bao giờ
        //     thấp hơn `min_pwm` để xe không bị "ì" đứng im vì ma sát sàn.
        int mag_pwm = constrain(
            static_cast<int>(fabsf(err) * ROTATE_KP),
            min_pwm,
            static_cast<int>(max_pwm)
        );
        // Gán dấu chiều xoay: sai số dương -> xoay trái (+mag_pwm); sai số âm -> xoay phải (-mag_pwm).
        int omega = (err > 0.0f) ? mag_pwm : -mag_pwm;
        // Xuất lệnh xoay tại chỗ (vx = 0, vy = 0, chỉ xoay omega).
        driveMecanum(0, 0, omega);
    }

    // Luôn dừng toàn bộ 4 bánh khi kết thúc (dù xoay xong hay hết timeout).
    car.Stop();
}

// ============================================================================
// TIME-BASED MOVEMENT FUNCTIONS
// ============================================================================
// NHÓM HÀM DI CHUYỂN THEO THỜI GIAN (MS) — LỚP BỌC DỄ DÙNG
// ============================================================================

// Tiến thẳng trong `duration_ms` ms ở tốc độ `pwm`: truyền `vx = +pwm`, `vy = 0` vào bộ giữ hướng PD.
void moveForwardForMs(unsigned long duration_ms, uint8_t pwm) {
    moveWithHeadingHoldMs(static_cast<int>(pwm), 0, duration_ms);
}

// Lùi thẳng trong `duration_ms` ms ở tốc độ `pwm`: truyền `vx = -pwm`, `vy = 0` vào bộ giữ hướng PD.
void moveBackwardForMs(unsigned long duration_ms, uint8_t pwm) {
    moveWithHeadingHoldMs(-static_cast<int>(pwm), 0, duration_ms);
}

// Trượt ngang sang phải trong `duration_ms` ms: truyền `vx = 0`, `vy = +pwm` vào bộ giữ hướng PD.
void strafeRightForMs(unsigned long duration_ms, uint8_t pwm) {
    moveWithHeadingHoldMs(0, static_cast<int>(pwm), duration_ms);
}

// Trượt ngang sang trái trong `duration_ms` ms: truyền `vx = 0`, `vy = -pwm` vào bộ giữ hướng PD.
void strafeLeftForMs(unsigned long duration_ms, uint8_t pwm) {
    moveWithHeadingHoldMs(0, -static_cast<int>(pwm), duration_ms);
}

// Xoay phải (CW) theo thời gian: truyền `omega = -pwm` (âm = quay phải) vào hàm xoay có theo dõi IMU.
void rotateRightForMs(unsigned long duration_ms, uint8_t pwm) {
    executeOpenOrTrackedSpin(-static_cast<int>(pwm), duration_ms);
}

// Xoay trái (CCW) theo thời gian: truyền `omega = +pwm` (dương = quay trái) vào hàm xoay có theo dõi IMU.
void rotateLeftForMs(unsigned long duration_ms, uint8_t pwm) {
    executeOpenOrTrackedSpin(static_cast<int>(pwm), duration_ms);
}

// ============================================================================
// DISTANCE / ANGLE-BASED MOVEMENT FUNCTIONS
// ============================================================================
// NHÓM HÀM DI CHUYỂN THEO QUÃNG ĐƯỜNG (CM) / GÓC XOAY (ĐỘ)
// ============================================================================

// Tiến thẳng `distance_cm` cm: đổi cm -> ms bằng tốc độ tiến chuẩn (`FORWARD_SPEED_CM_PER_SEC`), rồi chạy giữ hướng.
void moveForwardCm(float distance_cm, uint8_t pwm) {
    unsigned long duration_ms = estimateDurationMs(distance_cm, FORWARD_SPEED_CM_PER_SEC, pwm);
    moveForwardForMs(duration_ms, pwm);
}

// Lùi thẳng `distance_cm` cm: dùng chung tốc độ chuẩn tiến/lùi `FORWARD_SPEED_CM_PER_SEC` để tính thời gian.
void moveBackwardCm(float distance_cm, uint8_t pwm) {
    unsigned long duration_ms = estimateDurationMs(distance_cm, FORWARD_SPEED_CM_PER_SEC, pwm);
    moveBackwardForMs(duration_ms, pwm);
}

// Trượt ngang sang phải `distance_cm` cm: dùng tốc độ đi ngang chuẩn (`STRAFE_SPEED_CM_PER_SEC` thường chậm hơn đi thẳng).
void strafeRightCm(float distance_cm, uint8_t pwm) {
    unsigned long duration_ms = estimateDurationMs(distance_cm, STRAFE_SPEED_CM_PER_SEC, pwm);
    strafeRightForMs(duration_ms, pwm);
}

// Trượt ngang sang trái `distance_cm` cm: dùng tốc độ đi ngang chuẩn `STRAFE_SPEED_CM_PER_SEC`.
void strafeLeftCm(float distance_cm, uint8_t pwm) {
    unsigned long duration_ms = estimateDurationMs(distance_cm, STRAFE_SPEED_CM_PER_SEC, pwm);
    strafeLeftForMs(duration_ms, pwm);
}

// Xoay phải `angle_deg` độ: dùng `-fabsf(angle_deg)` để đảm bảo góc luôn mang dấu âm (CW) kể cả nếu người gọi lỡ truyền số âm.
void rotateRightDeg(float angle_deg, uint8_t pwm) {
    rotateByDegClosedLoop(-fabsf(angle_deg), pwm);
}

// Xoay trái `angle_deg` độ: dùng `fabsf(angle_deg)` để đảm bảo góc luôn mang dấu dương (CCW).
void rotateLeftDeg(float angle_deg, uint8_t pwm) {
    rotateByDegClosedLoop(fabsf(angle_deg), pwm);
}

// ============================================================================
// NON-BLOCKING REAL-TIME CONTROL STATE MACHINE (100 HZ)
// ============================================================================
// MÁY TRẠNG THÁI ĐIỀU KHIỂN THỜI GIAN THỰC KHÔNG CHẶN (100 HZ) CHO ESP32-C6
// ============================================================================
// TẠI SAO CẦN TẤT CẢ CÁC BIẾN `static nb_*` (non-blocking) BÊN DƯỚI:
//   Vì hàm `updateCarControlLoop()` chạy rất nhanh rồi thoát ra ngay ở mỗi vòng `loop()`,
//   nó không thể giữ dữ liệu bằng biến cục bộ thông thường (vì biến cục bộ bị xóa khi thoát hàm).
//   Do đó toàn bộ trạng thái đang chạy (chế độ hiện tại, vận tốc đặt, góc đích, thời điểm bắt đầu
//   xoay, mốc nhịp 100 Hz...) phải được lưu trong các biến `static` tồn tại suốt vòng đời chương trình.

// Trạng thái hiện tại của máy trạng thái (khởi đầu là đứng yên `CAR_MODE_IDLE`).
static CarControlMode nb_mode                 = CAR_MODE_IDLE;
// Vận tốc tiến/lùi đặt trước (-255..+255) cho chế độ chạy vận tốc không chặn.
static int            nb_vx                   = 0;
// Vận tốc trượt ngang đặt trước (-255..+255).
static int            nb_vy                   = 0;
// Vận tốc xoay đặt trước (-255..+255) khi ở chế độ `CAR_MODE_VELOCITY_OPEN`.
static int            nb_omega                = 0;
// Góc Yaw mục tiêu (độ) dùng chung cho cả chế độ giữ thẳng PD lẫn chế độ xoay góc vòng kín.
static float          nb_target_yaw           = 0.0f;
// Tốc độ PWM tối đa cho lệnh xoay không chặn hiện tại.
static uint8_t        nb_rot_max_pwm          = 0;
// Tốc độ PWM tối thiểu thắng ma sát tĩnh cho lệnh xoay hiện tại (`min(ROTATE_MIN_PWM, max_pwm)`).
static int            nb_rot_min_pwm          = ROTATE_MIN_PWM;
// Số nhịp 10 ms liên tiếp xe đã nằm trong vùng dung sai ±1.5° của lệnh xoay không chặn.
static int            nb_rot_settled_ticks    = 0;
// Mốc thời gian bắt đầu xoay (ms) để kiểm tra timeout hoặc hết thời gian xoay vòng hở.
static unsigned long  nb_rot_start_ms         = 0;
// Giới hạn thời gian tối đa cho phép xoay (ms) để bảo vệ động cơ khi xe bị kẹt.
static unsigned long  nb_rot_timeout_ms       = ROTATE_TIMEOUT_MS;
// Thời gian xoay ước lượng (ms) chỉ dùng khi KHÔNG có IMU (xoay vòng hở không chặn).
static unsigned long  nb_rot_open_duration_ms = 0;
// Giá trị `omega` có dấu dùng khi xoay vòng hở không có IMU.
static int            nb_rot_open_omega       = 0;
// Cờ báo hoàn thành ngay lập tức (dùng cho trường hợp góc xoay yêu cầu quá nhỏ <= 1.5°).
static bool           nb_rotate_done_flag     = false;
// Mốc thời gian (micro-giây) của nhịp điều khiển 100 Hz gần nhất.
static unsigned long  nb_prev_ctrl_us         = 0;
// Cờ đánh dấu đồng hồ `nb_prev_ctrl_us` đã được khởi tạo ở lần gọi đầu tiên chưa.
static bool           nb_ctrl_timer_init      = false;

// TẠI SAO CẦN: Hủy ngay mọi trạng thái chuyển động không chặn và tắt động cơ.
// HOẠT ĐỘNG: Xóa toàn bộ biến vận tốc/bộ đếm, đặt `nb_mode = CAR_MODE_IDLE`, và gọi `car.Stop()`.
void cancelMotion() {
    // Đưa máy trạng thái về nhàn rỗi.
    nb_mode = CAR_MODE_IDLE;
    // Xóa vận tốc tiến/lùi đặt trước.
    nb_vx = 0;
    // Xóa vận tốc ngang đặt trước.
    nb_vy = 0;
    // Xóa vận tốc xoay đặt trước.
    nb_omega = 0;
    // Đặt lại bộ đếm nhịp ổn định góc xoay.
    nb_rot_settled_ticks = 0;
    // Cắt điện cả 4 bánh xe ngay lập tức.
    car.Stop();
}

// TẠI SAO CẦN: Thiết lập lệnh chạy vận tốc liên tục (từ gói `V,<vx>,<vy>,<omega>,<hold>` của ESP32)
//   theo kiểu không chặn, có hỗ trợ tự động khóa hướng PD khi đi thẳng/ngang.
// HOẠT ĐỘNG: Kẹp đầu vào [-255, 255]; nếu toàn 0 thì dừng; nếu `hold_heading` bật và `omega == 0`
//   cùng IMU sẵn sàng thì chuyển sang `CAR_MODE_VELOCITY_HOLD` (chỉ chốt góc Yaw 1 lần lúc mới vào);
//   ngược lại chạy vòng hở `CAR_MODE_VELOCITY_OPEN`.
void startVelocityDrive(int vx, int vy, int omega, bool hold_heading) {
    // Kẹp giá trị `vx` vào dải hợp lệ [-255, +255] để bảo vệ bộ trộn Mecanum.
    vx    = constrain(vx, -255, 255);
    // Kẹp giá trị `vy` vào dải hợp lệ [-255, +255].
    vy    = constrain(vy, -255, 255);
    // Kẹp giá trị `omega` vào dải hợp lệ [-255, +255].
    omega = constrain(omega, -255, 255);

    // Nếu cả 3 thành phần vận tốc đều bằng 0 -> tương đương lệnh dừng hẳn.
    if (vx == 0 && vy == 0 && omega == 0) {
        cancelMotion();
        return;
    }

    // Lưu vận tốc mới vào các biến trạng thái `nb_*` để vòng 100 Hz sử dụng.
    nb_vx    = vx;
    nb_vy    = vy;
    nb_omega = omega;

    // Kiểm tra điều kiện bật chế độ giữ hướng PD vòng kín:
    // Người gửi bật `hold_heading == true`, không yêu cầu tự xoay (`omega == 0`), và IMU đang sẵn sàng.
    if (hold_heading && omega == 0 && imu_available) {
        // Latch current IMU heading only when entering heading-hold mode so
        // continuous speed or strafe adjustments preserve the locked straight line.
        // CHI TIẾT CỰC QUAN TRỌNG: Chỉ chốt `nb_target_yaw` khi TRƯỚC ĐÓ xe CHƯA ở chế độ
        // `CAR_MODE_VELOCITY_HOLD` (ví dụ chuyển từ IDLE hoặc OPEN sang HOLD).
        // Vì ESP32 gửi gói `V,100,0,0,1` lặp lại liên tục (10-20 Hz) để giữ watchdog không timeout
        // hoặc để tăng/giảm nhẹ tốc độ/trượt ngang tránh vật cản; nếu mỗi lần nhận gói lại chốt lại
        // `nb_target_yaw` thì xe sẽ "chấp nhận" góc bị lệch và không giữ được đường thẳng ban đầu!
        if (nb_mode != CAR_MODE_VELOCITY_HOLD) {
            // Chốt góc Yaw hiện tại làm đường chuẩn cần bám theo.
            nb_target_yaw = getImuState().yaw_deg;
            // Chuyển máy trạng thái sang giữ hướng PD.
            nb_mode = CAR_MODE_VELOCITY_HOLD;
            // Cấp xung ra 4 bánh ngay lập tức (không chờ tới nhịp 10 ms tiếp theo).
            driveMecanum(nb_vx, nb_vy, 0);
        }
    } else {
        // Chế độ vận tốc vòng hở (khi tắt giữ hướng, hoặc có lệnh xoay `omega != 0`, hoặc không có IMU).
        nb_mode = CAR_MODE_VELOCITY_OPEN;
        // Xuất trực tiếp lệnh (vx, vy, omega) ra 4 bánh xe ngay lập tức.
        driveMecanum(nb_vx, nb_vy, nb_omega);
    }
}

// TẠI SAO CẦN: Khởi phát lệnh xoay tại chỗ theo góc `delta_deg` (từ gói `R,<deg>,<pwm>` của ESP32)
//   mà KHÔNG chặn vòng `loop()`.
// HOẠT ĐỘNG: Nếu góc xoay quá nhỏ (<= 1.5°) thì báo hoàn thành ngay qua `nb_rotate_done_flag`;
//   ngược lại thiết lập tham số đích và chuyển `nb_mode = CAR_MODE_ROTATING` để `updateCarControlLoop()`
//   thực thi từng bước mỗi 10 ms.
void startRotateByDeg(float delta_deg, uint8_t max_pwm, unsigned long timeout_ms) {
    // Nếu góc cần xoay đã nằm trong dung sai (<= 1.5°) hoặc PWM = 0 -> coi như xoay xong ngay.
    if (fabsf(delta_deg) <= ROTATE_TOLERANCE_DEG || max_pwm == 0) {
        // Dừng mọi chuyển động hiện có.
        cancelMotion();
        // Bật cờ hoàn thành để lần gọi `updateCarControlLoop()` kế tiếp lập tức phát bản tin `DONE,R,...`.
        nb_rotate_done_flag = true;
        return;
    }

    // Lưu tốc độ PWM tối đa cho quá trình xoay.
    nb_rot_max_pwm       = max_pwm;
    // Tính tốc độ PWM tối thiểu (không vượt quá `max_pwm`) để thắng ma sát tĩnh của bánh Mecanum.
    nb_rot_min_pwm       = min(static_cast<int>(ROTATE_MIN_PWM), static_cast<int>(max_pwm));
    // Reset bộ đếm nhịp ổn định góc về 0.
    nb_rot_settled_ticks = 0;
    // Ghi lại mốc thời gian bắt đầu xoay (ms).
    nb_rot_start_ms      = millis();
    // Nếu người gọi truyền `timeout_ms > 0` thì dùng giá trị đó, ngược lại dùng mặc định `ROTATE_TIMEOUT_MS` (4500 ms).
    nb_rot_timeout_ms    = (timeout_ms > 0) ? timeout_ms : ROTATE_TIMEOUT_MS;
    // Hạ cờ hoàn thành cũ (nếu có).
    nb_rotate_done_flag  = false;
    // Chuyển máy trạng thái sang chế độ đang xoay.
    nb_mode              = CAR_MODE_ROTATING;

    // Nếu có IMU: chuẩn bị xoay vòng kín dựa trên góc Yaw mục tiêu.
    if (imu_available) {
        // Tính góc đích tuyệt đối nằm trong (-180, +180].
        nb_target_yaw = wrapAngle180(getImuState().yaw_deg + delta_deg);
        // Không dùng các biến xoay vòng hở nên đặt về 0 cho sạch sẽ.
        nb_rot_open_duration_ms = 0;
        nb_rot_open_omega = 0;
    } else {
        // Nếu mất IMU: chuẩn bị xoay vòng hở không chặn theo thời gian ước lượng.
        nb_rot_open_duration_ms = estimateDurationMs(
            fabsf(delta_deg), ROTATE_SPEED_DEG_PER_SEC, max_pwm
        );
        // Xác định chiều xoay: góc dương = CCW (+max_pwm), góc âm = CW (-max_pwm).
        nb_rot_open_omega = (delta_deg >= 0.0f) ? static_cast<int>(max_pwm)
                                                : -static_cast<int>(max_pwm);
        // Cho 4 bánh bắt đầu xoay ngay lập tức; `updateCarControlLoop()` sẽ canh thời gian để dừng.
        driveMecanum(0, 0, nb_rot_open_omega);
    }
}

// TẠI SAO CẦN: Đọc nhanh ảnh chụp trạng thái bộ điều khiển (chế độ, góc Yaw, trạng thái IMU)
//   mà không tốn thời gian chờ nhịp 10 ms hay đọc I2C.
// HOẠT ĐỘNG: Tạo một struct `CarControlStatus` cục bộ, điền các biến hiện có và trả về bản sao.
CarControlStatus getCarControlStatus() {
    // Khai báo biến cấu trúc cục bộ để gom thông tin trạng thái.
    CarControlStatus st;
    // Gán trạng thái hiện tại của máy trạng thái (IDLE / OPEN / HOLD / ROTATING).
    st.mode                 = nb_mode;
    // Lấy góc Yaw gần nhất đã lưu trong RAM của module ImuHeading.
    st.yaw_deg              = getImuState().yaw_deg;
    // Cho biết IMU có đang hoạt động bình thường không.
    st.imu_ready            = imu_available;
    // Mặc định cờ xung hoàn thành xoay là false (chỉ bật true ở `updateCarControlLoop` đúng khoảnh khắc xong).
    st.rotate_just_finished = false;
    // Trả về cấu trúc trạng thái.
    return st;
}

// TẠI SAO CẦN: Trái tim của vòng lặp điều khiển thời gian thực 100 Hz trong chế độ `MODE_UART_CONTROL`.
//   Hàm được gọi liên tục hàng nghìn lần mỗi giây từ `loop()`, nhưng chỉ đọc I2C và tính toán PD/xoay
//   đúng mỗi 10 ms (`CONTROL_LOOP_PERIOD_US`), thời gian còn lại trả về ngay để CPU đọc UART SoftwareSerial.
// HOẠT ĐỘNG:
//   1. Kiểm tra mốc `micros()`; nếu chưa tới 10 ms thì trả về trạng thái ngay lập tức.
//   2. Tính `dt` (chặn tối đa 0.05s để chống nhảy góc nếu có khoảng dừng dài).
//   3. Cập nhật bộ lọc IMU (`updateImuHeading(dt)`).
//   4. Dùng `switch (nb_mode)` thực thi logic tương ứng:
//      - IDLE / VELOCITY_OPEN: chỉ giữ IMU cập nhật nền.
//      - VELOCITY_HOLD: tính lệnh bẻ lái bù PD (`omega_corr`) và gọi `driveMecanum`.
//      - ROTATING: kiểm tra timeout / vùng dung sai ±1.5° đủ 3 nhịp / xoay giảm tốc P; khi xong
//        thì `cancelMotion()` và bật `out.rotate_just_finished = true`.
CarControlStatus updateCarControlLoop() {
    // Đọc đồng hồ micro-giây hiện tại của Arduino Uno.
    unsigned long now_us = micros();
    // Lần đầu tiên hàm này chạy: khởi tạo mốc thời gian `nb_prev_ctrl_us` để tránh tính `dt` khổng lồ ở nhịp đầu.
    if (!nb_ctrl_timer_init) {
        nb_prev_ctrl_us    = now_us;
        nb_ctrl_timer_init = true;
    }

    // Tạo sẵn gói trạng thái đầu ra với giá trị hiện tại.
    CarControlStatus out = getCarControlStatus();

    // Deliver any immediate zero-angle completion flag right away
    // Nếu trước đó `startRotateByDeg` nhận góc <= 1.5° và đặt cờ `nb_rotate_done_flag = true`,
    // ta chuyển cờ đó sang `out.rotate_just_finished` và hạ cờ nội bộ ngay (không cần đợi nhịp 10 ms)
    // để `main.cpp` báo `DONE,R,<yaw>` về ESP32 ngay lập tức.
    if (nb_rotate_done_flag) {
        out.rotate_just_finished = true;
        nb_rotate_done_flag = false;
    }

    // Kiểm tra xem đã đủ chu kỳ 10.000 us (10 ms = 100 Hz) kể từ lần cập nhật trước chưa.
    if (now_us - nb_prev_ctrl_us < CONTROL_LOOP_PERIOD_US) {
        // Chưa tới nhịp 100 Hz -> thoát ngay lập tức để nhường CPU cho việc nhận byte UART từ ESP32!
        return out;
    }

    // Đã tới nhịp 100 Hz: tính khoảng thời gian trôi qua `dt` (đổi micro-giây -> giây).
    float dt = static_cast<float>(now_us - nb_prev_ctrl_us) * 1e-6f;
    // Cập nhật mốc thời gian mới cho chu kỳ 10 ms kế tiếp.
    nb_prev_ctrl_us = now_us;
    // Chốt bảo vệ `dt`: nếu vì lý do nào đó vòng lặp bị gián đoạn lâu (> 50 ms), kẹp `dt` lại ở 0.05s
    // để phép tích phân góc `yaw += gyro_z * dt` không bị nhảy vọt sai lệch lớn.
    if (dt > 0.05f) {
        dt = 0.05f; // Guard against large dt spikes after idle gaps
    }

    // Nếu IMU sẵn sàng thì đọc cảm biến và cập nhật bộ lọc bổ sung theo `dt`; ngược lại chỉ lấy trạng thái cũ.
    ImuState imu = imu_available ? updateImuHeading(dt) : getImuState();

    // Rẽ nhánh xử lý theo trạng thái hiện tại của máy trạng thái (`nb_mode`).
    switch (nb_mode) {
        // Nhóm 2 trạng thái IDLE và VELOCITY_OPEN dùng chung xử lý (fall-through cố ý):
        case CAR_MODE_IDLE:
        case CAR_MODE_VELOCITY_OPEN:
            // Motors are already commanded; keep IMU yaw updated in background.
            // Động cơ đã được tắt (IDLE) hoặc đã nhận tốc độ trực tiếp từ `startVelocityDrive` (OPEN);
            // ở đây không cần chỉnh động cơ nữa, chỉ cần lệnh `updateImuHeading(dt)` ở trên tiếp tục chạy nền.
            break;

        // CÚ PHÁP: Dấu ngoặc nhọn `{ ... }` bên trong `case` tạo một phạm vi cục bộ (block scope)
        // để có thể khai báo các biến mới (`err`, `omega_corr`) mà trình biên dịch C++ không báo lỗi.
        case CAR_MODE_VELOCITY_HOLD: {
            // Phòng hờ trường hợp IMU không sẵn sàng: xuất vận tốc thẳng không bù xoay.
            if (!imu_available) {
                driveMecanum(nb_vx, nb_vy, 0);
                break;
            }
            // Tính sai số góc giữa hướng đã khóa (`nb_target_yaw`) và hướng thực tế hiện tại (`imu.yaw_deg`).
            float err = wrapAngle180(nb_target_yaw - imu.yaw_deg);
            // Tính lệnh xoay bù PD (P = sửa lệch góc, D = hãm tốc độ xoay Gyro Z để chống dao động)
            // và giới hạn trong [-HEADING_HOLD_MAX_CORR, +HEADING_HOLD_MAX_CORR] (±60 PWM).
            int omega_corr = constrain(
                static_cast<int>(HEADING_HOLD_KP * err - HEADING_HOLD_KD * imu.gyro_z_dps),
                -HEADING_HOLD_MAX_CORR,
                HEADING_HOLD_MAX_CORR
            );
            // Cập nhật lại tốc độ 4 bánh Mecanum kết hợp vận tốc đặt (nb_vx, nb_vy) và lực bù `omega_corr`.
            driveMecanum(nb_vx, nb_vy, omega_corr);
            break;
        }

        // Trạng thái đang xoay tại chỗ theo góc đặt trước (không chặn).
        case CAR_MODE_ROTATING: {
            // Tính tổng thời gian đã trôi qua kể từ lúc bắt đầu lệnh xoay (đơn vị ms).
            unsigned long elapsed_ms = millis() - nb_rot_start_ms;

            // Nhánh 1: Xoay vòng hở dự phòng khi KHÔNG có IMU — chỉ canh đủ thời gian ước lượng.
            if (!imu_available) {
                if (elapsed_ms >= nb_rot_open_duration_ms) {
                    // Đủ thời gian -> hủy chuyển động, dừng động cơ và bật cờ báo hoàn thành xoay.
                    cancelMotion();
                    out.rotate_just_finished = true;
                }
                break;
            }

            // Nhánh 2 (có IMU): Kiểm tra bộ đếm bảo vệ quá giờ (`nb_rot_timeout_ms`, mặc định 4.5 giây).
            // Nếu xe bị kẹt bánh không thể tới góc đích, cưỡng bức dừng để tránh cháy động cơ và treo ESP32.
            if (elapsed_ms >= nb_rot_timeout_ms) {
                cancelMotion();
                out.rotate_just_finished = true;
                break;
            }

            // Tính sai số góc còn lại từ góc hiện tại tới góc đích `nb_target_yaw` trong (-180, +180].
            float err = wrapAngle180(nb_target_yaw - imu.yaw_deg);
            // Nếu góc xe đã vào trong vùng dung sai ±1.5 độ (`ROTATE_TOLERANCE_DEG`):
            if (fabsf(err) <= ROTATE_TOLERANCE_DEG) {
                // Dừng tạm 4 bánh để triệt tiêu đà quay.
                car.Stop();
                // Tăng số nhịp ổn định liên tiếp; nếu đạt đủ 3 nhịp (30 ms) thì xác nhận xoay xong!
                if (++nb_rot_settled_ticks >= ROTATE_SETTLE_TICKS) {
                    // Đưa máy trạng thái về IDLE và dừng hẳn động cơ.
                    cancelMotion();
                    // Bật cờ xung để `main.cpp` lập tức gửi `DONE,R,<yaw>` về ESP32-C6.
                    out.rotate_just_finished = true;
                }
                break;
            }

            // Nếu vẫn còn lệch > 1.5° (hoặc bị trôi lố khỏi vùng đích), đặt lại bộ đếm ổn định về 0.
            nb_rot_settled_ticks = 0;
            // Tính độ lớn xung PWM giảm dần tỷ lệ với sai số góc `|err| * ROTATE_KP`,
            // kẹp giữa `[nb_rot_min_pwm, nb_rot_max_pwm]` để vừa mượt vừa đủ lực thắng ma sát.
            int mag_pwm = constrain(
                static_cast<int>(fabsf(err) * ROTATE_KP),
                nb_rot_min_pwm,
                static_cast<int>(nb_rot_max_pwm)
            );
            // Chọn chiều xoay theo dấu của sai số góc: `err > 0` xoay trái (+), `err < 0` xoay phải (-).
            int omega = (err > 0.0f) ? mag_pwm : -mag_pwm;
            // Cấp lệnh xoay tại chỗ tới 4 bánh Mecanum.
            driveMecanum(0, 0, omega);
            break;
        }
    }

    // Cập nhật lại các trường đầu ra sau khi máy trạng thái vừa thực thi xong nhịp 100 Hz.
    out.mode      = nb_mode;
    out.yaw_deg   = imu.yaw_deg;
    out.imu_ready = imu_available;
    // Trả về trạng thái mới nhất cho `main.cpp` (để gửi telemetry `ST,...` hoặc `DONE,R,...`).
    return out;
}
