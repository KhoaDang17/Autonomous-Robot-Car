/*
 * ============================================================================
 * GIỚI THIỆU TỔNG QUAN FILE: ImuHeading.cpp
 * ============================================================================
 * 1. Vai trò trong dự án Xe Tự Hành (Autonomous Robot Car):
 *    - Đây là file mã nguồn (.cpp) cài đặt chi tiết toàn bộ thuật toán đọc cảm
 *      biến và hợp nhất góc hướng (Sensor Fusion) đã khai báo trong ImuHeading.h.
 *    - Phần cứng mục tiêu: Module Grove IMU 9-DOF gắn vào cổng I2C PHẦN CỨNG
 *      của Arduino Uno (chân A4 = SDA, chân A5 = SCL), gồm 2 cảm biến bên trong:
 *        (a) ICM20600 (6 trục - địa chỉ I2C 0x69 hoặc 0x68): đo vận tốc góc
 *            quay quanh trục đứng Z (Gyro Z, đơn vị độ/giây).
 *        (b) AK09918 (3 trục - địa chỉ I2C 0x0C): từ kế đo từ trường Trái Đất
 *            theo 3 trục X, Y, Z (đơn vị microTesla - uT).
 *
 * 2. Luồng xử lý tín hiệu trong file này:
 *    Bước 1 (Khởi động): Mở I2C 400 kHz -> dò chip ICM20600 -> bật chế độ ít
 *            nhiễu với bộ lọc thông thấp phần cứng DLPF 41 Hz -> lấy trung bình
 *            300 mẫu lúc xe đứng yên để tìm sai số tĩnh (Gyro bias) -> bật AK09918.
 *    Bước 2 (Mỗi chu kỳ 10 ms / 100 Hz trong `updateImuHeading`):
 *            - Đọc Gyro Z đã trừ bias & cắt nhiễu vùng chết (deadband), tích phân
 *              theo thời gian `dt_sec` để ước lượng góc xoay ngắn hạn siêu mượt.
 *            - Đọc từ kế AK09918, hiệu chuẩn bù nhiễu Hard-Iron (lệch tâm) và
 *              Soft-Iron (méo elip), kiểm tra độ lớn từ trường qua cổng chống
 *              nhiễu (Magnetic Anomaly Gate) để lọc nhiễu từ động cơ/kim loại.
 *            - Hợp nhất bằng Bộ lọc bù (Complementary Filter: 98% Gyro + 2% La bàn)
 *              trên đường tròn (-180, +180] độ để vừa mượt vừa không bị trôi dài hạn.
 * ============================================================================
 */

// Nạp file header tương ứng của chính module này (chứa khai báo struct ImuState và các hàm).
#include "ImuHeading.h"
// Nạp file cấu hình chân cắm & hằng số hiệu chuẩn chung của Arduino Uno (chứa IMU_COMP_ALPHA,
// MAG_OFFSET_X_UT, MAG_ANOMALY_RATIO, IMU_GYRO_CALIB_SAMPLES, IMU_GYRO_DEADBAND_DPS...).
#include "ArduinoPinConfig.h"

// Thư viện chuẩn `Wire` điều khiển bộ giao tiếp I2C PHẦN CỨNG tích hợp trong chip ATmega328P
// (trên Arduino Uno cố định ở 2 chân A4 = SDA và A5 = SCL).
#include <Wire.h>
// Thư viện toán học chuẩn C (`math.h`) cung cấp các hàm căn bậc hai `sqrtf()`, lượng giác
// `atan2f()`, trị tuyệt đối số thực `fabsf()` tối ưu cho kiểu `float`.
#include <math.h>
// Thư viện driver phần cứng cho chip cảm biến 6 trục ICM20600 (Gyroscope + Accelerometer).
#include "ICM20600.h"
// Thư viện driver phần cứng cho chip từ kế 3 trục AK09918 (Magnetometer).
#include "AK09918.h"

// ============================================================================
// CÁC HẰNG SỐ VÀ BIẾN NỘI BỘ (CHỈ DÙNG TRONG FILE ImuHeading.cpp)
// ============================================================================
// Lưu ý về từ khóa `static` ở tầm toàn cục (ngoài hàm) trong C++:
// - Nó giới hạn phạm vi sử dụng của biến/hàm CHỈ Ở TRONG FILE .cpp NÀY (internal linkage).
// - Các file khác không nhìn thấy hay sửa nhầm được, tránh xung đột trùng tên biến toàn dự án.
// Lưu ý về từ khóa `constexpr` (constant expression):
// - Khai báo hằng số được tính sẵn ngay lúc biên dịch (compile-time) và không thể bị thay đổi,
//   giúp tiết kiệm bộ nhớ RAM cực kỳ quý giá trên Arduino Uno (chỉ có 2 KB RAM).

// Sensitivity for ICM20600 RANGE_500_DPS (32768 / 500.0 = 65.536 LSB per deg/s)
// Độ nhạy của ICM20600 khi đặt dải đo ±500 độ/giây:
// - Bộ ADC bên trong cảm biến xuất số nguyên 16-bit có dấu (từ -32768 đến +32767).
// - Chia đều 32768 nấc cho 500 độ/s => cứ 65.536 đơn vị thô (LSB) ứng với 1 độ/giây.
// - Khi đọc số nguyên thô từ cảm biến, ta CHIA cho 65.536f để ra đơn vị độ/giây (dps).
static constexpr float ICM_500DPS_SENSITIVITY = 65.536f;
// Sensitivity for AK09918 (0.15 uT per raw LSB)
// Độ nhạy của từ kế AK09918 theo datasheet: mỗi 1 đơn vị số nguyên thô (1 LSB)
// tương ứng chính xác 0.15 microTesla (uT). Ta NHÂN số thô với 0.15f để ra đơn vị uT.
static constexpr float AK_UT_PER_LSB = 0.15f;

// Khởi tạo sẵn 2 đối tượng driver ICM20600 ứng với 2 địa chỉ I2C khả dĩ của chip:
// - `icm_addr_high(true)`: địa chỉ 0x69 (chân AD0 nối mức cao — mặc định trên mạch Grove IMU 9-DOF).
static ICM20600 icm_addr_high(true);   // 0x69 (default on Grove IMU 9DOF)
// - `icm_addr_low(false)`: địa chỉ 0x68 (dự phòng trường hợp board hàn chân AD0 xuống GND).
static ICM20600 icm_addr_low(false);   // 0x68 fallback
// Khai báo con trỏ `icm_dev` kiểu `ICM20600*` (dấu `*` nghĩa là biến lưu ĐỊA CHỈ bộ nhớ của một đối tượng).
// Khởi tạo bằng `nullptr` (con trỏ rỗng, chưa trỏ vào đối tượng nào). Lúc chạy `initImuHeading()`,
// ta dò thấy chip ở địa chỉ nào thì cho `icm_dev` trỏ vào đối tượng tương ứng.
static ICM20600* icm_dev = nullptr;
// Khởi tạo đối tượng điều khiển chip từ kế AK09918 (địa chỉ I2C cố định là 0x0C).
static AK09918 ak09918;

// Lưu sai số tĩnh (zero-rate offset / bias) của trục Gyro Z đo được lúc xe đứng yên (đơn vị: độ/s).
// Thực tế cảm biến MEMS dù đứng yên vẫn báo lệch một giá trị nhỏ (vd: +0.42 dps), ta phải đo và trừ đi.
static float gyro_z_bias_dps = 0.0f;
// Cờ trạng thái báo chip từ kế AK09918 đã được phát hiện và khởi tạo thành công hay chưa.
static bool  ak_ready        = false;
// Biến lưu toàn bộ trạng thái IMU mới nhất. Cú pháp `{...}` khởi tạo lần lượt từng trường
// theo đúng thứ tự đã khai báo trong `struct ImuState` (tất cả góc/từ trường = 0.0f, 2 cờ bool = false).
static ImuState state = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, false};

/*
 * Hàm nội bộ `probeI2cDevice(uint8_t addr)`:
 * - Tại sao cần? Trước khi khởi tạo cảm biến, ta cần "ping" thử xem trên dây I2C có thực sự
 *   cắm chip mang địa chỉ `addr` hay không (tránh việc gọi lệnh đọc vào địa chỉ trống gây treo
 *   hoặc đọc toàn dữ liệu rác).
 * - Cách hoạt động: Gửi tín hiệu START + địa chỉ 7-bit `addr` rồi lập tức kết thúc giao dịch.
 *   Nếu chip có tồn tại trên bus, nó sẽ kéo chân SDA xuống thấp gửi bit ACK -> `Wire.endTransmission()`
 *   trả về mã lỗi `0` (thành công).
 */
static bool probeI2cDevice(uint8_t addr) {
    // Bắt đầu phiên truyền I2C tới địa chỉ 7-bit `addr` trên bus phần cứng `Wire`.
    Wire.beginTransmission(addr);
    // Kết thúc phiên truyền và so sánh mã trả về với `0`: trả về `true` nếu thiết bị có ACK, `false` nếu không thấy.
    return (Wire.endTransmission() == 0);
}

/*
 * Hàm nội bộ `computeCalibratedMag(...)`:
 * - Tại sao cần? Dữ liệu từ kế thô (raw_x, raw_y) trên xe robot bị ảnh hưởng bởi 2 loại méo:
 *     1. Nhiễu Hard-Iron (sắt từ cứng — như nam châm động cơ, ốc vít thép gắn cố định trên xe):
 *        làm tâm quỹ đạo từ trường bị dịch lệch khỏi gốc (0, 0) một đoạn (MAG_OFFSET_X_UT, MAG_OFFSET_Y_UT).
 *     2. Nhiễu Soft-Iron (sắt từ mềm — khung kim loại bẻ cong đường sức từ) & sai lệch độ nhạy giữa 2 trục:
 *        làm quỹ đạo quay 360° bị bóp méo từ hình tròn thành hình elip với 2 bán trục MAG_RADIUS_X_UT, MAG_RADIUS_Y_UT.
 *   Ngoài ra, khi động cơ ăn dòng lớn hoặc xe chạy gần sắt thép/loa, từ trường tổng sẽ vọt lên hoặc tụt xuống
 *   bất thường so với từ trường Trái Đất chuẩn (~40 uT).
 * - Cách hoạt động: Trừ offset -> co giãn elip thành hình tròn chuẩn -> tính độ lớn B_xy và góc la bàn 2D ->
 *   kiểm tra "Cổng phát hiện nhiễu từ trường" (Magnetic Anomaly Gate).
 * - Tham số `float& mag_yaw_deg` và `float& field_ut` truyền theo tham chiếu (`&`) để xuất 2 kết quả ra ngoài.
 * - Trả về `bool`: `true` nếu từ trường SẠCH (an toàn để dùng), `false` nếu đang bị NHIỄU.
 */
static bool computeCalibratedMag(float raw_x, float raw_y,
                                 float& mag_yaw_deg, float& field_ut) {
    // Bù Hard-Iron trục X (trừ độ lệch tâm `MAG_OFFSET_X_UT`), sau đó nhân tỉ số
    // (`MAG_REF_FIELD_UT / MAG_RADIUS_X_UT`) để chuẩn hóa bán trục X về bán kính chuẩn `MAG_REF_FIELD_UT`.
    float mx = (raw_x - MAG_OFFSET_X_UT) * (MAG_REF_FIELD_UT / MAG_RADIUS_X_UT);
    // Tương tự cho trục Y: trừ độ lệch tâm trục Y và chuẩn hóa bán trục Y về `MAG_REF_FIELD_UT`.
    float my = (raw_y - MAG_OFFSET_Y_UT) * (MAG_REF_FIELD_UT / MAG_RADIUS_Y_UT);

    // Tính độ lớn vector từ trường nằm ngang theo định lý Pytago: B_xy = sqrt(mx^2 + my^2).
    // Hàm `sqrtf()` là phiên bản căn bậc hai dành riêng cho kiểu `float` (nhanh hơn `sqrt()`).
    field_ut = sqrtf(mx * mx + my * my);
    // Tính góc la bàn 2D từ tọa độ (mx, my):
    // - `atan2f(my, mx)`: hàm arctan 2 tham số, tính chính xác góc đủ 4 góc phần tư trong (-PI, +PI] radian.
    // - `* RAD_TO_DEG`: nhân hằng số có sẵn của Arduino (~57.29578) để đổi từ radian sang độ (degrees).
    // - `* IMU_MAG_YAW_SIGN`: nhân +1.0f hoặc -1.0f (cấu hình trong ArduinoPinConfig.h) để đảm bảo
    //   khi xoay xe sang TRÁI (ngược chiều kim đồng hồ), góc la bàn luôn TĂNG (+).
    // - `wrapAngle180(...)`: bọc góc kết quả gọn vào dải chuẩn (-180, +180] độ.
    mag_yaw_deg = wrapAngle180(atan2f(my, mx) * RAD_TO_DEG * IMU_MAG_YAW_SIGN);

    // Tính độ chênh lệch tuyệt đối giữa từ trường vừa đo (`field_ut`) và từ trường Trái Đất tham chiếu (`MAG_REF_FIELD_UT`).
    // Hàm `fabsf()` lấy giá trị tuyệt đối của số thực `float` (bỏ dấu âm).
    float deviation = fabsf(field_ut - MAG_REF_FIELD_UT);
    // Cổng kiểm tra nhiễu từ trường (Magnetic Anomaly Gate):
    // Nếu độ sai lệch không vượt quá ngưỡng cho phép (vd: 25% của 40 uT = 10 uT, tức nằm trong [30, 50] uT)
    // thì trả về `true` (từ trường sạch). Nếu vượt ngưỡng -> có nhiễu động cơ/kim loại -> trả về `false`.
    return (deviation <= (MAG_ANOMALY_RATIO * MAG_REF_FIELD_UT));
}

/*
 * Hàm `wrapAngle180(float angle_deg)`:
 * - Tại sao cần? Góc trên đường tròn có tính tuần hoàn chu kỳ 360° (ví dụ +190° thực chất là -170°,
 *   còn -200° thực chất là +160°). Đưa mọi góc về khoảng chuẩn (-180, +180] giúp tính sai số hướng
 *   giữa góc mục tiêu và góc hiện tại luôn là đường xoay NGẮN NHẤT (không bao giờ quay vòng 350° thay vì 10°).
 * - Cách hoạt động: Dùng 2 vòng lặp `while` liên tục trừ 360° nếu lớn hơn +180°, hoặc cộng 360° nếu <= -180°.
 */
float wrapAngle180(float angle_deg) {
    // Chừng nào góc vẫn lớn hơn +180.0 độ, trừ bớt đi 1 vòng tròn (360.0 độ).
    // Toán tử `-=` nghĩa là `angle_deg = angle_deg - 360.0f;`.
    while (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    }
    // Chừng nào góc nhỏ hơn hoặc bằng -180.0 độ, cộng thêm 1 vòng tròn (360.0 độ).
    // Nhờ dùng `<=` ở đây và `>` ở trên, góc đúng ±180° sẽ luôn quy về +180.0f (không bao giờ lặp vô hạn).
    while (angle_deg <= -180.0f) {
        angle_deg += 360.0f;
    }
    // Trả về góc đã được chuẩn hóa nằm chắc chắn trong khoảng (-180.0, +180.0].
    return angle_deg;
}

/*
 * Hàm `initImuHeading()`:
 * - Tại sao cần? Khởi động và cấu hình phần cứng cho cả 2 cảm biến trên module Grove IMU 9-DOF
 *   trước khi vòng lặp điều khiển chính bắt đầu chạy.
 * - Cách hoạt động:
 *     1. Khởi tạo I2C phần cứng ở tốc độ Fast Mode 400 kHz.
 *     2. Dò tìm địa chỉ chip ICM20600 (0x69 hoặc 0x68). Nếu không tìm thấy -> trả về `false`.
 *     3. Cấu hình ICM20600 chế độ ít nhiễu, dải ±500 dps, bộ lọc phần cứng DLPF 41 Hz.
 *     4. Lấy trung bình 300 mẫu lúc xe ĐỨNG YÊN (~1.5 giây) để xác định sai số tĩnh `gyro_z_bias_dps`.
 *     5. Nếu bật `IMU_USE_MAGNETOMETER`, dò và khởi tạo từ kế AK09918 ở chế độ đo liên tục 100 Hz.
 */
bool initImuHeading() {
    // Khởi động bus I2C phần cứng của Arduino Uno (kích hoạt chân A4 = SDA, A5 = SCL ở chế độ Master).
    Wire.begin();
    // Nâng xung nhịp I2C lên 400.000 Hz (400 kHz - I2C Fast Mode, gấp 4 lần mặc định 100 kHz)
    // để việc đọc cảm biến diễn ra cực nhanh, không làm trễ vòng lặp điều khiển 100 Hz.
    // Hậu tố `UL` nghĩa là `unsigned long` (số nguyên không dấu 32-bit, bắt buộc dùng trên Arduino Uno
    // vì kiểu `int` mặc định chỉ 16-bit, tối đa 32767 sẽ bị tràn số nếu viết 400000 thường).
    Wire.setClock(400000UL);

    // Đặt lại toàn bộ struct `state` về trạng thái sạch ban đầu (phòng trường hợp gọi lại init nhiều lần).
    state = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, false};
    // Xóa con trỏ thiết bị ICM20600 về rỗng trước khi dò mới.
    icm_dev = nullptr;
    // Đặt lại cờ sẵn sàng của từ kế AK09918 về `false`.
    ak_ready = false;

    // Dò xem trên bus I2C có chip ICM20600 ở địa chỉ mặc định `ICM20600_I2C_ADDR2` (0x69) không:
    if (probeI2cDevice(ICM20600_I2C_ADDR2)) {
        // Toán tử `&` (address-of) lấy địa chỉ bộ nhớ của đối tượng `icm_addr_high` gán vào con trỏ `icm_dev`.
        icm_dev = &icm_addr_high;
    // Nếu không thấy ở 0x69, thử dò địa chỉ dự phòng `ICM20600_I2C_ADDR1` (0x68):
    } else if (probeI2cDevice(ICM20600_I2C_ADDR1)) {
        // Trỏ `icm_dev` sang đối tượng cấu hình cho địa chỉ 0x68.
        icm_dev = &icm_addr_low;
    // Nếu cả 2 địa chỉ đều không phản hồi (chưa cắm IMU, lỏng dây SDA/SCL, hoặc hỏng cảm biến):
    } else {
        // Thoát sớm và trả về `false` an toàn (xe vẫn hoạt động được ở chế độ vòng hở không IMU).
        return false;
    }

    // Toán tử mũi tên `->` trong C++ dùng để gọi hàm thành viên thông qua một CON TRỎ đối tượng
    // (tương đương với `(*icm_dev).initialize()`).
    // Đánh thức chip ICM20600 khỏi chế độ ngủ và ghi các thanh ghi cấu hình mặc định.
    icm_dev->initialize();
    // Low-noise mode enables the hardware DLPF (41 Hz) to attenuate motor/roller vibration
    // Chuyển cảm biến 6 trục sang chế độ ÍT NHIỄU (Low-Noise) để bật bộ lọc thông thấp phần cứng
    // (DLPF - Digital Low-Pass Filter), giúp triệt tiêu rung động cơ khí từ các con lăn bánh Mecanum.
    icm_dev->setPowerMode(ICM_6AXIS_LOW_NOISE);
    // Đặt tầm đo con quay hồi chuyển là ±500 độ/giây (đủ rộng cho xe quay rất nhanh mà vẫn giữ độ mịn cao,
    // khớp với hằng số `ICM_500DPS_SENSITIVITY = 65.536f` ở đầu file).
    icm_dev->setGyroScaleRange(RANGE_500_DPS);
    // Đặt tốc độ lấy mẫu nội bộ 1 kHz với tần số cắt bộ lọc thông thấp 41 Hz: các rung lắc nhanh > 41 Hz
    // từ động cơ/mặt sàn bị lọc bỏ ngay bên trong chip cảm biến trước khi gửi sang Arduino.
    icm_dev->setGyroOutputDataRate(GYRO_RATE_1K_BW_41);
    // Chờ 50 mili-giây để mạch analog và bộ lọc số bên trong ICM20600 ổn định hoàn toàn sau khi đổi cấu hình.
    delay(50);

    // Measure stationary Gyro Z bias
    // Bắt đầu giai đoạn hiệu chuẩn sai số tĩnh (Zero-Rate Bias Calibration) cho Gyro Z:
    // LƯU Ý KHI SỬ DỤNG: Xe PHẢI ĐỨNG YÊN TUYỆT ĐỐI trong khoảng ~1.5 giây lúc vừa cấp nguồn/reset!
    // Biến `sum` cộng dồn tất cả các mẫu vận tốc góc đọc được để tính trung bình cộng.
    float sum = 0.0f;
    // Vòng lặp `for` chạy `IMU_GYRO_CALIB_SAMPLES` lần (mặc định 300 mẫu trong ArduinoPinConfig.h).
    for (int i = 0; i < IMU_GYRO_CALIB_SAMPLES; i++) {
        // Đọc số nguyên thô trục Z từ thanh ghi ICM20600:
        // - `static_cast<float>(...)`: cú pháp ép kiểu tường minh an toàn trong C++, chuyển số nguyên 16-bit
        //   sang số thực `float` TRƯỚC khi chia cho `65.536f` (nếu không ép kiểu, phép chia số nguyên sẽ làm tròn sai).
        // - Nhân `IMU_GYRO_Z_SIGN` (+1 hoặc -1) để quy về chuẩn dương = quay trái (CCW).
        float raw_dps = (static_cast<float>(icm_dev->getRawGyroscopeZ()) / ICM_500DPS_SENSITIVITY)
                        * IMU_GYRO_Z_SIGN;
        // Cộng dồn giá trị mẫu vừa đo vào tổng `sum` (`sum = sum + raw_dps`).
        sum += raw_dps;
        // Nghỉ 5 ms giữa mỗi lần lấy mẫu (300 mẫu x 5 ms = 1500 ms = 1.5 giây) để mẫu phủ đều nhiễu nhiệt theo thời gian.
        delay(5);
    }
    // Tính trung bình cộng: đây chính là độ lệch 0 (bias) của cảm biến khi đứng yên, lưu lại để trừ ở mọi lần đọc sau.
    gyro_z_bias_dps = sum / static_cast<float>(IMU_GYRO_CALIB_SAMPLES);
    // Đánh dấu hệ thống IMU (ít nhất là con quay hồi chuyển ICM20600) đã sẵn sàng hoạt động!
    state.imu_ready = true;

    // Initialize AK09918 magnetometer if present
    // Khởi tạo thêm từ kế AK09918 nếu cờ `IMU_USE_MAGNETOMETER` được bật (= 1) VÀ dò thấy chip trên bus I2C (địa chỉ 0x0C).
    // Toán tử logic `&&` (VÀ - short-circuit): nếu vế trái là 0 (tắt), vế phải sẽ không cần gọi nữa.
    if (IMU_USE_MAGNETOMETER && probeI2cDevice(AK09918_I2C_ADDR)) {
        // Khởi tạo AK09918 ở chế độ đo liên tục tần số cao nhất 100 Hz; kiểm tra mã trả về có bằng `AK09918_ERR_OK` không.
        if (ak09918.initialize(AK09918_CONTINUOUS_100HZ) == AK09918_ERR_OK) {
            // Đánh dấu chip từ kế đã sẵn sàng.
            ak_ready = true;
            // Chờ 20 ms (tối thiểu 2 chu kỳ 100 Hz) để từ kế kịp hoàn thành phép đo đầu tiên.
            delay(20);
            // Khai báo 3 biến cục bộ hứng giá trị từ trường thô 3 trục (X, Y, Z) đơn vị uT.
            float mx = 0.0f, my = 0.0f, mz = 0.0f;
            // Thử đọc mẫu từ trường đầu tiên ngay lúc khởi động:
            if (readRawMagUt(mx, my, mz)) {
                // Lưu lại giá trị thô X, Y vào `state` để tiện theo dõi/hiệu chuẩn.
                state.mag_raw_x_ut = mx;
                state.mag_raw_y_ut = my;
                // Hiệu chuẩn hard-iron/soft-iron, tính góc la bàn `state.mag_yaw_deg`, độ lớn từ trường `state.mag_field_ut`
                // và lưu kết quả kiểm tra nhiễu vào `state.mag_clean`.
                state.mag_clean = computeCalibratedMag(mx, my, state.mag_yaw_deg, state.mag_field_ut);
                // Nếu người dùng đã hiệu chuẩn la bàn xong (`MAG_CALIBRATED == 1`) VÀ từ trường lúc bật máy sạch:
                if (MAG_CALIBRATED && state.mag_clean) {
                    // Khởi tạo góc hướng ban đầu của xe đúng bằng hướng la bàn tuyệt đối thay vì 0°.
                    state.yaw_deg = state.mag_yaw_deg;
                }
            }
        }
    }

    // Trả về `true` báo hiệu IMU đã khởi tạo thành công (ngay cả khi không có từ kế, Gyro Z vẫn chạy độc lập tốt).
    return true;
}

/*
 * Hàm `readCalibratedGyroZ()`:
 * - Tại sao cần? Cung cấp tốc độ xoay thực tế (độ/giây) sạch nhiễu cho cả bộ lọc hướng
 *   `updateImuHeading()` lẫn thành phần đạo hàm (D - Derivative damping) trong bộ điều khiển PD giữ thẳng.
 * - Cách hoạt động: Đọc raw Gyro Z -> đổi sang độ/s -> chỉnh dấu -> trừ sai số tĩnh (bias) ->
 *   cắt bỏ nhiễu trắng nhỏ hơn ngưỡng vùng chết (`IMU_GYRO_DEADBAND_DPS`).
 */
float readCalibratedGyroZ() {
    // Kiểm tra bảo vệ an toàn (Guard Clause): nếu IMU chưa sẵn sàng (`!state.imu_ready`) HOẶC (`||`)
    // con trỏ `icm_dev` đang rỗng (`nullptr`), lập tức trả về 0.0f để tránh truy cập vùng nhớ lỗi gây treo Arduino.
    if (!state.imu_ready || icm_dev == nullptr) {
        return 0.0f;
    }

    // Đọc giá trị số nguyên thô trục Z qua I2C, ép sang `float`, chia độ nhạy 65.536 LSB/(deg/s)
    // và nhân hệ số dấu `IMU_GYRO_Z_SIGN` (+1 hoặc -1).
    float raw_dps = (static_cast<float>(icm_dev->getRawGyroscopeZ()) / ICM_500DPS_SENSITIVITY)
                    * IMU_GYRO_Z_SIGN;
    // Trừ đi sai số tĩnh (bias) đo được lúc khởi động để đưa giá trị khi đứng yên về sát 0.0.
    float gz = raw_dps - gyro_z_bias_dps;

    // Áp dụng vùng chết (Deadband): nếu tốc độ xoay đo được có trị tuyệt đối nhỏ hơn ngưỡng nhiễu nền
    // (`IMU_GYRO_DEADBAND_DPS`, mặc định 0.3 độ/giây), coi như xe đang đứng yên hoàn toàn (ép về 0.0f).
    // Điều này ngăn góc yaw bị trôi từ từ (random walk drift) do nhiễu điện tử khi xe đỗ tại chỗ.
    if (fabsf(gz) < IMU_GYRO_DEADBAND_DPS) {
        gz = 0.0f;
    }
    // Trả về vận tốc góc trục Z đã làm sạch (đơn vị: độ/giây; dương = quay trái, âm = quay phải).
    return gz;
}

/*
 * Hàm `readRawMagUt(float& mx_ut, float& my_ut, float& mz_ut)`:
 * - Tại sao cần? Đọc vector từ trường 3 chiều từ chip AK09918 và quy đổi sang đơn vị vật lý microTesla (uT).
 * - Cách hoạt động: Kiểm tra cờ sẵn sàng -> hỏi chip xem có mẫu mới chưa -> đọc 3 số nguyên thô ->
 *   nhân với hệ số 0.15 uT/LSB và ghi ra 3 biến tham chiếu.
 */
bool readRawMagUt(float& mx_ut, float& my_ut, float& mz_ut) {
    // Nếu chip AK09918 chưa được khởi tạo thành công, trả về `false` ngay lập tức.
    if (!ak_ready) {
        return false;
    }

    // Hỏi thanh ghi trạng thái của AK09918 xem đã có dữ liệu đo mới chưa (DRDY bit).
    // Nếu chưa có dữ liệu mới (khác `AK09918_ERR_OK`), trả về `false` để không đọc trùng dữ liệu cũ.
    if (ak09918.isDataReady() != AK09918_ERR_OK) {
        return false;
    }

    // Khai báo 3 biến số nguyên có dấu 32-bit (`int32_t`) để thư viện AK09918 ghi giá trị ADC thô vào.
    int32_t rx = 0, ry = 0, rz = 0;
    // Gọi hàm đọc 3 trục cùng lúc từ chip AK09918. Truyền địa chỉ các biến (`&rx, &ry, &rz`) vì thư viện
    // yêu cầu tham số kiểu con trỏ (`int32_t*`). Kết quả mã lỗi lưu vào biến kiểu enum `AK09918_err_type_t`.
    AK09918_err_type_t err = ak09918.getRawData(&rx, &ry, &rz);
    // Nếu quá trình đọc I2C gặp lỗi hoặc cảm biến bị bão hòa từ trường (overflow), hủy mẫu này và trả về `false`.
    if (err != AK09918_ERR_OK) {
        return false;
    }

    // Đổi từ giá trị số nguyên thô sang đơn vị vật lý microTesla (uT) bằng cách ép sang `float` và nhân 0.15f.
    // Ghi trực tiếp vào 3 biến tham chiếu đầu ra cho hàm gọi bên ngoài sử dụng.
    mx_ut = static_cast<float>(rx) * AK_UT_PER_LSB;
    my_ut = static_cast<float>(ry) * AK_UT_PER_LSB;
    mz_ut = static_cast<float>(rz) * AK_UT_PER_LSB;
    // Báo đọc thành công một mẫu từ trường mới!
    return true;
}

/*
 * Hàm `updateImuHeading(float dt_sec)`:
 * - Tại sao cần? Đây là "trái tim" của thuật toán ước lượng góc hướng (Sensor Fusion), được gọi đều đặn
 *   trong vòng lặp điều khiển (ví dụ mỗi 10 ms => `dt_sec = 0.01f` giây).
 * - Cách hoạt động (Bộ lọc bù trên đường tròn - Circular Complementary Filter):
 *     1. Dự đoán ngắn hạn bằng tích phân Gyro Z: `yaw_gyro = yaw_cũ + gz * dt_sec`.
 *        Ưu điểm: cực mượt, đáp ứng tức thì, không sợ nhiễu từ trường. Nhược điểm: tích lũy sai số trôi lâu dài.
 *     2. Hiệu chỉnh dài hạn bằng từ kế AK09918 (nếu đã hiệu chuẩn và từ trường vượt qua cổng chống nhiễu):
 *        Tính sai số góc ngắn nhất `mag_err = wrapAngle180(mag_yaw - yaw_gyro)` (rất quan trọng để không bị
 *        nhảy góc khi đi qua ranh giới ±180°!), sau đó kéo nhẹ `yaw_gyro` về phía la bàn một lượng nhỏ
 *        `(1 - alpha) * mag_err` (mặc định 2% mỗi bước, tức 98% Gyro + 2% Magnetometer).
 */
ImuState updateImuHeading(float dt_sec) {
    // Nếu cảm biến chưa khởi tạo thành công, trả về nguyên trạng `state` hiện tại mà không tính toán gì.
    if (!state.imu_ready) {
        return state;
    }

    // Đọc tốc độ xoay trục Z hiện tại (độ/giây, đã trừ bias và cắt deadband).
    float gz = readCalibratedGyroZ();
    // Cập nhật tốc độ xoay mới nhất vào struct trạng thái để bộ điều khiển PD hoặc telemetry đọc dùng.
    state.gyro_z_dps = gz;

    // Tích phân vận tốc góc theo thời gian (công thức vật lý: góc_mới = góc_cũ + vận_tốc_góc * thời_gian)
    // rồi bọc về (-180, +180] độ. Đây là góc ước lượng thuần từ Gyro.
    float yaw_gyro = wrapAngle180(state.yaw_deg + gz * dt_sec);
    // Trọng số bộ lọc bù `alpha`: mặc định đặt bằng `1.0f` (tức 100% tin vào Gyro, 0% la bàn).
    // Nếu la bàn không có dữ liệu mới, chưa hiệu chuẩn, hoặc đang bị nhiễu kim loại/động cơ,
    // `alpha` giữ nguyên `1.0f` nên xe tự động chạy an toàn hoàn toàn bằng Gyro!
    float alpha = 1.0f;

    // Khai báo 3 biến tạm để thử đọc mẫu mới từ từ kế AK09918.
    float mx = 0.0f, my = 0.0f, mz = 0.0f;
    // Nếu bật tính năng dùng từ kế VÀ đọc thành công một mẫu từ trường mới:
    if (IMU_USE_MAGNETOMETER && readRawMagUt(mx, my, mz)) {
        // Cập nhật giá trị từ trường thô X, Y vào `state`.
        state.mag_raw_x_ut = mx;
        state.mag_raw_y_ut = my;
        // Hiệu chuẩn từ trường, tính góc la bàn 2D và kiểm tra xem mẫu có sạch (không nhiễu) hay không.
        state.mag_clean = computeCalibratedMag(mx, my, state.mag_yaw_deg, state.mag_field_ut);

        // Chỉ cho phép la bàn tham gia sửa góc khi ĐỒNG THỜI thỏa 2 điều kiện:
        // (1) Đã hiệu chuẩn thông số hard-iron/soft-iron (`MAG_CALIBRATED == 1`)
        // (2) Mẫu đo hiện tại vượt qua cổng phát hiện nhiễu từ trường (`state.mag_clean == true`).
        if (MAG_CALIBRATED && state.mag_clean) {
            // Giảm trọng số Gyro xuống `IMU_COMP_ALPHA` (mặc định 0.98f => 98% Gyro + 2% La bàn).
            alpha = IMU_COMP_ALPHA;
        }
    }

    // Nếu `alpha < 1.0f` (tức là có dữ liệu la bàn sạch đủ điều kiện để hợp nhất):
    if (alpha < 1.0f) {
        // Tính độ lệch ngắn nhất giữa góc la bàn và góc dự đoán từ Gyro, bọc về (-180, +180].
        // Phải bọc sai số trước khi nhân hệ số! (Ví dụ: mag = -179°, gyro = +179° -> hiệu thô = -358°,
        // sau khi wrapAngle180 sẽ thành +2° -> kéo đúng chiều ngắn nhất thay vì quay ngược 358°!).
        float mag_err = wrapAngle180(state.mag_yaw_deg - yaw_gyro);
        // Công thức Bộ lọc bù (Complementary Filter): kéo nhẹ góc Gyro về phía la bàn một phần `(1.0f - alpha)`
        // (2% của sai số `mag_err`) rồi bọc lại về khoảng (-180, +180].
        state.yaw_deg = wrapAngle180(yaw_gyro + (1.0f - alpha) * mag_err);
    } else {
        // Nếu không dùng la bàn ở bước này (`alpha == 1.0f`), lấy thẳng kết quả tích phân từ Gyro Z.
        state.yaw_deg = yaw_gyro;
    }

    // Trả về bản sao struct `state` chứa toàn bộ dữ liệu mới nhất cho vòng lặp điều khiển sử dụng.
    return state;
}

/*
 * Hàm `resetImuYaw(float new_yaw_deg)`:
 * - Tại sao cần? Cho phép đặt lại góc 0° (hoặc góc mốc bất kỳ) trước khi bắt đầu một lệnh đi thẳng
 *   hoặc xoay góc tương đối (ví dụ: "đặt hướng hiện tại là 0°, sau đó xoay đúng +90°").
 * - Lưu ý cú pháp C++: Giá trị tham số mặc định `= 0.0f` đã khai báo trong ImuHeading.h nên
 *   KHÔNG ĐƯỢC viết lại ở file .cpp này.
 */
void resetImuYaw(float new_yaw_deg) {
    // Bọc giá trị góc mới về (-180, +180] và ghi đè trực tiếp vào góc hướng hiện tại trong `state`.
    state.yaw_deg = wrapAngle180(new_yaw_deg);
}

/*
 * Hàm `getImuState()`:
 * - Tại sao cần? Cho phép các phần khác của chương trình (như bộ gửi trạng thái UART 5 Hz sang ESP32)
 *   lấy nhanh trạng thái IMU gần nhất đã lưu trong RAM mà không tốn thời gian gọi lại giao tiếp I2C.
 */
ImuState getImuState() {
    // Trả về bản sao của biến nội bộ `state`.
    return state;
}
