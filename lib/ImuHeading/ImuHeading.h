/*
 * ============================================================================
 * GIỚI THIỆU TỔNG QUAN FILE: ImuHeading.h
 * ============================================================================
 * 1. Vai trò trong dự án Xe Tự Hành (Autonomous Robot Car):
 *    - Đây là file Header (.h) khai báo cấu trúc dữ liệu và các hàm xử lý góc
 *      hướng (Yaw / Heading) cho cảm biến Grove IMU 9-DOF gắn trên Arduino Uno.
 *    - Cụm cảm biến IMU 9-DOF gồm 2 chip nằm chung trên bus I2C PHẦN CỨNG
 *      (Hardware I2C: chân A4 = SDA, chân A5 = SCL, thư viện `Wire` 400 kHz):
 *        + Chip ICM20600 (6 trục: Con quay hồi chuyển Gyro + Gia tốc kế Accel):
 *          Ta dùng trục Gyro Z đo tốc độ xoay ngang (độ/giây) vì phản hồi cực
 *          nhanh, mượt và miễn nhiễm với nhiễu từ trường từ động cơ.
 *        + Chip AK09918 (3 trục: Từ kế Magnetometer / la bàn điện tử):
 *          Đo từ trường Trái Đất giúp sửa sai số trôi góc tích lũy dài hạn
 *          (gyro drift) cho Gyro Z.
 *    - Thuật toán lõi: Bộ lọc bù (Complementary Filter) kết hợp Gyro Z (ngắn hạn)
 *      và AK09918 (dài hạn), đi kèm "cổng phát hiện nhiễu từ trường" (Magnetic
 *      Anomaly Gate) để tự động bỏ qua la bàn nếu động cơ/kim loại làm méo từ trường.
 *
 * 2. Quy ước chiều quay chuẩn trong toàn bộ dự án:
 *    - Quay NGƯỢC chiều kim đồng hồ (CCW = rẽ TRÁI): góc yaw TĂNG (+), gyro_z DƯƠNG (+).
 *    - Quay CÙNG chiều kim đồng hồ (CW = rẽ PHẢI): góc yaw GIẢM (-), gyro_z ÂM (-).
 * ============================================================================
 */

// Include Guard: đảm bảo file header này chỉ được biên dịch 1 lần duy nhất dù bị
// #include từ nhiều file .cpp khác nhau trong cùng dự án.
#ifndef IMU_HEADING_H
#define IMU_HEADING_H

// Nạp thư viện lõi Arduino. Dấu ngoặc nhọn `<...>` báo trình biên dịch tìm file trong
// thư mục thư viện chuẩn của hệ thống/SDK (khác với dấu `"..."` ưu tiên tìm trong dự án).
#include <Arduino.h>

/**
 * Snapshot of fused 9-DOF heading state (ICM20600 Gyro Z + AK09918 Magnetometer).
 * Sign convention: +yaw_deg and +gyro_z_dps are Counter-Clockwise (turning left).
 */
/*
 * Khai báo `struct ImuState` (kiểu dữ liệu cấu trúc trong C++):
 * - Tại sao cần `struct`? Vì mỗi lần cập nhật IMU ta thu được tới 8 thông số khác nhau
 *   (góc hướng, tốc độ xoay, góc la bàn, cường độ từ trường, cờ trạng thái...). Gom chúng
 *   vào một `struct` giúp hàm `updateImuHeading()` trả về trọn vẹn 1 "bức ảnh chụp trạng thái"
 *   (snapshot) gọn gàng thay vì phải dùng quá nhiều biến toàn cục hay tham số đầu ra.
 * - Khác với `class` (mặc định là `private`), mọi trường bên trong `struct` mặc định đều
 *   là `public`, nên code bên ngoài truy cập thẳng qua dấu chấm (vd: `imu.yaw_deg`).
 */
struct ImuState {
    // Kiểu `float` là số thực dấu phẩy động 32-bit (có phần thập phân, vd: -45.25).
    // Góc hướng (Yaw) ĐÃ HỢP NHẤT giữa Gyro và La bàn, luôn được bọc về khoảng (-180, +180] độ.
    float yaw_deg;        // Fused heading in (-180, +180] degrees
    // Tốc độ xoay quanh trục thẳng đứng Z (đơn vị: độ/giây - dps), ĐÃ trừ sai số tĩnh (bias)
    // và ĐÃ áp dụng vùng chết (deadband) để triệt tiêu nhiễu rung nhỏ khi xe đứng yên.
    float gyro_z_dps;     // Bias-corrected & deadbanded Z angular rate (deg/s)
    // Góc la bàn 2D tính riêng từ từ kế AK09918 (đã bù hard-iron/soft-iron), nằm trong (-180, +180] độ.
    float mag_yaw_deg;    // Calibrated 2D compass heading in (-180, +180] degrees
    // Độ lớn vector từ trường nằm ngang B_xy = sqrt(mx^2 + my^2), đơn vị microTesla (uT).
    // Dùng để kiểm tra xem môi trường xung quanh có đang bị nhiễu kim loại/động cơ hay không.
    float mag_field_ut;   // Horizontal magnetic field magnitude B_xy (uT)
    // Giá trị từ trường THÔ trục X (chưa trừ offset hiệu chuẩn), đơn vị uT.
    // Được lưu lại để gửi lên Serial/ESP32 phục vụ chế độ hiệu chuẩn la bàn (MODE_IMU_CALIBRATE).
    float mag_raw_x_ut;   // Latest uncalibrated magnetometer X reading (uT)
    // Giá trị từ trường THÔ trục Y (chưa trừ offset hiệu chuẩn), đơn vị uT.
    float mag_raw_y_ut;   // Latest uncalibrated magnetometer Y reading (uT)
    // Kiểu `bool` (true/false): bằng `true` nếu mẫu đo từ kế AK09918 vừa rồi vượt qua cổng kiểm tra
    // nhiễu từ trường (từ trường sạch, tin dùng được để sửa trôi góc cho Gyro).
    bool  mag_clean;      // True if AK09918 reading passed the anomaly gate
    // Bằng `true` nếu chip con quay hồi chuyển ICM20600 đã được phát hiện trên bus I2C và
    // hoàn tất đo sai số tĩnh (bias calibration) khi khởi động.
    bool  imu_ready;      // True if ICM20600 was detected and bias-calibrated
};

/** Wrap any angle (degrees) into the canonical (-180.0, +180.0] range. */
// Khai báo nguyên mẫu hàm `wrapAngle180`:
// - Tại sao cần? Khi cộng/trừ góc (vd: 170° + 30° = 200°), góc vượt quá ±180° sẽ làm bộ điều
//   khiển PID xoay nhầm đường vòng dài. Hàm này chuẩn hóa mọi góc bất kỳ về dải (-180.0, +180.0] độ
//   (ví dụ 200° -> -160°) để luôn lấy đường xoay ngắn nhất.
float wrapAngle180(float angle_deg);

/**
 * Initialize Wire (A4/A5), configure ICM20600 (±500 dps, 41 Hz DLPF) and
 * AK09918 (100 Hz continuous mode), and measure stationary Gyro Z bias.
 * Returns false cleanly if the IMU is not detected on the I2C bus.
 */
// Khai báo hàm khởi tạo hệ thống IMU (gọi 1 lần trong `setup()`):
// - Khởi động I2C phần cứng `Wire` (chân A4/A5) tốc độ 400 kHz.
// - Dò và cấu hình ICM20600 (dải đo ±500 độ/s, bộ lọc thông thấp phần cứng DLPF 41 Hz) và AK09918 (100 Hz).
// - Đọc trung bình 300 mẫu lúc xe ĐỨNG YÊN để đo sai số trôi tĩnh (bias) của Gyro Z.
// - Trả về `true` nếu tìm thấy ICM20600, trả về `false` an toàn nếu không gắn/đứt dây IMU.
bool initImuHeading();

/** Read calibrated Gyro Z angular rate in deg/s (+CCW / -CW). */
// Đọc tức thời tốc độ xoay trục Z (độ/giây) từ ICM20600, đã trừ sai số tĩnh (bias),
// đã chỉnh dấu (+ quay trái / - quay phải) và đã cắt nhiễu vùng chết (deadband).
float readCalibratedGyroZ();

/** Read raw AK09918 magnetic field vector in uT (1 LSB = 0.15 uT). */
// Đọc vector từ trường thô 3 trục (X, Y, Z) từ từ kế AK09918 và quy đổi sang đơn vị microTesla (uT).
// - Ký hiệu `&` sau kiểu `float` (`float& mx_ut`) là TRUYỀN THAM CHIẾU (Pass by Reference) trong C++:
//   hàm không tạo bản sao mà ghi trực tiếp kết quả đo được vào 3 biến bên ngoài do người gọi truyền vào.
// - Giá trị trả về kiểu `bool`: `true` nếu có dữ liệu mới và đọc thành công, `false` nếu chưa sẵn sàng/lỗi.
bool readRawMagUt(float& mx_ut, float& my_ut, float& mz_ut);

/**
 * Advance the Complementary Filter by dt_sec seconds using Gyro Z integration
 * and AK09918 drift correction (gated by the magnetic anomaly check).
 */
// Cập nhật Bộ lọc bù (Complementary Filter) cho một chu kỳ thời gian `dt_sec` (tính bằng giây,
// ví dụ 0.01 giây khi chạy vòng lặp điều khiển ở tần số 100 Hz):
// - Tích phân tốc độ xoay Gyro Z để cập nhật nhanh góc yaw.
// - Nếu có dữ liệu la bàn AK09918 sạch (không nhiễu), kéo nhẹ góc yaw về hướng la bàn để chống trôi dài hạn.
// - Trả về bản sao `ImuState` mới nhất sau khi tính toán.
ImuState updateImuHeading(float dt_sec);

/** Reset the current fused yaw angle (degrees, wrapped to (-180, +180]). */
// Đặt lại góc hướng hiện tại về một giá trị mong muốn (tự động bọc về khoảng (-180, +180] độ).
// - Cú pháp `= 0.0f` là THAM SỐ MẶC ĐỊNH (Default Argument) trong C++:
//   + Nếu gọi `resetImuYaw()` không truyền số -> tự hiểu `new_yaw_deg = 0.0f` (đặt hướng hiện tại làm mốc 0°).
//   + Nếu gọi `resetImuYaw(90.0f)` -> đặt góc hiện tại bằng 90°.
// - Hậu tố `f` sau `0.0` ép hằng số kiểu `float` (32-bit) thay vì `double` (64-bit) để tối ưu tốc độ trên Arduino.
void resetImuYaw(float new_yaw_deg = 0.0f);

/** Return the most recently computed IMU state without triggering I2C reads. */
// Trả về trạng thái IMU gần nhất đã được tính sẵn trong bộ nhớ RAM mà KHÔNG thực hiện đọc I2C mới.
// Hữu ích khi các module khác (ví dụ gửi gói telemetry UART) chỉ cần xem nhanh góc hiện tại.
ImuState getImuState();

// Kết thúc khối Include Guard tương ứng với `#ifndef IMU_HEADING_H` ở đầu file.
#endif // IMU_HEADING_H
