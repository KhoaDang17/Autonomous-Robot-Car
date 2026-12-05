// ============================================================================
// TỔNG QUAN FILE (include/ESP32PinConfig.h):
// Đây là "bảng điều khiển trung tâm" chứa toàn bộ CHÂN CẮM, KÍCH THƯỚC VẬT LÝ
// CỦA XE, NGƯỠNG AN TOÀN, THAM SỐ CẢM BIẾN (RPLiDAR C1 + 3 HC-SR04), THAM SỐ
// THUẬT TOÁN TRÁNH VẬT CẢN (VFH-lite) và CẤU HÌNH ĐA LUỒNG FREERTOS cho bộ não
// FireBeetle 2 ESP32-C6.
//
// Mọi file .cpp trên ESP32 đều #include file này để dùng chung một nguồn hằng số
// duy nhất, giúp việc tinh chỉnh (tuning) xe cực kỳ dễ dàng và đồng bộ.
// ============================================================================

// Include Guard: chống nạp trùng lặp file header này nhiều lần trong cùng 1 lần biên dịch
#ifndef ESP32_PIN_CONFIG_H
#define ESP32_PIN_CONFIG_H

// Nạp thư viện lõi Arduino cho ESP32
#include <Arduino.h>

// ============================================================================
// 1. SERIAL INTERFACES (DFROBOT FIREBEETLE 2 ESP32-C6 - SINGLE-CORE RISC-V)
// (Tiếng Việt) 1. CÁC CỔNG GIAO TIẾP NỐI TIẾP (UART / USB) TRÊN ESP32-C6
// Lưu ý: Chip ESP32-C6 chỉ có 1 nhân CPU (single-core RISC-V), có 3 kênh Serial:
//   - Serial  (USB-C CDC) : Nối máy tính xem log & bấm phím điều khiển
//   - Serial1 (UART1)     : Nối Arduino Uno gửi lệnh lái & nhận góc IMU
//   - Serial0 (UART0)     : Nối cảm biến quét laser 360 độ RPLiDAR C1 tốc độ cực cao
// ============================================================================

// USB-C CDC Serial Monitor for PC debug telemetry & interactive keys
// (Tiếng Việt) Tốc độ cổng USB-C nối máy tính để in thông số (telemetry) và nhận phím tắt ('p', 's', 'g', 'z', 'r'...)
#define DEBUG_SERIAL_BAUD             115200UL

// UART1 (Serial1) -> Arduino Uno Motor & IMU Driver (SoftwareSerial on D7/D4)
// Wiring: Arduino D7 (RX) <- ESP32 GPIO 5 (TX)  [direct]
//         Arduino D4 (TX) -> ESP32 GPIO 4 (RX)  [via 5V -> 3.3V voltage divider]
// (Tiếng Việt) Cổng UART1 nói chuyện với Arduino Uno:
//   - Chân nhận (RX) của ESP32 là GPIO 4 (nhận tín hiệu đã hạ áp 5V->3.3V từ chân D4 của Uno)
//   - Chân phát (TX) của ESP32 là GPIO 5 (nối thẳng vào chân D7 của Uno)
//   - Tốc độ 19200 bps (không để cao hơn vì SoftwareSerial của Arduino Uno 16MHz dễ bị lỗi bit ở tốc độ cao)
#define ARDUINO_UART_RX_PIN           4
#define ARDUINO_UART_TX_PIN           5
#define ARDUINO_UART_BAUD             19200UL

// UART0 (Serial0 native pins) -> SLAMTEC RPLiDAR C1 (3.3V TTL, 460800 bps 8N1)
// Wiring: RPLiDAR Yellow (TX) -> ESP32 GPIO 17 (RX)
//         RPLiDAR Green  (RX) <- ESP32 GPIO 16 (TX)
//         RPLiDAR Red   (VCC) <- Dedicated 5V (>= 800mA startup, 260mA run)
//         RPLiDAR Black (GND) -- Common GND with ESP32-C6
// (Tiếng Việt) Cổng UART0 nối với cảm biến laser RPLiDAR C1 (chuẩn 3.3V, 460800 bps, 8 bit dữ liệu, không parity, 1 stop bit):
//   - Dây Vàng (TX của LiDAR) -> GPIO 17 (RX của ESP32)
//   - Dây Xanh lá (RX của LiDAR) <- GPIO 16 (TX của ESP32)
//   - Nguồn 5V riêng cho LiDAR vì lúc khởi động motor quay cần dòng đỉnh >= 800mA
//   - RX_BUF_SIZE = 4096 byte: mở rộng bộ đệm nhận phần cứng UART0 lên 4KB (mặc định chỉ 256 byte)
//     để không bao giờ bị mất gói tin laser dù LiDAR bắn dữ liệu siêu nhanh 460800 bit/giây!
#define LIDAR_UART_RX_PIN             17
#define LIDAR_UART_TX_PIN             16
#define LIDAR_UART_BAUD               460800UL
#define LIDAR_UART_RX_BUF_SIZE        4096

// ============================================================================
// 2. MEASURED PHYSICAL ROBOT GEOMETRY (ALL ORIGIN AT LIDAR ROTATION CENTER)
// (Tiếng Việt) 2. KÍCH THƯỚC HÌNH HỌC THỰC TẾ CỦA XE (GỐC TỌA ĐỘ TẠI TÂM LIDAR)
// ============================================================================
// Measured chassis dimensions:
//   - Total length: 240 mm | Total width: 210 mm | Mecanum wheel dia: 58 mm
//   - LiDAR optical height: ~260 mm above floor | HC-SR04 height: ~25 mm above floor
//   - LiDAR & IMU center is offset slightly right & rearward relative to front mount:
//       * Front-most bumper (US mount tip) : +160 mm ahead of LiDAR center
//       * Rear edge                        :  -80 mm behind LiDAR center
//       * Left edge                        : -120 mm to the left of LiDAR center
//       * Right edge                       :  +90 mm to the right of LiDAR center
// (Tiếng Việt) Tại sao phải đo chính xác khoảng cách từ tâm LiDAR ra 4 mép xe?
// -> Vì LiDAR đặt KHÔNG nằm chính giữa hình chữ nhật thân xe (nó hơi lệch về phía sau và sang phải).
//    Nếu coi xe là hình tròn đều, mũi xe dài +160mm phía trước hoặc mép trái rộng -120mm sẽ dễ quẹt vào vật cản!
//    Việc khai báo 4 khoảng cách bất đối xứng này giúp thuật toán biết chính xác vị trí 4 cạnh thân xe.
#define ROBOT_LENGTH_MM               240.0f // Tổng chiều dài xe từ mũi cản trước tới đuôi (24 cm)
#define ROBOT_WIDTH_MM                210.0f // Tổng chiều rộng xe từ mép trái sang mép phải (21 cm)
#define LIDAR_TO_FRONT_MM             160.0f // Từ tâm quay LiDAR tới đầu mũi cản trước (chỗ gắn siêu âm giữa) = 16 cm
#define LIDAR_TO_REAR_MM              80.0f  // Từ tâm LiDAR tới mép đuôi xe = 8 cm
#define LIDAR_TO_LEFT_MM              120.0f // Từ tâm LiDAR tới mép trái thân xe = 12 cm
#define LIDAR_TO_RIGHT_MM             90.0f  // Từ tâm LiDAR tới mép phải thân xe = 9 cm

// Extra clearance margin (LiDAR +/-30 mm spec + Mecanum roller slip)
// (Tiếng Việt) Khoảng hở an toàn cộng thêm (45mm) để bù sai số đo ±30mm của LiDAR và độ trượt của con lăn bánh Mecanum
#define ROBOT_SAFETY_MARGIN_MM        45.0f

// Asymmetric lateral inflation extents & rectangular collision box half-widths
// (Tiếng Việt) Bề rộng "làm phồng" vật cản (C-space inflation) và bề rộng hộp kiểm tra va chạm phía trước:
// Thay vì kiểm tra xe hình chữ nhật to, ta phóng to mọi vật cản sang trái/phải đúng bằng nửa bề rộng xe + lề an toàn,
// lúc đó xe chỉ còn là 1 điểm (tia laser) để tìm khe trống cực nhanh!
// Lưu ý: dùng ngoặc tròn (...) bọc biểu thức trong #define là thói quen C/C++ bắt buộc để tránh sai thứ tự nhân/chia khi thay thế macro.
#define INFLATE_LEFT_EXTENT_MM        (LIDAR_TO_LEFT_MM  + ROBOT_SAFETY_MARGIN_MM)   // 165 mm | Độ phồng sang trái = 120 + 45 = 165 mm
#define INFLATE_RIGHT_EXTENT_MM       (LIDAR_TO_RIGHT_MM + ROBOT_SAFETY_MARGIN_MM)   // 135 mm | Độ phồng sang phải = 90 + 45 = 135 mm
#define COLLISION_BOX_LEFT_MM         (LIDAR_TO_LEFT_MM  + 40.0f)                    // 160 mm | Nửa trái của "hộp quét va chạm" phía trước xe
#define COLLISION_BOX_RIGHT_MM        (LIDAR_TO_RIGHT_MM + 40.0f)                    // 130 mm | Nửa phải của "hộp quét va chạm" phía trước xe

// Circumscribed worst-case corner radius (front-left = sqrt(160^2 + 120^2) = 200 mm)
// (Tiếng Việt) Bán kính đường tròn ngoại tiếp lớn nhất của xe (từ tâm LiDAR tới góc trước-trái theo định lý Pytago: căn(160^2 + 120^2) = 200 mm).
// Khi xe xoay tại chỗ 360 độ, mọi vật nằm ngoài bán kính 200mm sẽ không bị góc xe quẹt trúng.
#define ROBOT_RADIUS_MM               200.0f

// ============================================================================
// 3. RPLIDAR C1 PROTOCOL, POLAR SECTOR BINNING & THIN-OBJECT FILTERING
// (Tiếng Việt) 3. GIAO THỨC RPLIDAR C1, CHIA 72 GÓC QUẠT & LỌC VẬT THỂ MẢNH
// ============================================================================

// Polar histogram resolution: 72 sectors x 5 deg/sector = 360 deg
// Sector index 36 is centered at 0.0 deg (straight ahead).
// Negative angles [-180, 0) = Left; Positive angles (0, +180) = Right.
// (Tiếng Việt) Cách biểu diễn bản đồ 360 độ xung quanh xe (Biểu đồ cực - Polar Histogram):
// Chia vòng tròn 360 độ thành 72 ô góc quạt (sector), mỗi ô rộng đúng 5 độ:
//   - Ô số 0  ứng với -180 độ (ngay sau lưng)
//   - Ô số 36 ứng với    0 độ (ngay chính diện trước mũi xe)
//   - Ô số 71 ứng với +175 độ (sau lưng bên phải)
//   - Góc âm = bên TRÁI xe, góc dương = bên PHẢI xe.
#define LIDAR_NUM_SECTORS             72
#define LIDAR_SECTOR_WIDTH_DEG        5.0f
#define LIDAR_CENTER_SECTOR_IDX       36

// Mechanical mounting offset added to raw RPLiDAR C1 clockwise angle (deg).
// 0.0f when the top triangle arrow (0 deg) points straight forward.
// (Tiếng Việt) Góc lệch lắp đặt cơ khí của LiDAR: nếu mũi tên tam giác 0° trên nóc LiDAR
// hướng thẳng về phía trước xe thì để 0.0f; nếu lắp xoay lệch 90° thì sửa số này mà không cần tháo ốc.
#define LIDAR_MOUNT_ANGLE_OFFSET_DEG  0.0f

// Point filtering thresholds (tuned to catch thin dark/stainless chair legs)
// (Tiếng Việt) Các ngưỡng lọc điểm laser (được tinh chỉnh đặc biệt để bắt được chân ghế đen/inox mảnh):
#define LIDAR_MIN_VALID_MM            50.0f    // Datasheet blind zone < 0.05 m | Vùng mù dưới 5cm (50mm) theo thông số nhà sản xuất -> loại bỏ nhiễu gần
#define LIDAR_MAX_AVOID_MM            4000.0f  // Cap obstacle-avoidance horizon at 4.0 m | Tầm nhìn tránh vật cản tối đa 4 mét (xa hơn coi như trống hoàn toàn)
#define LIDAR_MIN_QUALITY             5        // Lowered from 10->5 to retain thin matte-black/steel legs | Ngưỡng chất lượng tia phản xạ tối thiểu (hạ từ 10 xuống 5 vì chân ghế sơn đen mờ hấp thụ ánh sáng laser khiến tín hiệu phản xạ yếu)
#define LIDAR_MIN_POINTS_PER_SCAN     30       // Ignore tiny partial frames during motor spin-up | Mỗi vòng quét phải có ít nhất 30 điểm hợp lệ mới công nhận (bỏ qua các khung nửa vời lúc motor LiDAR mới khởi động)
#define LIDAR_THIN_OBJ_TOL_MM         180.0f   // Cross-sector / temporal match window for single-hit thin legs | Sai số khớp khoảng cách (18cm) để xác nhận 1 điểm bắn trúng vật mảnh là thật (khớp với ô kế bên hoặc vòng quét trước đó) chứ không phải nhiễu ngẫu nhiên

// Stream watchdog & recovery timing
// (Tiếng Việt) Thời gian giám sát & tự khôi phục luồng LiDAR nếu bị treo hoặc rớt tín hiệu:
#define LIDAR_WATCHDOG_TIMEOUT_MS     1000UL   // Auto-recover if no valid sample for > 1 s | Quá 1 giây không có điểm laser nào hợp lệ -> tự động gửi lệnh Reset khởi động lại LiDAR
#define LIDAR_SCAN_FRESH_MAX_AGE_MS   500UL    // Max age for a scan snapshot to be trusted | Dữ liệu vòng quét cũ quá 0.5 giây sẽ bị coi là hết hạn (stale), không tin dùng nữa
#define LIDAR_STOP_WAIT_MS            20UL     // >= 10 ms per SLAMTEC protocol rev 2.8 | Thời gian chờ tối thiểu sau lệnh STOP (theo tài liệu SLAMTEC phải >= 10ms)
#define LIDAR_RESET_WAIT_MS           600UL    // >= 500 ms per SLAMTEC protocol rev 2.8 | Thời gian chờ LiDAR khởi động lại xong sau lệnh RESET (tài liệu yêu cầu >= 500ms)
#define LIDAR_DESC_TIMEOUT_MS         300UL    // Descriptor response wait timeout | Thời gian tối đa chờ LiDAR trả về gói mô tả 7 byte xác nhận đã bắt đầu quét

// ============================================================================
// 4. THREE FRONT ULTRASONIC SENSORS (TRAPEZOID /-\ ARRAY, NON-BLOCKING ISR)
// (Tiếng Việt) 4. CỤM 3 CẢM BIẾN SIÊU ÂM PHÍA TRƯỚC (HÌNH THANG /-\, DÙNG NGẮT ISR)
// Tại sao đã có LiDAR 360° vẫn cần thêm 3 siêu âm HC-SR04 ở sát mặt đất?
// -> LiDAR gắn cao 26cm nên tia laser bắn VỌT QUA ĐẦU các vật thấp (như chân đế ghế
//    xoay, dây điện, bậc cửa) và bắn XUYÊN QUA KÍNH trong suốt!
//    3 cảm biến siêu âm gắn thấp chỉ cách sàn 2.5cm và dùng sóng âm nên bắt dính cả
//    vật thấp lẫn cửa kính, bổ sung hoàn hảo điểm mù của LiDAR!
// ============================================================================
// Physical mounting geometry (~25 mm height above floor — catches low chair bases/casters):
//   - Center sensor faces straight ahead (0 deg), mounted at +LIDAR_TO_FRONT_MM (160 mm).
//   - Left & Right sensors sit on angled faces (-60 deg / +60 deg), ~110 mm radial offset.
//
// Array index mapping: 0 = Front-Left (-60 deg), 1 = Front-Center (0 deg), 2 = Front-Right (+60 deg)
// (Tiếng Việt) Quy ước chỉ số mảng (index) của 3 cảm biến siêu âm: 0 = Trái, 1 = Giữa, 2 = Phải
#define NUM_ULTRASONIC_SENSORS        3
#define US_LEFT_IDX                   0
#define US_CENTER_IDX                 1
#define US_RIGHT_IDX                  2

// Pin mapping (TRIG, ECHO): Left=(3,2), Center=(18,6), Right=(19,20)
// (Tiếng Việt) Mảng hằng số (const int[]) lưu số chân GPIO nối tới chân phát xung (TRIG) và chân thu tiếng vọng (ECHO):
//   - Cảm biến Trái  (index 0): TRIG = GPIO 3,  ECHO = GPIO 2
//   - Cảm biến Giữa  (index 1): TRIG = GPIO 18, ECHO = GPIO 6
//   - Cảm biến Phải  (index 2): TRIG = GPIO 19, ECHO = GPIO 20
const int TRIG_PINS[NUM_ULTRASONIC_SENSORS] = {3, 18, 19};
const int ECHO_PINS[NUM_ULTRASONIC_SENSORS] = {2, 6, 20};

// Sensor beam angles relative to forward axis (degrees: -Left, 0=Forward, +Right)
// (Tiếng Việt) Góc hướng mặt của 3 siêu âm so với mũi xe: Trái hướng -60°, Giữa hướng 0°, Phải hướng +60°
const float US_ANGLES_DEG[NUM_ULTRASONIC_SENSORS] = {-60.0f, 0.0f, 60.0f};

// Non-blocking round-robin timing & validity bounds (NO pulseIn!)
// (Tiếng Việt) Tham số đo xoay vòng không chặn CPU (tuyệt đối không dùng hàm pulseIn() vì nó làm treo task):
#define ULTRASONIC_TIMEOUT_US         22000UL  // ~377 cm max echo wait | Chờ tối đa 22ms (ứng với sóng âm đi+về ~3.77m); lâu hơn coi như không có vật cản
#define ULTRASONIC_PING_INTERVAL_MS   35UL     // 35 ms between sensors -> ~105 ms full cycle (no crosstalk) | Bắn lần lượt từng cảm biến cách nhau 35ms để tiếng vọng của cảm biến trước tắt hẳn, không bị nhiễu chéo (crosstalk)
#define ULTRASONIC_FRESH_MAX_AGE_MS   250UL    // Reject stale readings older than 250 ms | Số đo siêu âm cũ hơn 250ms sẽ bị bỏ qua
#define MAX_VALID_DISTANCE_CM         350.0f   // Khoảng cách hợp lệ lớn nhất (350 cm = 3.5m)
#define MIN_VALID_DISTANCE_CM         2.0f     // Khoảng cách hợp lệ nhỏ nhất (2 cm, vùng mù của HC-SR04)
#define ULTRASONIC_MEDIAN_WINDOW      3        // Cửa sổ lọc trung vị 3 mẫu liên tiếp: lấy giá trị ở giữa (bỏ giá trị quá lớn/quá nhỏ bất thường do nhiễu)

// Ultrasonic-to-LiDAR frame alignment offsets & fusion cones (mm)
// (Tiếng Việt) Tham số quy đổi khoảng cách từ siêu âm sang hệ tọa độ tâm LiDAR để gộp (Fusion):
// Vì siêu âm gắn ở mép trước (cách tâm LiDAR 160mm) còn LiDAR đo từ tâm xe, nên khi gộp vào
// mảng 72 sector của LiDAR ta phải CỘNG thêm khoảng lệch vị trí lắp đặt (mount offset)!
#define US_FUSION_MIN_MM              20.0f    // Chỉ gộp số đo siêu âm >= 20mm
#define US_FUSION_MAX_MM              1500.0f  // Chỉ tin tưởng gộp số đo siêu âm <= 1.5m (xa hơn chùm siêu âm tỏa rộng quá, kém chính xác)
#define US_CENTER_MOUNT_OFFSET_MM     LIDAR_TO_FRONT_MM  // 160 mm forward from LiDAR center | Bù khoảng cách lắp đặt siêu âm giữa (+160mm)
#define US_SIDE_MOUNT_OFFSET_MM       110.0f             // ~110 mm radial offset for angled side sensors | Bù khoảng cách lắp đặt siêu âm trái/phải (+110mm)
#define US_EMERGENCY_BUMPER_MM        150.0f             // Direct US emergency bypass (< 15 cm from front bumper) | Ngưỡng phanh khẩn cấp TRỰC TIẾP từ siêu âm giữa (< 15cm trước mũi xe -> lùi ngay không cần chờ LiDAR!)
#define US_SIDE_CRIT_BUMPER_MM        140.0f             // Direct US critical side bypass (< 14 cm from side mount) | Ngưỡng quá sát hông TRỰC TIẾP từ siêu âm trái/phải (< 14cm)
// Vùng góc hình nón (cone) mà mỗi siêu âm phủ lên bản đồ 72 sector của LiDAR:
#define US_CENTER_CONE_MIN_DEG       -20.0f              // Center HC-SR04 covers [-20, +20] deg | Siêu âm giữa phủ cung từ -20° đến +20°
#define US_CENTER_CONE_MAX_DEG        20.0f
#define US_LEFT_CONE_MIN_DEG         -80.0f              // Left HC-SR04 (-60 deg) covers [-80, -25] deg | Siêu âm trái phủ cung từ -80° đến -25°
#define US_LEFT_CONE_MAX_DEG         -25.0f
#define US_RIGHT_CONE_MIN_DEG         25.0f              // Right HC-SR04 (+60 deg) covers [+25, +80] deg | Siêu âm phải phủ cung từ +25° đến +80°
#define US_RIGHT_CONE_MAX_DEG         80.0f

// ============================================================================
// 5. VFH-LITE SENSOR FUSION & OBSTACLE AVOIDANCE THRESHOLDS (LIDAR FRAME)
// (Tiếng Việt) 5. CÁC NGƯỠNG AN TOÀN & THAM SỐ THUẬT TOÁN TRÁNH VẬT CẢN VFH-LITE
// ============================================================================
// Giới hạn số ô góc quạt làm phồng tối đa sang mỗi bên (14 ô * 5° = ±70°), tránh 1 vật quá gần làm bịt kín toàn bộ vòng tròn 360°
#define VFH_MAX_INFLATE_SECTORS       14       // Cap angular inflation to +/-70 deg per side

// Desired clearances measured from the FRONT BUMPER / BODY EDGES (mm)
// (Tiếng Việt) Khoảng cách an toàn mong muốn TÍNH TỪ MÉP THÂN XE (dễ hình dung bằng mắt thường khi đo thước):
#define BUMPER_EMERGENCY_MM           140.0f   // < 14 cm from front bumper -> immediate stop & backup | Cách cản trước < 14cm -> KHẨN CẤP: phanh gấp & lùi lại ngay
#define BUMPER_STOP_MM                200.0f   // < 20 cm from front bumper -> danger stop & IMU rotate | Cách cản trước < 20cm -> NGUY HIỂM: dừng xe và tính toán xoay hướng bằng IMU
#define BUMPER_AVOID_MM               800.0f   // < 80 cm from front bumper -> smooth VFH-lite avoidance | Cách cản trước < 80cm -> Bắt đầu lái lách mượt theo thuật toán VFH-lite
#define SIDE_BODY_SAFE_MM             170.0f   // Safe lateral margin outside left/right chassis edge | Khoảng hở an toàn bên hông (17cm từ mép trái/phải) để được phép trượt ngang (strafe)
#define SIDE_BODY_CRITICAL_MM         95.0f    // Critical lateral margin outside left/right chassis edge | Khoảng hở sát hông nguy hiểm (9.5cm) -> đẩy xe né ra xa tường ngay
#define REAR_BODY_SAFE_MM             180.0f   // Safe margin behind rear edge before backing up | Khoảng trống an toàn sau đuôi (18cm) để kiểm tra trước khi lùi xe kẻo đụng phía sau

// Equivalent radial thresholds from LiDAR rotation center (mm)
// (Tiếng Việt) Tự động cộng kích thước từ tâm LiDAR ra mép xe để quy đổi các ngưỡng trên về HỆ TỌA ĐỘ TÂM LIDAR:
#define D_EMERGENCY_MM                (LIDAR_TO_FRONT_MM + BUMPER_EMERGENCY_MM)  // 300 mm (160 + 140)
#define D_STOP_MM                     (LIDAR_TO_FRONT_MM + BUMPER_STOP_MM)       // 360 mm (160 + 200)
#define D_AVOID_MM                    (LIDAR_TO_FRONT_MM + BUMPER_AVOID_MM)      // 960 mm (160 + 800)
#define D_SIDE_LEFT_SAFE_MM           (LIDAR_TO_LEFT_MM  + SIDE_BODY_SAFE_MM)    // 290 mm (120 + 170)
#define D_SIDE_RIGHT_SAFE_MM          (LIDAR_TO_RIGHT_MM + SIDE_BODY_SAFE_MM)    // 260 mm (90  + 170)
#define D_SIDE_LEFT_CRIT_MM           (LIDAR_TO_LEFT_MM  + SIDE_BODY_CRITICAL_MM)// 215 mm (120 + 95)
#define D_SIDE_RIGHT_CRIT_MM          (LIDAR_TO_RIGHT_MM + SIDE_BODY_CRITICAL_MM)// 185 mm (90  + 95)
#define D_REAR_SAFE_MM                (LIDAR_TO_REAR_MM  + REAR_BODY_SAFE_MM)    // 260 mm (80  + 180)
// Độ trễ chống rung ranh giới (Hysteresis = 80mm):
// Ví dụ xe vào vùng né khi < 960mm, nhưng chỉ thoát về chạy thẳng khi trống hẳn > 960 + 80 = 1040mm.
// Mục đích: ngăn xe cứ giật qua giật lại liên tục giữa 2 trạng thái khi đứng ngay mép ngưỡng!
#define CLEAR_HYSTERESIS_MM           80.0f    // Hysteresis margin to avoid rapid zone oscillation

// Legacy cm aliases kept for clarity & compatibility
// (Tiếng Việt) Các tên gọi cũ quy đổi từ mm sang cm (nhân 0.1f) giữ lại để in log rõ ràng & tương thích code cũ
#define CENTER_SLOW_DISTANCE_CM       (D_AVOID_MM * 0.1f)
#define SAFE_FRONT_DISTANCE_CM        (D_STOP_MM * 0.1f)
#define EMERGENCY_STOP_DISTANCE_CM    (D_EMERGENCY_MM * 0.1f)
#define SAFE_SIDE_DISTANCE_CM         (D_SIDE_LEFT_SAFE_MM * 0.1f)
#define CRITICAL_SIDE_DISTANCE_CM     (D_SIDE_LEFT_CRIT_MM * 0.1f)
#define CLEAR_HYSTERESIS_CM           (CLEAR_HYSTERESIS_MM * 0.1f)

// VFH-lite gap-finding & continuous steering parameters
// (Tiếng Việt) Các tham số tìm "thung lũng trống" (khe hở đi qua được) và lái mượt của thuật toán VFH-lite:
#define VFH_FORWARD_FOV_HALF_DEG      120.0f   // Search gaps in forward 240 deg arc [-120, +120] | Nửa góc nhìn tìm đường phía trước (±120° = tổng cung quét 240°)
#define VFH_MIN_GAP_SECTORS           2        // >= 10 deg after asymmetric body inflation | Khe trống tối thiểu phải rộng ít nhất 2 sector (= 10°) SAU KHI đã phồng vật cản mới chui qua
#define VFH_VALLEY_EDGE_MARGIN_DEG    14.0f    // Stay inside wide valleys with safety margin from obstacle edges | Khi gặp khe rất rộng, không ôm sát mép vật cản mà lùi vào trong 14° cho an toàn
#define VFH_STRAIGHT_DEADBAND_DEG     6.0f     // Use IMU heading-hold straight cruise within +/-6 deg | Nếu hướng khe trống chỉ lệch trong ±6° thì bật giữ hướng IMU chạy thẳng luôn cho êm
#define VFH_ROTATE_INPLACE_DEG        72.0f    // If best forward gap is steeper than 72 deg, rotate in place | Nếu khe trống duy nhất nằm ngoặt quá gắt (> 72° sang hông) thì dừng lại xoay tại chỗ thay vì cố cua rộng
#define VFH_STEER_OMEGA_KP            1.20f    // Proportional yaw rate (PWM per degree of gap angle) | Hệ số tỷ lệ xoay lái mượt: góc khe càng lệch lớn thì tốc độ quay omega càng mạnh
#define VFH_STEER_MAX_OMEGA_PWM       74       // Max continuous turning PWM while avoiding | Giới hạn tốc độ quay tối đa khi vừa chạy vừa bẻ lái
#define VFH_STEER_MIN_OMEGA_PWM       34       // Minimum effective omega PWM to overcome Mecanum friction | Tốc độ quay tối thiểu khi bẻ lái để thắng ma sát bánh Mecanum
#define VFH_STRAFE_MAX_PWM            78       // Max lateral strafe PWM during smooth avoidance | Tốc độ trượt ngang tối đa khi kết hợp trượt ngang + bẻ lái

// Mecanum PWM speed presets (gentle indoor autonomous driving)
// (Tiếng Việt) Các mức tốc độ PWM (0..255) cài sẵn cho xe chạy trong nhà nhẹ nhàng, an toàn:
#define NAV_CRUISE_PWM                74       // Normal straight cruise speed | Tốc độ chạy thẳng bình thường khi đường trống
#define NAV_SLOW_PWM                  54       // Cautious speed when weaving around thin obstacles | Tốc độ chạy chậm cẩn thận khi đang lách qua vật cản mảnh/hẹp
#define NAV_STRAFE_PWM                80       // Pure lateral strafe PWM | Tốc độ trượt ngang thuần (cần cao hơn chạy thẳng 1 chút vì lực cản con lăn ngang lớn)
#define NAV_ROTATE_PWM                78       // Closed-loop IMU rotation max PWM (> ROTATE_MIN_PWM=55) | Tốc độ tối đa khi gửi lệnh xoay IMU sang Uno (phải lớn hơn mức tối thiểu 55 của Uno)
#define NAV_REVERSE_PWM               68       // Controlled backup PWM | Tốc độ lùi xe khi thoát nguy hiểm hoặc ngõ cụt

// Closed-loop fallback turn angles (degrees)
// (Tiếng Việt) Các góc xoay mặc định (độ) khi cần quay hướng tại chỗ bằng IMU:
#define NAV_TURN_SMALL_DEG            45.0f    // Góc xoay nhỏ (45°) khi né vật cản nhẹ
#define NAV_TURN_MEDIUM_DEG           65.0f    // Góc xoay trung bình (65°) khi trước mặt bị chắn nhưng 1 bên trống
#define NAV_TURN_UTURN_DEG            160.0f   // Góc quay đầu gần như 180° (160°) khi chui vào ngõ cụt

// Timing constants (ms)
// (Tiếng Việt) Các hằng số thời gian (mili-giây) điều khiển nhịp chuyển trạng thái trong NavigationLogic:
#define NAV_DRIVER_WAIT_TIMEOUT_MS    4000UL   // Max wait for Uno boot/IMU calibration banner | Chờ tối đa 4 giây cho Arduino Uno khởi động & hiệu chuẩn Gyro xong
#define NAV_SETTLE_PAUSE_MS           120UL    // Short brake settle before committing rotation | Dừng phanh 120ms cho xe hết trớn trước khi bắt đầu xoay IMU (giúp góc xoay chính xác hơn)
#define NAV_EMERGENCY_BACKUP_MS       450UL    // Backup duration on emergency proximity | Thời gian lùi khẩn cấp (0.45 giây) khi vật cản sát cản trước
#define NAV_DEADEND_BACKUP_MS         650UL    // Backup duration when boxed in | Thời gian lùi sâu hơn (0.65 giây) khi bị kẹt trong ngõ cụt để lấy khoảng trống quay đầu
#define NAV_ROTATE_WAIT_TIMEOUT_MS    5000UL   // Fallback timeout if DONE,R is missed | Chờ tối đa 5 giây cho phản hồi xoay xong "DONE,R" từ Uno (phòng khi gói tin bị nhiễu rớt mất)
#define NAV_TURN_MEMORY_MS            2500UL   // Anti-oscillation turn memory | Nhớ hướng rẽ gần nhất trong 2.5 giây để tránh bị kẹt kiểu "rẽ trái -> gặp tường -> rẽ phải -> gặp lại tường cũ" lặp vô hạn
#define NAV_MAX_CONSECUTIVE_TURNS     3        // Escalate to dead-end escape after 3 turns | Nếu phải xoay tại chỗ 3 lần liên tiếp mà chưa chạy thẳng được -> kết luận bị kẹt ngõ cụt và kích hoạt chế độ quay đầu thoát hiểm
#define NAV_CMD_KEEPALIVE_MS          100UL    // Keep Uno watchdog fed (Uno timeout = 600 ms) | Gửi nhắc lại lệnh vận tốc mỗi 100ms để nuôi bộ đếm watchdog 600ms bên Arduino Uno không bị hiểu nhầm là mất kết nối

// ============================================================================
// 6. FREERTOS TASK CONFIGURATION (ESP32-C6 SINGLE-CORE: xTaskCreate ONLY!)
// (Tiếng Việt) 6. CẤU HÌNH ĐA LUỒNG FREERTOS TRÊN ESP32-C6 (CHỈ DÙNG xTaskCreate)
// FreeRTOS giống như hệ điều hành mini chia nhỏ thời gian CPU đơn nhân cho 3 công việc
// (task) chạy xen kẽ nhau theo độ ưu tiên (số lớn hơn = được ưu tiên chạy trước):
// ============================================================================
#define TASK_PRIO_LIDAR               4        // Highest: drain 460800 bps UART0 continuously | Ưu tiên CAO NHẤT (4): luôn hút dữ liệu LiDAR 460800 bps kịp thời để không tràn bộ đệm
#define TASK_PRIO_CONTROL             2        // Medium: 100 Hz ultrasonic ISR poll + VFH-lite + Uno link | Ưu tiên TRUNG BÌNH (2): chạy vòng điều khiển 100 Hz (siêu âm + tính toán tránh vật cản + gửi lệnh Uno)
#define TASK_PRIO_TELEMETRY           1        // Lowest: 10 Hz USB-CDC telemetry + command keys | Ưu tiên THẤP NHẤT (1): in chữ ra màn hình PC 10 Hz & đọc phím bấm (chậm chút không ảnh hưởng an toàn xe)

// Dung lượng bộ nhớ ngăn xếp (Stack, đơn vị byte) cấp riêng cho mỗi task để lưu biến cục bộ và lời gọi hàm
#define TASK_STACK_LIDAR              4096
#define TASK_STACK_CONTROL            4096
#define TASK_STACK_TELEMETRY          4096

// Chu kỳ chạy định kỳ của từng task (mili-giây):
#define CONTROL_TASK_PERIOD_MS        10UL     // 100 Hz control & ultrasonic poll tick | 10ms = chạy đúng 100 lần/giây
#define TELEMETRY_TASK_PERIOD_MS      100UL    // 10 Hz USB telemetry print rate | 100ms = in báo cáo & kiểm tra phím bấm 10 lần/giây

// Kết thúc khối Include Guard #ifndef ESP32_PIN_CONFIG_H
#endif // ESP32_PIN_CONFIG_H
