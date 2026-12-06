/**
 * 文件：mecanumCar_v2.cpp
 * 功能：mecanum car v2控制源文件
 * 适用于raspberry pi pico
 * 作者：邓飞
 * 时间：2022.7.4
 */

/*
 * ============================================================================
 * GIỚI THIỆU TỔNG QUAN FILE: MecanumCar_v2.cpp
 * ============================================================================
 * 1. Vai trò trong dự án Xe Tự Hành (Autonomous Robot Car):
 *    - Đây là file mã nguồn (.cpp) cài đặt toàn bộ các hàm điều khiển động cơ,
 *      đèn LED và giao tiếp I2C phần mềm đã khai báo trong MecanumCar_v2.h.
 *    - Trên bo mạch mở rộng (Motor Driver Shield) có sẵn vi điều khiển phụ STC8
 *      mang địa chỉ I2C 7-bit là `0x30`. Thay vì Arduino Uno phải tự phát 8 kênh
 *      PWM cho 4 động cơ (Arduino Uno chỉ có 6 chân PWM phần cứng!), Arduino chỉ
 *      cần gửi lệnh qua 2 dây SDA/SCL (chân D3/D5) xuống chip STC8 để STC8 tự xuất
 *      8 kênh PWM ra 4 mạch cầu H và bật/tắt 2 đèn LED.
 *
 * 2. Kiến trúc 3 tầng gọn gàng bên trong file này:
 *    - Tầng 1 (Hành vi xe Mecanum): Init, Stop, Advance, Back, Turn_Left/Right,
 *      L_Move/R_Move (đi ngang), LU/LD/RU/RD_Move (đi chéo), drift_left/right.
 *    - Tầng 2 (Điều khiển từng động cơ & LED): Motor_Upper_L/R, Motor_Lower_L/R,
 *      right_led, left_led, digitalWrite_P55/P54, PWM_OUT.
 *    - Tầng 3 (Giao thức I2C phần mềm / Bit-Banging): Writebyte, IIC_Start,
 *      IIC_Stop, IIC_SendACK, IIC_RecvACK, IIC_SendByte, IIC_RecvByte.
 * ============================================================================
 */

// Nạp file header chứa khai báo class `mecanumCar` và 4 biến `extern` tốc độ.
#include "MecanumCar_v2.h"
// Nạp thư viện lõi Arduino (cho pinMode, digitalWrite, digitalRead, delay, delayMicroseconds...).
#include "Arduino.h"

// Định nghĩa và cấp phát bộ nhớ thực sự cho 4 biến toàn cục đã khai báo `extern` trong MecanumCar_v2.h.
// Giá trị khởi tạo mặc định là 80 (trong thang PWM 0..255, tương đương ~31% công suất động cơ).
// Tốc độ mặc định của bánh Trước-Trái (Upper Left).
uint8_t speed_Upper_L = 80;
// Tốc độ mặc định của bánh Sau-Trái (Lower Left).
uint8_t speed_Lower_L = 80;
// Tốc độ mặc định của bánh Trước-Phải (Upper Right).
uint8_t speed_Upper_R = 80;
// Tốc độ mặc định của bánh Sau-Phải (Lower Right).
uint8_t speed_Lower_R = 80;

/*
 * Hàm khởi tạo (Constructor) `mecanumCar::mecanumCar(int _sda, int _scl)`:
 * - Tại sao cần? Tự động chạy khi khai báo đối tượng (vd: `mecanumCar car(3, 5);`) để lưu lại
 *   2 chân GPIO được chọn làm đường SDA và SCL, đồng thời cấu hình chúng thành chân ngõ ra số.
 * - Lưu ý cú pháp C++: Toán tử hai dấu hai chấm `::` (Scope Resolution Operator - toán tử phân
 *   giải phạm vi) báo cho trình biên dịch biết hàm này thuộc về lớp `mecanumCar`.
 */
mecanumCar::mecanumCar(int _sda, int _scl)
{
  // Lưu số chân SDA truyền vào (`_sda`, vd: D3) vào biến thành viên `private` `SDA` của đối tượng.
  SDA = _sda;
  // Lưu số chân SCL truyền vào (`_scl`, vd: D5) vào biến thành viên `private` `SCL` của đối tượng.
  SCL = _scl;
  // Thiết lập chân SDA ở chế độ ngõ ra (OUTPUT) để Arduino chủ động điều khiển mức điện áp HIGH/LOW.
  pinMode(SDA, OUTPUT); //SDA总线为输出模式
  // Thiết lập chân SCL ở chế độ ngõ ra (OUTPUT) để Arduino chủ động tạo xung nhịp đồng hồ I2C.
  pinMode(SCL, OUTPUT); //SCL总线为输出模式
}

/* mecanumCar初始化函数
 */
/*
 * Hàm `mecanumCar::Init()`:
 * - Tại sao cần? Khi mới bật công tắc nguồn xe, chip phụ STC8 trên shield cần một chút thời gian
 *   để khởi động nội bộ. Hàm này chờ cho STC8 sẵn sàng rồi đưa đèn LED và 4 động cơ về trạng thái
 *   an toàn (tắt hết, đứng yên).
 */
void mecanumCar::Init() {
  // Tạm dừng chương trình 1000 mili-giây (1 giây) chờ chip phụ STC8 khởi động ổn định sau khi cấp nguồn.
  delay(1000);
  // Tắt đèn LED bên phải (0 = false = TẮT).
  right_led(0);
  // Tắt đèn LED bên trái (0 = false = TẮT).
  left_led(0);
  // Gửi lệnh dừng cả 4 động cơ để chắc chắn xe không tự chạy ngoài ý muốn lúc khởi động.
  Stop();
}


/*
 * Hàm `mecanumCar::Stop()`:
 * - Tại sao cần? Ngắt điện (PWM = 0) toàn bộ 4 bánh xe để xe dừng lại.
 * - Cách hoạt động: Gọi 4 hàm điều khiển động cơ riêng lẻ với tham số tốc độ = 0.
 */
void mecanumCar::Stop() {
  // Dừng bánh Trước-Trái (chiều 0, tốc độ PWM = 0).
  Motor_Upper_L(0, 0);
  // Dừng bánh Sau-Trái (chiều 0, tốc độ PWM = 0).
  Motor_Lower_L(0, 0);
  // Dừng bánh Trước-Phải (chiều 0, tốc độ PWM = 0).
  Motor_Upper_R(0, 0);
  // Dừng bánh Sau-Phải (chiều 0, tốc độ PWM = 0).
  Motor_Lower_R(0, 0);
}


/*
 * Hàm `mecanumCar::Advance()`:
 * - Tại sao cần? Cho xe chạy thẳng về phía trước.
 * - Nguyên lý bánh Mecanum: Khi cả 4 bánh cùng quay TIẾN (chiều = 1), các thành phần lực đẩy ngang
 *   do con lăn nghiêng 45° của bên trái và bên phải triệt tiêu lẫn nhau, chỉ còn lại hợp lực đẩy thẳng tới trước.
 */
void mecanumCar::Advance()
{
  // Bánh Trước-Trái quay TIẾN (1) với tốc độ `speed_Upper_L`.
  Motor_Upper_L(1, speed_Upper_L);
  // Bánh Sau-Trái quay TIẾN (1) với tốc độ `speed_Lower_L`.
  Motor_Lower_L(1, speed_Lower_L);
  // Bánh Trước-Phải quay TIẾN (1) với tốc độ `speed_Upper_R`.
  Motor_Upper_R(1, speed_Upper_R);
  // Bánh Sau-Phải quay TIẾN (1) với tốc độ `speed_Lower_R`.
  Motor_Lower_R(1, speed_Lower_R);
}


/*
 * Hàm `mecanumCar::Back()`:
 * - Tại sao cần? Cho xe chạy lùi thẳng về phía sau.
 * - Nguyên lý: Cả 4 bánh cùng quay LÙI (chiều = 0), lực ngang tự triệt tiêu, hợp lực đẩy thẳng ra sau.
 */
void mecanumCar::Back()
{
  // Bánh Trước-Trái quay LÙI (0) với tốc độ `speed_Upper_L`.
  Motor_Upper_L(0, speed_Upper_L);
  // Bánh Sau-Trái quay LÙI (0) với tốc độ `speed_Lower_L`.
  Motor_Lower_L(0, speed_Lower_L);
  // Bánh Trước-Phải quay LÙI (0) với tốc độ `speed_Upper_R`.
  Motor_Upper_R(0, speed_Upper_R);
  // Bánh Sau-Phải quay LÙI (0) với tốc độ `speed_Lower_R`.
  Motor_Lower_R(0, speed_Lower_R);
}


/*
 * Hàm `mecanumCar::Turn_Left()`:
 * - Tại sao cần? Xoay xe tại chỗ sang TRÁI (ngược chiều kim đồng hồ - CCW).
 * - Nguyên lý (Tank Turn): 2 bánh bên TRÁI quay LÙI (0), 2 bánh bên PHẢI quay TIẾN (1) -> tạo ngẫu lực
 *   làm thân xe xoay tròn quanh tâm sang trái mà không bị dịch chuyển vị trí.
 */
void mecanumCar::Turn_Left()
{
  // Bánh Trước-Trái quay LÙI (0).
  Motor_Upper_L(0, speed_Upper_L);
  // Bánh Sau-Trái quay LÙI (0).
  Motor_Lower_L(0, speed_Lower_L);
  // Bánh Trước-Phải quay TIẾN (1).
  Motor_Upper_R(1, speed_Upper_R);
  // Bánh Sau-Phải quay TIẾN (1).
  Motor_Lower_R(1, speed_Lower_R);
}


/*
 * Hàm `mecanumCar::Turn_Right()`:
 * - Tại sao cần? Xoay xe tại chỗ sang PHẢI (cùng chiều kim đồng hồ - CW).
 * - Nguyên lý: 2 bánh bên TRÁI quay TIẾN (1), 2 bánh bên PHẢI quay LÙI (0) -> xoay tròn tại chỗ sang phải.
 */
void mecanumCar::Turn_Right()
{
  // Bánh Trước-Trái quay TIẾN (1).
  Motor_Upper_L(1, speed_Upper_L);
  // Bánh Sau-Trái quay TIẾN (1).
  Motor_Lower_L(1, speed_Lower_L);
  // Bánh Trước-Phải quay LÙI (0).
  Motor_Upper_R(0, speed_Upper_R);
  // Bánh Sau-Phải quay LÙI (0).
  Motor_Lower_R(0, speed_Lower_R);
}



/*
 * Hàm `mecanumCar::L_Move()`:
 * - Tại sao cần? Cho xe đi ngang tịnh tiến sang TRÁI (Strafe Left) mà đầu xe vẫn giữ nguyên hướng thẳng!
 * - Nguyên lý bánh Mecanum (bố trí con lăn hình chữ X nhìn từ trên xuống):
 *   + Cặp chéo (Trước-Trái + Sau-Phải) quay LÙI (0), cặp chéo (Sau-Trái + Trước-Phải) quay TIẾN (1).
 *   + Các thành phần lực tiến/lùi bị triệt tiêu hoàn toàn, còn toàn bộ lực ngang từ 4 con lăn 45°
 *     cộng dồn lại đẩy cả thân xe trượt ngang sang TRÁI.
 */
void mecanumCar::L_Move()
{
  // Bánh Trước-Trái quay LÙI (0).
  Motor_Upper_L(0, speed_Upper_L);
  // Bánh Sau-Trái quay TIẾN (1).
  Motor_Lower_L(1, speed_Lower_L);
  // Bánh Trước-Phải quay TIẾN (1).
  Motor_Upper_R(1, speed_Upper_R);
  // Bánh Sau-Phải quay LÙI (0).
  Motor_Lower_R(0, speed_Lower_R);
}


/*
 * Hàm `mecanumCar::R_Move()`:
 * - Tại sao cần? Cho xe đi ngang tịnh tiến sang PHẢI (Strafe Right) mà không xoay đầu xe.
 * - Nguyên lý: Ngược lại hoàn toàn với `L_Move()` — cặp (Trước-Trái + Sau-Phải) quay TIẾN (1),
 *   cặp (Sau-Trái + Trước-Phải) quay LÙI (0) để hợp lực đẩy ngang sang PHẢI.
 */
void mecanumCar::R_Move()
{
  // Bánh Trước-Trái quay TIẾN (1).
  Motor_Upper_L(1, speed_Upper_L);
  // Bánh Sau-Trái quay LÙI (0).
  Motor_Lower_L(0, speed_Lower_L);
  // Bánh Trước-Phải quay LÙI (0).
  Motor_Upper_R(0, speed_Upper_R);
  // Bánh Sau-Phải quay TIẾN (1).
  Motor_Lower_R(1, speed_Lower_R);
}


/*
 * Hàm `mecanumCar::LU_Move()`:
 * - Tại sao cần? Cho xe đi chéo 45° về phía LÊN-TRÁI (Left-Up).
 * - Nguyên lý Mecanum: Dừng 2 bánh cặp chéo (Trước-Trái, Sau-Phải), chỉ quay TIẾN cặp chéo
 *   (Sau-Trái, Trước-Phải) vì con lăn của 2 bánh này đẩy lực đúng hướng chéo 45° lên-trái.
 */
void mecanumCar::LU_Move()
{
  // Dừng bánh Trước-Trái (PWM = 0).
  Motor_Upper_L(0, 0);
  // Bánh Sau-Trái quay TIẾN (1).
  Motor_Lower_L(1, speed_Lower_L);
  // Bánh Trước-Phải quay TIẾN (1).
  Motor_Upper_R(1, speed_Upper_R);
  // Dừng bánh Sau-Phải (PWM = 0).
  Motor_Lower_R(0, 0);
}


/*
 * Hàm `mecanumCar::LD_Move()`:
 * - Tại sao cần? Cho xe đi chéo 45° về phía XUỐNG-TRÁI (Left-Down).
 * - Nguyên lý: Dừng cặp (Sau-Trái, Trước-Phải), chỉ quay LÙI cặp (Trước-Trái, Sau-Phải).
 */
void mecanumCar::LD_Move()
{
  // Bánh Trước-Trái quay LÙI (0).
  Motor_Upper_L(0, speed_Upper_L);
  // Dừng bánh Sau-Trái (PWM = 0).
  Motor_Lower_L(0, 0);
  // Dừng bánh Trước-Phải (PWM = 0).
  Motor_Upper_R(0, 0);
  // Bánh Sau-Phải quay LÙI (0).
  Motor_Lower_R(0, speed_Lower_R);
}




/*
 * Hàm `mecanumCar::RU_Move()`:
 * - Tại sao cần? Cho xe đi chéo 45° về phía LÊN-PHẢI (Right-Up).
 * - Nguyên lý: Dừng cặp (Sau-Trái, Trước-Phải), chỉ quay TIẾN cặp (Trước-Trái, Sau-Phải).
 */
void mecanumCar::RU_Move()
{
  // Bánh Trước-Trái quay TIẾN (1).
  Motor_Upper_L(1, speed_Upper_L);
  // Dừng bánh Sau-Trái (PWM = 0).
  Motor_Lower_L(0, 0);
  // Dừng bánh Trước-Phải (PWM = 0).
  Motor_Upper_R(0, 0);
  // Bánh Sau-Phải quay TIẾN (1).
  Motor_Lower_R(1, speed_Lower_R);
}


/*
 * Hàm `mecanumCar::RD_Move()`:
 * - Tại sao cần? Cho xe đi chéo 45° về phía XUỐNG-PHẢI (Right-Down).
 * - Nguyên lý: Dừng cặp (Trước-Trái, Sau-Phải), chỉ quay LÙI cặp (Sau-Trái, Trước-Phải).
 */
void mecanumCar::RD_Move()
{
  // Dừng bánh Trước-Trái (PWM = 0).
  Motor_Upper_L(0, 0);
  // Bánh Sau-Trái quay LÙI (0).
  Motor_Lower_L(0, speed_Lower_L);
  // Bánh Trước-Phải quay LÙI (0).
  Motor_Upper_R(0, speed_Upper_R);
  // Dừng bánh Sau-Phải (PWM = 0).
  Motor_Lower_R(0, 0);
}



/*
 * Hàm `mecanumCar::drift_left()`:
 * - Tại sao cần? Tạo động tác văng đuôi (drift) sang phải làm đầu xe hướng sang TRÁI.
 * - Nguyên lý: Giữ 2 bánh TRƯỚC đứng yên làm trụ xoay, bánh Sau-Trái quay LÙI (0) và bánh
 *   Sau-Phải quay TIẾN (1) khiến phần đuôi xe trượt ngang quanh cầu trước.
 */
void mecanumCar::drift_left()
{
  // Giữ yên bánh Trước-Trái (PWM = 0).
  Motor_Upper_L(0, 0);
  // Bánh Sau-Trái quay LÙI (0).
  Motor_Lower_L(0, speed_Lower_L);
  // Giữ yên bánh Trước-Phải (PWM = 0).
  Motor_Upper_R(0, 0);
  // Bánh Sau-Phải quay TIẾN (1).
  Motor_Lower_R(1, speed_Lower_R);
}


/*
 * Hàm `mecanumCar::drift_right()`:
 * - Tại sao cần? Tạo động tác văng đuôi (drift) ngược lại với `drift_left()`.
 * - Nguyên lý: Giữ 2 bánh TRƯỚC đứng yên làm trụ xoay, bánh Sau-Trái quay TIẾN (1) và bánh
 *   Sau-Phải quay LÙI (0).
 */
void mecanumCar::drift_right()
{
  // Giữ yên bánh Trước-Trái (PWM = 0).
  Motor_Upper_L(0, 0);
  // Bánh Sau-Trái quay TIẾN (1).
  Motor_Lower_L(1, speed_Lower_L);
  // Giữ yên bánh Trước-Phải (PWM = 0).
  Motor_Upper_R(0, 0);
  // Bánh Sau-Phải quay LÙI (0).
  Motor_Lower_R(0, speed_Lower_R);
}




/*
 * ============================================================================
 * TẦNG 2: ĐIỀU KHIỂN TỪNG ĐỘNG CƠ DC QUA MẠCH CẦU H (H-BRIDGE 2 KÊNH PWM)
 * ============================================================================
 * Nguyên lý chung cho cả 4 hàm `Motor_*` bên dưới:
 * - Mỗi động cơ DC nối với 2 đầu ra PWM của chip phụ STC8 (tổng cộng 4 động cơ x 2 = 8 kênh PWM từ 1 đến 8):
 *     + Trước-Phải (Upper_R): kênh 1 & 2
 *     + Trước-Trái (Upper_L): kênh 3 & 4
 *     + Sau-Phải   (Lower_R): kênh 5 & 6
 *     + Sau-Trái   (Lower_L): kênh 7 & 8
 * - Muốn động cơ quay CHIỀU THUẬN (`state == true` / 1): đặt kênh đầu = 0 (kéo xuống GND),
 *   xuất xung PWM bằng tốc độ mong muốn vào kênh thứ hai -> dòng điện chạy theo một chiều.
 * - Muốn động cơ quay CHIỀU NGHỊCH (`state == false` / 0): đảo ngược lại — xuất PWM vào kênh đầu,
 *   đặt kênh thứ hai = 0 -> dòng điện chạy ngược lại làm động cơ đảo chiều quay!
 * - Khi tốc độ = 0: cả 2 kênh đều = 0 -> động cơ dừng.
 */

/*
 * Hàm `mecanumCar::Motor_Upper_L(bool stateL, int left1)`:
 * - Điều khiển động cơ Trước-Trái (kênh PWM 3 và 4 trên chip STC8).
 */
void mecanumCar::Motor_Upper_L(bool stateL, int left1)
{
  // Kiểm tra điều kiện chiều quay: nếu `stateL` là `true` (khác 0 -> quay tiến):
  if (stateL) {
    // Kênh PWM 3 xuất mức 0 (0V).
    PWM_OUT(3, 0);
    // Kênh PWM 4 xuất độ rộng xung bằng `left1` (0..255) -> bánh quay tiến.
    PWM_OUT(4, left1);
  // Ngược lại (`else`), khi `stateL` là `false` (0 -> quay lùi):
  } else {
    // Kênh PWM 3 xuất độ rộng xung bằng `left1` (0..255) -> đảo cực điện áp, bánh quay lùi.
    PWM_OUT(3, left1);
    // Kênh PWM 4 xuất mức 0 (0V).
    PWM_OUT(4, 0);
  }
}



/*
 * Hàm `mecanumCar::Motor_Lower_L(bool stateL, int left1)`:
 * - Điều khiển động cơ Sau-Trái (kênh PWM 7 và 8 trên chip STC8).
 */
void mecanumCar::Motor_Lower_L(bool stateL, int left1)
{
  // Nếu `stateL == true` (quay tiến):
  if (stateL) {
    // Đặt kênh 7 = 0.
    PWM_OUT(7, 0);
    // Xuất tốc độ `left1` lên kênh 8.
    PWM_OUT(8, left1);
  // Ngược lại (quay lùi):
  } else {
    // Xuất tốc độ `left1` lên kênh 7.
    PWM_OUT(7, left1);
    // Đặt kênh 8 = 0.
    PWM_OUT(8, 0);
  }
}



/*
 * Hàm `mecanumCar::Motor_Upper_R(bool stateR, int right1)`:
 * - Điều khiển động cơ Trước-Phải (kênh PWM 1 và 2 trên chip STC8).
 */
void mecanumCar::Motor_Upper_R(bool stateR, int right1)
{
  // Nếu `stateR == true` (quay tiến):
  if (stateR) {
    // Đặt kênh 1 = 0.
    PWM_OUT(1, 0);
    // Xuất tốc độ `right1` lên kênh 2.
    PWM_OUT(2, right1);
  // Ngược lại (quay lùi):
  } else {
    // Xuất tốc độ `right1` lên kênh 1.
    PWM_OUT(1, right1);
    // Đặt kênh 2 = 0.
    PWM_OUT(2, 0);
  }
}


/*
 * Hàm `mecanumCar::Motor_Lower_R(bool stateR, int right1)`:
 * - Điều khiển động cơ Sau-Phải (kênh PWM 5 và 6 trên chip STC8).
 */
void mecanumCar::Motor_Lower_R(bool stateR, int right1)
{
  // Nếu `stateR == true` (quay tiến):
  if (stateR) {
    // Đặt kênh 5 = 0.
    PWM_OUT(5, 0);
    // Xuất tốc độ `right1` lên kênh 6.
    PWM_OUT(6, right1);
  // Ngược lại (quay lùi):
  } else {
    // Xuất tốc độ `right1` lên kênh 5.
    PWM_OUT(5, right1);
    // Đặt kênh 6 = 0.
    PWM_OUT(6, 0);
  }
}


/*
 * Hàm `mecanumCar::right_led(bool onoff)`:
 * - Hàm bao bọc (wrapper) có tên dễ hiểu để bật/tắt đèn LED bên phải (`true`/1 = sáng, `false`/0 = tắt).
 * - Phần cứng nối đèn LED phải vào chân P5.5 của chip phụ STC8.
 */
void mecanumCar::right_led(bool onoff)
{
  // Chuyển tiếp giá trị bật/tắt sang chân P5.5 của STC8.
  digitalWrite_P55(onoff);
}


/*
 * Hàm `mecanumCar::left_led(bool onoff)`:
 * - Hàm bao bọc bật/tắt đèn LED bên trái (`true`/1 = sáng, `false`/0 = tắt).
 * - Phần cứng nối đèn LED trái vào chân P5.4 của chip phụ STC8.
 */
void mecanumCar::left_led(bool onoff)
{
  // Chuyển tiếp giá trị bật/tắt sang chân P5.4 của STC8.
  digitalWrite_P54(onoff);
}



/**
  设置P55的数字信号输出
  val为写入的数字信号，1则输出高，0则输出低
**/
/*
 * Hàm `mecanumCar::digitalWrite_P55(bool val)`:
 * - Ghi mức logic (1 = HIGH, 0 = LOW) ra chân P5.5 của chip STC8.
 * - Ký hiệu `0x0A` là số hệ thập lục phân (Hexadecimal), tương đương số `10` trong hệ thập phân —
 *   đây là địa chỉ thanh ghi điều khiển chân P5.5 được firmware nạp sẵn trong chip STC8 quy định.
 */
void mecanumCar::digitalWrite_P55(bool val)
{
  // Gửi 1 byte qua I2C: ghi giá trị `val` (0 hoặc 1) vào thanh ghi `0x0A` của chip STC8.
  Writebyte(0x0A, val);
}


/**
  设置P54的数字信号输出
  val为写入的数字信号，1则输出高，0则输出低
**/
/*
 * Hàm `mecanumCar::digitalWrite_P54(bool val)`:
 * - Ghi mức logic (1 = HIGH, 0 = LOW) ra chân P5.4 của chip STC8 (thanh ghi địa chỉ `0x09` = 9).
 */
void mecanumCar::digitalWrite_P54(bool val)
{
  // Gửi 1 byte qua I2C: ghi giá trị `val` (0 hoặc 1) vào thanh ghi `0x09` của chip STC8.
  Writebyte(0x09, val);
}


/**
  PWM输出函数
  ch为PWM输出通道 1~8，val为写入的pwm值0~255
**/
/*
 * Hàm `mecanumCar::PWM_OUT(uint8_t ch, uint8_t pwm)`:
 * - Xuất giá trị xung PWM `pwm` (0..255) ra kênh `ch` (1..8) trên chip STC8.
 * - Firmware của chip STC8 ánh xạ trực tiếp địa chỉ thanh ghi 0x01..0x08 tương ứng với 8 kênh PWM 1..8.
 */
void mecanumCar::PWM_OUT(uint8_t ch, uint8_t pwm) 
{
  // Gọi `Writebyte` ghi giá trị độ rộng xung `pwm` vào thanh ghi số `ch` của chip STC8.
  Writebyte(ch, pwm);
}

/*
 * ============================================================================
 * TẦNG 3: GIAO THỨC I2C PHẦN MỀM (SOFTWARE I2C / BIT-BANGING)
 * ============================================================================
 * Tại sao gọi là "bit-banging"?
 * - Thay vì dùng mạch phần cứng I2C có sẵn (đã nhường cho IMU trên chân A4/A5),
 *   Arduino tự dùng code `digitalWrite` bật/tắt 2 chân số thường (D3 = SDA, D5 = SCL)
 *   và canh thời gian bằng `delayMicroseconds(1)` để mô phỏng chính xác từng bit xung
 *   điện theo chuẩn giao thức I2C!
 */

/****指定地址写入1个字节数据  dat数据 addr寄存器地址*****/
/*
 * Hàm `mecanumCar::Writebyte(uint8_t addr, uint8_t dat)`:
 * - Tại sao cần? Thực hiện trọn vẹn một khung truyền ghi (I2C Write Transaction) theo chuẩn I2C
 *   để nạp 1 byte dữ liệu `dat` vào thanh ghi `addr` bên trong chip phụ STC8 (địa chỉ 7-bit: 0x30).
 * - Trình tự chuẩn 1 khung ghi I2C:
 *   [START] -> [Địa chỉ Slave 7-bit + bit Write(0)] -> [ACK] -> [Địa chỉ thanh ghi] -> [ACK] -> [Dữ liệu] -> [ACK] -> [STOP]
 */
void mecanumCar::Writebyte(uint8_t addr, uint8_t dat) 
{
  // Bước 1: Phát tín hiệu START báo hiệu bắt đầu một phiên giao tiếp I2C.
  IIC_Start();
  // Bước 2: Gửi byte địa chỉ chip STC8 kèm bit GHI (Write = 0):
  // - Chip STC8 có địa chỉ I2C 7-bit là `0x30` (nhị phân 7-bit: 0110000).
  // - Toán tử dịch bit sang trái `<< 1` đẩy 7 bit địa chỉ lên vị trí bit 7..1 và tự điền số `0`
  //   vào vị trí bit thấp nhất (bit 0 = bit R/W; 0 là GHI, 1 là ĐỌC).
  // - Kết quả: `0x30 << 1` = `0x60` (nhị phân 8-bit: 01100000).
  IIC_SendByte(0x30<<1);
  // Bước 3: Đọc xung phản hồi ACK từ chip STC8 xác nhận đã nghe đúng địa chỉ 0x30.
  IIC_RecvACK();
  // Bước 4: Gửi 1 byte địa chỉ thanh ghi nội bộ `addr` (1..8 cho PWM, 0x09/0x0A cho LED).
  IIC_SendByte(addr);
  // Bước 5: Đọc xung ACK xác nhận STC8 đã nhận địa chỉ thanh ghi.
  IIC_RecvACK();
  // Bước 6: Gửi 1 byte giá trị dữ liệu `dat` (mức PWM 0..255 hoặc trạng thái LED 0/1).
  IIC_SendByte(dat);
  // Bước 7: Đọc xung ACK xác nhận STC8 đã nhận dữ liệu thành công.
  IIC_RecvACK();
  // Bước 8: Phát tín hiệu STOP kết thúc phiên giao tiếp và giải phóng bus I2C.
  IIC_Stop();
}

/***I2C起始信号***/
/*
 * Hàm `mecanumCar::IIC_Start()`:
 * - Tạo điều kiện BẮT ĐẦU (START condition) chuẩn I2C:
 *   Định nghĩa chuẩn I2C: Khi đường xung nhịp `SCL` đang ở mức CAO (HIGH), đường dữ liệu `SDA`
 *   chuyển đột ngột từ CAO (HIGH) xuống THẤP (LOW) -> tất cả chip Slave trên bus biết khung truyền bắt đầu.
 * - `delayMicroseconds(1)`: tạm dừng 1 micro giây (1 phần triệu giây) để mức điện áp trên dây kịp ổn định.
 */
void mecanumCar::IIC_Start() {
  // Đưa đường dữ liệu SDA lên mức CAO (HIGH = 5V trên Arduino Uno) trước.
  digitalWrite(SDA, HIGH);
  // Chờ 1 us để tín hiệu SDA ổn định.
  delayMicroseconds(1);
  // Đưa đường xung nhịp SCL lên mức CAO (HIGH) — trạng thái rảnh (IDLE) của bus I2C.
  digitalWrite(SCL, HIGH); //拉高时钟线
  // Chờ 1 us (ghi chú tiếng Trung viết 2us từ bản cũ, code thực tế trễ 1us).
  delayMicroseconds(1);  //延时2us
  // Kéo SDA từ HIGH xuống LOW trong khi SCL đang HIGH -> ĐÂY CHÍNH LÀ TÍN HIỆU START!
  digitalWrite(SDA, LOW);
  // Chờ 1 us giữ độ rộng xung START.
  delayMicroseconds(1);
  // Kéo SCL xuống LOW để chuẩn bị bước vào giai đoạn thay đổi dữ liệu SDA gửi bit đầu tiên
  // (quy tắc I2C: dữ liệu trên SDA chỉ được phép thay đổi khi SCL đang ở mức LOW).
  digitalWrite(SCL, LOW);
  // Chờ 1 us trước khi gọi lệnh truyền byte tiếp theo.
  delayMicroseconds(1);
}

/*****I2C停止信号******/
/*
 * Hàm `mecanumCar::IIC_Stop()`:
 * - Tạo điều kiện KẾT THÚC (STOP condition) chuẩn I2C:
 *   Định nghĩa chuẩn I2C: Khi đường xung nhịp `SCL` đang ở mức CAO (HIGH), đường dữ liệu `SDA`
 *   chuyển từ THẤP (LOW) lên CAO (HIGH) -> kết thúc phiên giao tiếp, trả bus về trạng thái rảnh.
 * - Lưu ý nhỏ: 2 comment tiếng Trung gốc ở dòng dưới ghi hơi ngược tên "数据线/时钟线",
 *   nhưng code thực thi (kéo SCL xuống LOW -> kéo SDA xuống LOW -> kéo SCL lên HIGH -> kéo SDA lên HIGH)
 *   là hoàn toàn đúng chuẩn I2C!
 */
void mecanumCar::IIC_Stop() {
  // Đảm bảo đường xung nhịp SCL đang ở mức THẤP (LOW) để được phép thay đổi mức của SDA.
  digitalWrite(SCL, LOW);  //拉低数据线
  // Chờ 1 us ổn định tín hiệu.
  delayMicroseconds(1);
  // Kéo đường dữ liệu SDA xuống mức THẤP (LOW) chuẩn bị tạo sườn lên sau đó.
  digitalWrite(SDA, LOW);  //拉低时钟线
  // Chờ 1 us ổn định tín hiệu.
  delayMicroseconds(1);    //延时us
  // Kéo đường xung nhịp SCL lên mức CAO (HIGH).
  digitalWrite(SCL, HIGH);
  // Chờ 1 us giữ SCL ở mức HIGH.
  delayMicroseconds(1);
  // Kéo SDA từ LOW lên HIGH trong khi SCL đang HIGH -> ĐÂY CHÍNH LÀ TÍN HIỆU STOP!
  digitalWrite(SDA, HIGH);
  // Chờ 1 us đảm bảo khoảng nghỉ bus (bus free time) trước phiên truyền kế tiếp.
  delayMicroseconds(1);
}

/**************************************
  发送应答信号
  入口参数:ack (0:ACK 1:NAK)
**************************************/
/*
 * Hàm `mecanumCar::IIC_SendACK(bool ack)`:
 * - Tại sao cần? Sau khi Master (Arduino) ĐỌC xong 1 byte từ Slave (dùng `IIC_RecvByte`),
 *   Master phải gửi lại 1 bit xác nhận cho Slave:
 *     + `ack = 0` (false / ACK): "Tôi đã nhận tốt, hãy gửi tiếp byte nữa".
 *     + `ack = 1` (true / NACK): "Tôi đọc đủ rồi, dừng gửi".
 */
void mecanumCar::IIC_SendACK(bool ack) {
  // Đặt mức logic `ack` (0 = LOW, 1 = HIGH) lên đường dữ liệu SDA trong lúc SCL đang LOW.
  digitalWrite(SDA, ack);   //写应答信号
  // Chờ 1 us để dữ liệu trên dây SDA ổn định.
  delayMicroseconds(1);
  // Kéo SCL lên HIGH tạo 1 nhịp xung đồng hồ để chip Slave đọc bit ACK/NACK trên dây SDA.
  digitalWrite(SCL, HIGH);  //拉高时钟线，等待读取应答信号
  // Chờ 1 us giữ mức HIGH của xung nhịp.
  delayMicroseconds(1);  //延时
  // Kéo SCL về lại LOW kết thúc chu kỳ xung nhịp thứ 9 này.
  digitalWrite(SCL, LOW);   //拉低时钟线
  // Chờ 1 us hoàn tất.
  delayMicroseconds(1);   //延时
}

/**************************************
  接收应答信号
**************************************/
/*
 * Hàm `mecanumCar::IIC_RecvACK()`:
 * - Tại sao cần? Sau mỗi byte (8 bit) mà Arduino truyền đi, theo chuẩn I2C sẽ có xung nhịp thứ 9
 *   để chip Slave (STC8) phản hồi xác nhận đã nhận dữ liệu bằng cách kéo dây SDA xuống mức 0 (ACK).
 * - Cách hoạt động: Arduino tạm chuyển chân SDA sang chế độ NGÕ VÀO (`INPUT`) để nhả dây và lắng nghe
 *   STC8, tạo 1 xung SCL đọc trạng thái SDA, sau đó chuyển SDA về lại NGÕ RA (`OUTPUT`).
 */
bool mecanumCar::IIC_RecvACK() {
  // Biến cục bộ kiểu `bool` lưu bit phản hồi đọc được từ Slave (0 = ACK thành công, 1 = NACK lỗi).
  bool CY;
  // Đảm bảo SCL đang ở mức LOW để Slave chuẩn bị đặt bit ACK lên đường SDA.
  digitalWrite(SCL, LOW);
  // Dòng comment sẵn của tác giả: không kéo SDA lên HIGH thủ công trước khi chuyển INPUT vì
  // trên mạch đã có điện trở kéo lên (pull-up), để vậy dạng sóng điện sạch hơn, tránh xung nhiễu.
  //digitalWrite(SDA, HIGH); //释放总线，<这里不拉高波形更好。。。>
  // Chuyển chân SDA sang chế độ NGÕ VÀO (`INPUT`) để Arduino không chiếm dây nữa, cho phép STC8 kéo dây SDA.
  pinMode(SDA, INPUT);  //这里要读取信号，所以数据线设置为INPUT
  // Kéo SCL lên HIGH báo hiệu cho phép đọc bit ACK ở xung nhịp thứ 9.
  digitalWrite(SCL, HIGH);
  // Chờ 1 us để mức điện áp từ Slave ổn định trên dây SDA.
  delayMicroseconds(1);
  // Dùng `digitalRead(SDA)` đọc mức logic hiện tại trên chân SDA (0 = Slave có ACK, 1 = không có ACK).
  CY = digitalRead(SDA);
  // Kéo SCL xuống LOW kết thúc xung nhịp thứ 9.
  digitalWrite(SCL, LOW);
  // Bắt buộc chuyển chân SDA trở lại chế độ NGÕ RA (`OUTPUT`) để Arduino tiếp tục gửi byte tiếp theo hoặc phát STOP.
  pinMode(SDA, OUTPUT);//必须要重新设置输出模式
  // Trả về bit phản hồi đọc được cho hàm gọi.
  return CY;
}

/**************************************
  向IIC总线发送一个字节数据
**************************************/
/*
 * Hàm `mecanumCar::IIC_SendByte(unsigned char dat)`:
 * - Tại sao cần? Truyền 1 byte (8 bit) dữ liệu `dat` từ Arduino xuống STC8 từng bit một (serial)
 *   theo quy tắc I2C: bit có trọng số cao nhất đi trước (MSB-first: bit 7 -> bit 6 -> ... -> bit 0).
 * - Giải thích kỹ thuật xử lý bit (Bitwise Operations):
 *     + `0x80` trong hệ nhị phân là `0b10000000` (chỉ có bit cao nhất — bit 7 — bằng 1).
 *     + Phép AND theo bit `0x80 & dat`: lọc ra duy nhất giá trị bit 7 của `dat`. Nếu bit 7 là 1,
 *       kết quả là `0x80` (khác 0 => điều kiện `if` ĐÚNG -> xuất HIGH); nếu bit 7 là 0, kết quả là `0` (SAI -> xuất LOW).
 *     + Phép dịch trái gán `dat <<= 1` (tương đương `dat = dat << 1`): đẩy toàn bộ các bit sang trái 1 ô,
 *       đưa bit 6 lên thay thế vị trí bit 7 để sẵn sàng gửi ở lần lặp tiếp theo!
 */
void mecanumCar::IIC_SendByte(unsigned char dat) { //dat是要发送的一个字节的数据
  // Biến đếm vòng lặp `i` kiểu số nguyên không dấu 8-bit (`uint8_t`), chạy từ 0 đến 7 (đúng 8 bit).
  uint8_t i;
  // Lặp đúng 8 lần để gửi hết 8 bit của byte `dat`, từ bit cao nhất (MSB) xuống bit thấp nhất (LSB).
  for (i = 0; i < 8; i++) {  //高位开始传输
    // Kéo đường xung nhịp SCL xuống LOW trước khi thay đổi mức điện áp trên dây dữ liệu SDA.
    digitalWrite(SCL, LOW);
    // Chờ 1 us sau khi hạ SCL.
    delayMicroseconds(1);
    // Dùng mặt nạ bit `0x80` kiểm tra bit cao nhất (bit 7) của `dat`: nếu bằng 1 thì đẩy SDA lên HIGH.
    if (0x80 & dat) digitalWrite(SDA, HIGH);  //置1
    // Ngược lại, nếu bit 7 bằng 0 thì kéo SDA xuống LOW.
    else digitalWrite(SDA, LOW);  //置0
    // Dịch trái `dat` 1 bit (`dat = dat << 1`) để đưa bit kế tiếp lên vị trí bit 7 cho vòng lặp sau.
    dat <<= 1;
    // Chờ 1 us (data setup time) đảm bảo mức điện áp trên SDA ổn định trước khi tạo xung đồng hồ.
    delayMicroseconds(1);  //延时
    // Kéo SCL lên HIGH: chip Slave (STC8) sẽ chốt đọc giá trị bit trên dây SDA tại thời điểm SCL mức HIGH này.
    digitalWrite(SCL, HIGH);  //拉高时钟线 读取数据
    // Chờ 1 us (clock high time) để Slave kịp đọc xong bit hiện tại.
    delayMicroseconds(1);
  }
}

/**************************************
  在IIC总线接收一个字节数据
**************************************/
/*
 * Hàm `mecanumCar::IIC_RecvByte()`:
 * - Tại sao cần? Đọc 1 byte (8 bit) dữ liệu từ chip Slave gửi ngược lên Arduino theo chuẩn I2C (MSB-first).
 * - Cách hoạt động: Chuyển SDA thành `INPUT`, tạo 8 xung nhịp SCL; mỗi lần SCL lên HIGH thì dịch trái
 *   biến tích lũy `dat` 1 bit để chừa trống bit 0, nếu `digitalRead(SDA)` đọc được mức 1 thì tăng `dat++`
 *   (đặt bit 0 = 1). Sau 8 vòng lặp ta ghép đủ 1 byte hoàn chỉnh!
 */
unsigned char mecanumCar::IIC_RecvByte() {
  // Đưa SDA lên HIGH nhả đường truyền trước khi chuyển sang chế độ đọc.
  digitalWrite(SDA, HIGH); //释放总线
  // Biến đếm vòng lặp cho 8 bit.
  uint8_t i;
  // Biến tích lũy `dat` khởi tạo bằng 0 (`0b00000000`) dùng để ghép dần từng bit đọc được thành 1 byte hoàn chỉnh.
  uint8_t dat = 0;    //dat是存放接收到的一个字节的数据
  // Chuyển chân SDA sang chế độ NGÕ VÀO (`INPUT`) để Arduino đọc mức điện áp do Slave phát ra.
  pinMode(SDA, INPUT);  //这里要读取信号，所以数据线设置为INPUT
  // Lặp 8 lần để nhận đủ 8 bit (từ bit cao nhất MSB tới bit thấp nhất LSB).
  for (i = 0; i < 8; i++) {
    // Kéo SCL lên HIGH báo Slave giữ ổn định bit dữ liệu hiện tại để Master đọc.
    digitalWrite(SCL, HIGH);
    // Chờ 1 us để tín hiệu từ Slave ổn định trên dây SDA.
    delayMicroseconds(1);
    // Dịch trái các bit đã nhận trước đó sang trái 1 vị trí, chừa trống bit thấp nhất (bit 0 = 0) cho bit mới.
    dat <<= 1;
    // Đọc mức điện áp trên chân SDA: nếu là HIGH (1), tăng `dat` thêm 1 (`dat++` đặt bit 0 thành 1).
    // Nếu SDA là LOW (0), bỏ qua nên bit 0 giữ nguyên là 0.
    if (digitalRead(SDA)) dat++;
    // Chờ 1 us trước khi hạ xung đồng hồ.
    delayMicroseconds(1);
    // Kéo SCL xuống LOW để Slave chuẩn bị đẩy bit tiếp theo ra dây SDA.
    digitalWrite(SCL, LOW);
    // Chờ 1 us cho Slave kịp chuẩn bị bit mới.
    delayMicroseconds(1);
  }
  // Đọc xong đủ 8 bit, bắt buộc trả chân SDA về chế độ NGÕ RA (`OUTPUT`) để Arduino gửi ACK/NACK hoặc STOP.
  pinMode(SDA, OUTPUT);
  // Trả về 1 byte hoàn chỉnh (0..255) vừa đọc được từ bus I2C.
  return dat;
}
