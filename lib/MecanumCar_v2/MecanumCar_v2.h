/**
   名字：mecanumCar_v2.h
   功能：实现自定义库头文件
   适用于raspberry pi pico
   作者：邓飞
   时间：2021/7/4
*/

/*
 * ============================================================================
 * GIỚI THIỆU TỔNG QUAN FILE: MecanumCar_v2.h
 * ============================================================================
 * 1. Vai trò trong dự án Xe Tự Hành (Autonomous Robot Car):
 *    - Đây là file Header (.h) khai báo lớp (class) `mecanumCar` dùng để điều
 *      khiển 4 động cơ bánh đa hướng Mecanum và 2 đèn LED trên bo mạch mở rộng
 *      (Motor Driver Shield) sử dụng vi điều khiển phụ STC8 (địa chỉ I2C: 0x30).
 *    - Trong dự án này, Arduino Uno dùng giao tiếp I2C PHẦN MỀM (Software I2C /
 *      bit-banging) trên chân D3 (SDA) và D5 (SCL) để nói chuyện với chip STC8.
 *      Cách làm này giúp giải phóng hoàn toàn bus I2C PHẦN CỨNG (A4/A5 - Wire)
 *      tốc độ 400 kHz dành riêng cho cảm biến IMU 9-DOF (ICM20600 + AK09918).
 *    - Ghi chú gốc ghi "raspberry pi pico" vì đây là thư viện hãng viết cho kit
 *      Keyestudio, nhưng do chỉ dùng các hàm Arduino chuẩn (pinMode, digitalWrite,
 *      delayMicroseconds...) nên chạy hoàn toàn tương thích trên Arduino Uno.
 *
 * 2. File Header (.h) khác gì file Source (.cpp)?
 *    - File .h giống như "mục lục / bản thiết kế": chỉ KHAI BÁO tên lớp, biến,
 *      và danh sách các hàm (cùng kiểu tham số, kiểu trả về) để các file khác
 *      (như main.cpp) biết cách gọi.
 *    - Phần mã thực thi chi tiết nằm trong file MecanumCar_v2.cpp.
 * ============================================================================
 */

// Include Guard (Cơ chế chống nạp trùng lặp file header trong C/C++):
// #ifndef nghĩa là "if not defined" (nếu mã định danh _MecanumCar_v2_H__ chưa được định nghĩa).
// Nếu nhiều file trong dự án cùng #include "MecanumCar_v2.h", bộ tiền xử lý chỉ biên dịch
// nội dung bên trong đúng 1 lần duy nhất, tránh lỗi khai báo trùng tên class/biến.
#ifndef _MecanumCar_v2_H__
// Định nghĩa ngay mã định danh _MecanumCar_v2_H__ để những lần #include sau sẽ bị bỏ qua.
#define _MecanumCar_v2_H__

// Nạp thư viện lõi của Arduino (cung cấp các kiểu dữ liệu như uint8_t, bool và hàm phần cứng
// như pinMode, digitalWrite, digitalRead, delay, delayMicroseconds...).
#include "Arduino.h"

// Từ khóa `extern` báo cho trình biên dịch biết 4 biến tốc độ toàn cục dưới đây
// ĐÃ ĐƯỢC CẤP PHÁT BỘ NHỚ ở một file .cpp khác (cụ thể là trong MecanumCar_v2.cpp).
// Nhờ `extern`, mọi file #include header này đều có thể đọc/thay đổi chung tốc độ 4 bánh.
// Kiểu `uint8_t` là số nguyên KHÔNG DẤU 8-bit (Unsigned Integer 8-bit), giá trị từ 0 đến 255,
// khớp hoàn hảo với độ phân giải xung PWM 8-bit điều khiển tốc độ động cơ (0 = dừng, 255 = tối đa).
// Tốc độ mặc định (PWM 0..255) cho bánh Trước-Trái (Upper Left).
extern uint8_t speed_Upper_L;
// Tốc độ mặc định (PWM 0..255) cho bánh Sau-Trái (Lower Left).
extern uint8_t speed_Lower_L;
// Tốc độ mặc định (PWM 0..255) cho bánh Trước-Phải (Upper Right).
extern uint8_t speed_Upper_R;
// Tốc độ mặc định (PWM 0..255) cho bánh Sau-Phải (Lower Right).
extern uint8_t speed_Lower_R;

/*
 * Khai báo lớp (class) `mecanumCar`:
 * - Trong lập trình hướng đối tượng (OOP - C++), `class` đóng gói cả DỮ LIỆU (thuộc tính:
 *   chân SDA, SCL) và HÀNH VI (phương thức: chạy tới, lùi, đi ngang, xuất PWM, giao tiếp I2C)
 *   vào chung một đối tượng đại diện cho chiếc xe.
 * - Khi dùng, chỉ cần tạo 1 đối tượng, ví dụ: `mecanumCar car(CAR_I2C_SDA_PIN, CAR_I2C_SCL_PIN);`
 */
class mecanumCar
{
  // Vùng `private:` (riêng tư): Chỉ các hàm bên trong class `mecanumCar` mới được phép
  // đọc/sửa các biến này. Code bên ngoài (như main.cpp) không thể sửa trực tiếp chân SDA/SCL
  // để tránh làm hỏng giao tiếp I2C đang chạy.
  private:
    // Biến kiểu `int` (số nguyên có dấu) lưu số thứ tự chân GPIO dùng làm đường dữ liệu I2C (SDA).
    int SDA;
    // Biến kiểu `int` lưu số thứ tự chân GPIO dùng làm đường xung nhịp đồng hồ I2C (SCL).
    int SCL;
	// 4 dòng bị comment sẵn bên dưới là vết tích phiên bản cũ của tác giả: trước đây định
	// lưu tốc độ 4 bánh như biến private bên trong class, sau đó tách ra làm biến toàn cục
	// `extern` ở trên để người dùng dễ thay đổi tốc độ từ bên ngoài hàm loop().
	//uint8_t speed_Upper_L = 80;
	//uint8_t speed_Lower_L = 80;
	//uint8_t speed_Upper_R = 80;
	//uint8_t speed_Lower_R = 80;
    
  // Vùng `public:` (công khai): Các hàm bên ngoài (ví dụ trong setup(), loop() của main.cpp)
  // có thể gọi tự do thông qua dấu chấm, ví dụ `car.Init();` hoặc `car.Stop();`.
  public:
    // Hàm khởi tạo (Constructor): Trùng tên với class và KHÔNG có kiểu trả về.
    // Tự động chạy 1 lần khi khai báo đối tượng, nhận vào số chân `_sda` và `_scl` để cấu hình I2C phần mềm.
    mecanumCar(int _sda, int _scl);
    // Khởi tạo xe sau khi bật nguồn: chờ STC8 ổn định, tắt 2 đèn LED và dừng cả 4 bánh.
    // Từ khóa `void` nghĩa là hàm chỉ thực hiện hành động, KHÔNG trả về giá trị nào.
    void Init();
    // Dừng khẩn cấp / dừng hẳn cả 4 động cơ (đặt PWM = 0 cho tất cả các bánh).
    void Stop();
    // Cho xe chạy thẳng về phía trước (cả 4 bánh quay thuận).
    void Advance();
	// Cho xe chạy lùi thẳng về phía sau (cả 4 bánh quay nghịch).
	void Back();
	// Xoay xe tại chỗ sang TRÁI (2 bánh trái quay lùi, 2 bánh phải quay tiến).
	void Turn_Left();
	// Xoay xe tại chỗ sang PHẢI (2 bánh trái quay tiến, 2 bánh phải quay lùi).
	void Turn_Right();
	// Đi ngang tịnh tiến sang TRÁI (Strafe Left) nhờ lực tổng hợp của con lăn nghiêng 45 độ trên bánh Mecanum.
	void L_Move();
	// Đi ngang tịnh tiến sang PHẢI (Strafe Right) nhờ bánh Mecanum.
	void R_Move();
	// Đi chéo 45 độ LÊN-TRÁI (chỉ quay bánh Sau-Trái và Trước-Phải).
	void LU_Move();
	// Đi chéo 45 độ XUỐNG-TRÁI (chỉ quay lùi bánh Trước-Trái và Sau-Phải).
	void LD_Move();
	// Đi chéo 45 độ LÊN-PHẢI (chỉ quay bánh Trước-Trái và Sau-Phải).
	void RU_Move();
	// Đi chéo 45 độ XUỐNG-PHẢI (chỉ quay lùi bánh Sau-Trái và Trước-Phải).
	void RD_Move();
	// Văng đuôi (drift) sang TRÁI: khóa 2 bánh trước làm tâm xoay, 2 bánh sau xoay ngược chiều.
	void drift_left();
	// Văng đuôi (drift) sang PHẢI: khóa 2 bánh trước làm tâm xoay, 2 bánh sau xoay ngược chiều.
	void drift_right();
	// Điều khiển riêng động cơ Trước-Trái (Upper Left):
	// - `bool stateL`: chiều quay (`true`/1 = tiến, `false`/0 = lùi). Kiểu `bool` chỉ có 2 giá trị đúng/sai.
	// - `int left1`: tốc độ PWM từ 0 đến 255.
	void Motor_Upper_L(bool stateL, int left1);
	// Điều khiển riêng động cơ Sau-Trái (Lower Left) với chiều `stateL` và tốc độ `left1`.
	void Motor_Lower_L(bool stateL, int left1);
	// Điều khiển riêng động cơ Trước-Phải (Upper Right) với chiều `stateR` và tốc độ `right1`.
	void Motor_Upper_R(bool stateR, int right1);
	// Điều khiển riêng động cơ Sau-Phải (Lower Right) với chiều `stateR` và tốc độ `right1`.
	void Motor_Lower_R(bool stateR, int right1);
	// Bật/tắt đèn LED bên phải trên bo mạch xe (`true`/1 = bật, `false`/0 = tắt).
	void right_led(bool onoff);
	// Bật/tắt đèn LED bên trái trên bo mạch xe (`true`/1 = bật, `false`/0 = tắt).
	void left_led(bool onoff);
	// Xuất tín hiệu số mức CAO/THẤP ra chân P5.5 trên chip phụ STC8 (nối với đèn LED phải).
	void digitalWrite_P55(bool val);
	// Xuất tín hiệu số mức CAO/THẤP ra chân P5.4 trên chip phụ STC8 (nối với đèn LED trái).
	void digitalWrite_P54(bool val);
	// Xuất tín hiệu điều rộng xung PWM ra 1 trong 8 kênh (ch = 1..8) của chip STC8 với độ rộng `pwm` (0..255).
	void PWM_OUT(uint8_t ch, uint8_t pwm);
	// Ghi 1 byte dữ liệu (`dat`) vào thanh ghi có địa chỉ (`addr`) trên chip STC8 qua bus I2C phần mềm.
	void Writebyte(uint8_t addr, uint8_t dat);
    // Phát tín hiệu BẮT ĐẦU (START condition) theo chuẩn giao thức I2C bằng phần mềm (bit-banging).
    void IIC_Start();
    // Phát tín hiệu KẾT THÚC (STOP condition) theo chuẩn I2C để giải phóng đường truyền.
    void IIC_Stop();
    // Gửi bit phản hồi xác nhận từ Master (Arduino) sang Slave (0 = ACK xác nhận, 1 = NACK từ chối/kết thúc).
    void IIC_SendACK(bool ack);
    // Đọc bit phản hồi ACK/NACK từ chip Slave (STC8) gửi về sau khi Arduino truyền xong 1 byte.
    // Trả về `bool`: 0 (false) nếu Slave có ACK, 1 (true) nếu không có phản hồi (NACK).
    bool IIC_RecvACK();
    // Truyền tuần tự 8 bit (1 byte `dat`) từ Arduino sang STC8 qua đường SDA/SCL (truyền bit cao MSB trước).
    // Kiểu `unsigned char` tương đương `uint8_t` (1 byte số nguyên không dấu 0..255).
    void IIC_SendByte(unsigned char dat);
    // Đọc tuần tự 8 bit (1 byte) từ chip Slave gửi về qua đường SDA/SCL và trả về giá trị byte đọc được.
    unsigned char IIC_RecvByte();
};

// Kết thúc khối Include Guard tương ứng với `#ifndef _MecanumCar_v2_H__` ở đầu file.
#endif
