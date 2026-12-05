/*
 * ============================================================================
 * TỔNG QUAN FILE: ArduinoLink.cpp (Cài đặt giao tiếp UART1 với Arduino Uno)
 * ============================================================================
 * Vai trò trên bộ não ESP32-C6 (Brain):
 *   - Hiện thực toàn bộ giao thức truyền/nhận văn bản ASCII qua cổng UART1 (Serial1)
 *     giữa ESP32-C6 và Arduino Uno:
 *       + Chiều gửi (ESP32 -> Uno): đóng gói các lệnh V, R, S, Z, H kết thúc bằng xuống dòng '\n'.
 *       + Chiều nhận (Uno -> ESP32): đọc từng byte sẵn có trong bộ đệm phần cứng UART1
 *         (non-blocking, không chờ đợi, không treo CPU), ghép thành từng dòng hoàn chỉnh
 *         rồi tách trường bằng dấu phẩy để giải mã 3 loại bản tin:
 *           1) RDY,<imu_ready>
 *           2) ST,<mode>,<yaw>,<imu_ready>,<rx_count>,<raw_bytes>
 *           3) DONE,<kind>,<yaw>
 *   - Quản lý bộ đệm tĩnh 64 byte (không dùng String động của Arduino để tránh phân mảnh RAM heap)
 *     và giám sát kết nối sống (link_alive) theo ngưỡng timeout 1000 ms.
 * ============================================================================
 */

// Nạp file header tương ứng để trình biên dịch kiểm tra khớp khai báo hàm và struct.
#include "ArduinoLink.h"
// Thư viện chuẩn C cung cấp các hàm chuyển chuỗi ký tự sang số: atoi(), atol(), atof().
#include <stdlib.h>
// Thư viện chuẩn C cung cấp các hàm xử lý chuỗi C (char*): strtok(), strcmp().
#include <string.h>

// Từ khóa "static" ở phạm vi toàn cục (file scope) nghĩa là biến này chỉ nhìn thấy trong nội bộ file
// ArduinoLink.cpp (tính đóng gói / encapsulation), các file .cpp khác không truy cập trực tiếp được.

// Mảng bộ đệm tĩnh 64 ký tự lưu dần từng byte nhận từ Serial1 cho đến khi gặp ký tự xuống dòng '\n' hoặc '\r'.
static char             rx_buf[64];
// Biến đếm độ dài hiện tại (số ký tự đã lưu trong rx_buf); kiểu size_t là số nguyên không dấu chuyên dùng cho kích thước/chỉ số mảng.
static size_t           rx_len        = 0;
// Cờ báo hiệu lệnh quay R đã hoàn tất (được bật true khi nhận "DONE,R,...", và xóa về false khi gọi consumeRotateDone()).
static bool             rotate_done   = false;
// Biến lưu trữ trạng thái telemetry mới nhất nhận từ Uno; khởi tạo danh sách { ... } theo đúng thứ tự các trường trong struct ArduinoTelemetry.
// Hậu tố 0.0f là số thực kiểu float, 0UL là số nguyên không dấu kiểu unsigned long.
static ArduinoTelemetry telemetry     = {false, false, false, DRIVER_MODE_IDLE, 0.0f, 0UL, 0UL, 0UL};

// "static constexpr" khai báo hằng số biên dịch (compile-time constant): không tốn RAM và trình biên dịch tối ưu trực tiếp.
// Nếu quá 1000 ms (1 giây) không nhận được gói tin hợp lệ nào từ Uno thì coi như mất kết nối (link_alive = false).
static constexpr unsigned long LINK_ALIVE_TIMEOUT_MS = 1000UL;

/*
 * Hàm nội bộ (static): parseUnoLine(char* line)
 * - TẠI SAO CẦN: Arduino Uno gửi dữ liệu dạng chuỗi CSV (phân cách bằng dấu phẩy), ví dụ:
 *   "ST,V,12.5,1,42,350". Ta cần tách chuỗi này thành từng trường và chuyển sang số để cập nhật struct telemetry.
 * - HOẠT ĐỘNG: Dùng strtok() để cắt chuỗi trực tiếp tại chỗ (thay các ký tự phân cách ',' / khoảng trắng thành '\0'),
 *   xem từ khóa đầu tiên (RDY, ST hay DONE) rồi đọc các trường còn lại tương ứng.
 */
static void parseUnoLine(char* line) {
    // Gọi strtok lần đầu với con trỏ "line": tách token (từ) đầu tiên bằng các ký tự phân cách ',', dấu cách, tab, '\r', '\n'.
    // Trả về con trỏ char* trỏ đến đầu token (ví dụ "RDY", "ST", "DONE"), hoặc nullptr nếu dòng rỗng.
    char* tok = strtok(line, ", \t\r\n");
    // Nếu không có token nào (dòng trống hoặc chỉ có khoảng trắng), kiểm tra nullptr (con trỏ rỗng trong C++ hiện đại) rồi thoát sớm.
    if (tok == nullptr) {
        return;
    }

    // Lấy mốc thời gian hiện tại (mili-giây từ khi khởi động ESP32) để ghi nhận thời điểm gói tin vừa tới.
    unsigned long now_ms = millis();

    // strcmp(a, b) so sánh 2 chuỗi C theo từng ký tự; trả về 0 nghĩa là 2 chuỗi giống hệt nhau.
    // Trường hợp 1: Bản tin "RDY,<imu_ready>" do Uno gửi ngay khi vừa khởi động xong.
    if (strcmp(tok, "RDY") == 0) {
        // Gọi strtok(nullptr, ...) sẽ tiếp tục cắt phần còn lại của cùng chuỗi "line" trước đó để lấy trường tiếp theo.
        char* s_imu = strtok(nullptr, ", \t\r\n");
        // Đánh dấu Uno đã sẵn sàng hoạt động.
        telemetry.driver_ready = true;
        // Đánh dấu kết nối UART với Uno đang sống.
        telemetry.link_alive   = true;
        // Sau khi khởi động (RDY), động cơ luôn ở chế độ đứng yên (IDLE = 'I').
        telemetry.driver_mode  = DRIVER_MODE_IDLE;
        // Toán tử 3 ngôi (điều_kiện ? giá_trị_đúng : giá_trị_sai):
        // Nếu có chuỗi s_imu, dùng atoi(s_imu) chuyển chuỗi sang số nguyên int; khác 0 thì true, bằng 0 thì false.
        telemetry.imu_ready    = (s_imu != nullptr) ? (atoi(s_imu) != 0) : false;
        // Lưu lại thời điểm nhận gói tin để bộ kiểm tra timeout 1000 ms sử dụng.
        telemetry.last_rx_ms   = now_ms;
    // Trường hợp 2: Bản tin trạng thái định kỳ "ST,<mode>,<yaw>,<imu>,<rx_cnt>,<raw_bytes>".
    } else if (strcmp(tok, "ST") == 0) {
        // Tách lần lượt 5 trường dữ liệu sau từ khóa "ST":
        // Trường 1: ký tự chế độ lái ('I', 'V', hoặc 'R').
        char* s_mode = strtok(nullptr, ", \t\r\n");
        // Trường 2: chuỗi góc yaw (ví dụ "-45.2").
        char* s_yaw  = strtok(nullptr, ", \t\r\n");
        // Trường 3: cờ trạng thái IMU ("1" hoặc "0").
        char* s_imu  = strtok(nullptr, ", \t\r\n");
        // Trường 4: tổng số lệnh hợp lệ Uno đã nhận được.
        char* s_cnt  = strtok(nullptr, ", \t\r\n");
        // Trường 5: tổng số byte thô Uno đã thấy trên chân RX.
        char* s_raw  = strtok(nullptr, ", \t\r\n");
        // Chỉ chấp nhận bản tin ST nếu có đủ ít nhất 2 trường bắt buộc là mode và yaw (tránh gói bị cắt cụt do nhiễu).
        if (s_mode != nullptr && s_yaw != nullptr) {
            // Xác nhận Uno đã sẵn sàng và đường truyền đang sống.
            telemetry.driver_ready = true;
            telemetry.link_alive   = true;
            // Lấy ký tự đầu tiên s_mode[0] (vì chế độ chỉ gồm 1 ký tự như 'I', 'V', 'R').
            telemetry.driver_mode  = s_mode[0];
            // atof() chuyển chuỗi số thực sang kiểu double; static_cast<float>(...) ép kiểu an toàn sang float trong C++.
            telemetry.yaw_deg      = static_cast<float>(atof(s_yaw));
            // Các trường mở rộng phía sau chỉ cập nhật nếu có mặt trong gói tin (tương thích ngược).
            if (s_imu != nullptr) {
                // Chuyển chuỗi sang int: khác 0 -> IMU sẵn sàng.
                telemetry.imu_ready = (atoi(s_imu) != 0);
            }
            if (s_cnt != nullptr) {
                // atol() chuyển chuỗi sang số nguyên long, rồi ép sang unsigned long.
                telemetry.rx_count = static_cast<unsigned long>(atol(s_cnt));
            }
            if (s_raw != nullptr) {
                // Tương tự: cập nhật số byte thô UART mà Uno đã nhận để phục vụ chẩn đoán dây nối.
                telemetry.raw_bytes = static_cast<unsigned long>(atol(s_raw));
            }
            // Cập nhật mốc thời gian nhận gói tin mới nhất.
            telemetry.last_rx_ms = now_ms;
        }
    // Trường hợp 3: Bản tin báo hoàn thành tác vụ "DONE,<kind>,<yaw>", ví dụ "DONE,R,90.1".
    } else if (strcmp(tok, "DONE") == 0) {
        // Trường 1: loại lệnh vừa xong (ví dụ "R" là Rotate - quay góc).
        char* s_kind = strtok(nullptr, ", \t\r\n");
        // Trường 2: góc yaw cuối cùng sau khi kết thúc động tác.
        char* s_yaw  = strtok(nullptr, ", \t\r\n");
        // Xác nhận kết nối còn sống và động cơ đã quay về trạng thái nghỉ (IDLE).
        telemetry.driver_ready = true;
        telemetry.link_alive   = true;
        telemetry.driver_mode  = DRIVER_MODE_IDLE;
        // Nếu có báo góc yaw cuối cùng thì cập nhật vào telemetry.
        if (s_yaw != nullptr) {
            telemetry.yaw_deg = static_cast<float>(atof(s_yaw));
        }
        // Nếu ký tự đầu của loại lệnh là 'R' (Rotate) thì bật cờ rotate_done để bộ điều khiển cấp trên biết.
        if (s_kind != nullptr && s_kind[0] == 'R') {
            rotate_done = true;
        }
        // Cập nhật mốc thời gian nhận gói tin mới nhất.
        telemetry.last_rx_ms = now_ms;
    }
}

/*
 * Hàm công khai: initArduinoLink()
 * - TẠI SAO CẦN: Phải cấu hình phần cứng UART1 đúng tốc độ baud và đúng cặp chân RX/TX trước khi
 *   truyền nhận, đồng thời xóa sạch dữ liệu rác còn sót lại trên đường dây lúc mới cấp nguồn.
 * - HOẠT ĐỘNG: Tắt Serial1 cũ (nếu có), mở lại Serial1 với cấu hình 8N1 (8 bit dữ liệu, không chẵn lẻ, 1 stop bit),
 *   chờ 20 ms ổn định điện áp, xả hết bộ đệm nhận và reset các biến nội bộ về 0.
 */
void initArduinoLink() {
    // Đóng Serial1 trước để đảm bảo cấu hình lại chân GPIO sạch sẽ nếu hàm bị gọi lại.
    Serial1.end();
    // Khởi động UART1 với baud rate (115200), khung truyền chuẩn SERIAL_8N1, chân RX và TX định nghĩa trong ESP32PinConfig.h.
    Serial1.begin(ARDUINO_UART_BAUD, SERIAL_8N1, ARDUINO_UART_RX_PIN, ARDUINO_UART_TX_PIN);
    // Nghỉ ngắn 20 ms để bộ thu phát UART và đường truyền ổn định sau khi khởi tạo.
    delay(20);
    // Vòng lặp xả sạch mọi byte nhiễu còn tồn đọng trong bộ đệm FIFO phần cứng của Serial1.
    while (Serial1.available() > 0) {
        Serial1.read();
    }
    // Đặt lại chiều dài bộ đệm dòng, cờ quay xong và toàn bộ struct telemetry về trạng thái ban đầu.
    rx_len      = 0;
    rotate_done = false;
    telemetry   = {false, false, false, DRIVER_MODE_IDLE, 0.0f, 0UL, 0UL, 0UL};
}

/*
 * Hàm công khai: pollArduinoLink()
 * - TẠI SAO CẦN: Cần đọc dữ liệu liên tục từ Uno trong vòng lặp chính/task điều khiển mà KHÔNG được
 *   chặn CPU chờ gói tin đến (non-blocking), đồng thời phát hiện ngay khi mất liên lạc với Uno.
 * - HOẠT ĐỘNG: Quét tất cả byte đang nằm sẵn trong Serial1, gom vào mảng rx_buf. Khi gặp '\n' hoặc '\r'
 *   thì kết thúc chuỗi bằng '\0' và chuyển cho parseUnoLine(). Sau đó kiểm tra timeout mất kết nối.
 */
void pollArduinoLink() {
    // Chừng nào vẫn còn byte chưa đọc trong bộ đệm UART1 thì đọc ngay; nếu không có byte nào thì bỏ qua ngay (non-blocking).
    while (Serial1.available() > 0) {
        // Serial1.read() trả về int (0..255 hoặc -1), ép kiểu sang char để lưu vào chuỗi văn bản.
        char ch = static_cast<char>(Serial1.read());
        // Gặp ký tự kết thúc dòng ('\n' = Line Feed hoặc '\r' = Carriage Return):
        if (ch == '\n' || ch == '\r') {
            // Chỉ xử lý khi trong bộ đệm thực sự có dữ liệu (bỏ qua dòng trống hoặc cặp "\r\n" liền nhau).
            if (rx_len > 0) {
                // Thêm ký tự null terminator '\0' vào cuối mảng để biến rx_buf thành chuỗi C hợp lệ cho strtok/strcmp.
                rx_buf[rx_len] = '\0';
                // Gọi hàm phân tích nội dung dòng vừa nhận được.
                parseUnoLine(rx_buf);
                // Reset chỉ số ghi về 0 để sẵn sàng đón dòng tiếp theo.
                rx_len = 0;
            }
        // Nếu chưa gặp ký tự xuống dòng và bộ đệm vẫn còn chỗ (chừa 1 byte cuối cho '\0'):
        // sizeof(rx_buf) trả về 64, nên chỉ số tối đa cho ký tự dữ liệu là 62 (rx_len < 63).
        } else if (rx_len < sizeof(rx_buf) - 1) {
            // Lưu ký tự vào rx_buf[rx_len] rồi tăng rx_len lên 1 (hậu tố ++).
            rx_buf[rx_len++] = ch;
        } else {
            // Tràn bộ đệm (dòng rác dài quá 63 ký tự mà không có '\n'): hủy bỏ dòng lỗi này và reset về 0 để tự đồng bộ lại.
            rx_len = 0;
        }
    }

    // Giám sát kết nối sống (watchdog phía ESP32):
    // Nếu Uno từng hoạt động (driver_ready == true) nhưng đã quá LINK_ALIVE_TIMEOUT_MS (1000 ms) chưa nhận được thêm
    // gói tin hợp lệ nào -> đánh dấu link_alive = false.
    // Lưu ý: phép trừ "millis() - telemetry.last_rx_ms" trên kiểu unsigned long luôn đúng kể cả khi millis() tràn số sau ~49 ngày!
    if (telemetry.driver_ready && (millis() - telemetry.last_rx_ms > LINK_ALIVE_TIMEOUT_MS)) {
        telemetry.link_alive = false;
    }
}

/*
 * Hàm công khai: sendVelocityCmd(int vx, int vy, int omega, bool hold_heading)
 * - TẠI SAO CẦN: Gửi lệnh điều khiển chuyển động đa hướng Mecanum xuống Arduino Uno.
 * - HOẠT ĐỘNG: Kẹp các giá trị vận tốc vào dải PWM hợp lệ [-255, 255] rồi in tuần tự ra Serial1
 *   theo định dạng "V,<vx>,<vy>,<omega>,<hold>\n".
 */
void sendVelocityCmd(int vx, int vy, int omega, bool hold_heading) {
    // Hàm constrain(x, min, max) của Arduino giới hạn giá trị nằm gọn trong đoạn [-255, 255]
    // nhằm tránh gửi giá trị quá biên làm tràn bộ tính toán PWM trên Arduino Uno.
    vx    = constrain(vx, -255, 255);
    vy    = constrain(vy, -255, 255);
    omega = constrain(omega, -255, 255);

    // Gửi từng phần bằng Serial1.print() thay vì ghép chuỗi String để tiết kiệm RAM và tránh phân mảnh heap.
    Serial1.print("V,");
    Serial1.print(vx);
    Serial1.print(',');
    Serial1.print(vy);
    Serial1.print(',');
    Serial1.print(omega);
    Serial1.print(',');
    // Toán tử 3 ngôi chuyển bool sang số 1 hoặc 0; println() tự động gắn thêm ký tự xuống dòng "\r\n" kết thúc lệnh.
    Serial1.println(hold_heading ? 1 : 0);
}

/*
 * Hàm công khai: sendRotateCmd(float delta_deg, uint8_t pwm)
 * - TẠI SAO CẦN: Yêu cầu Arduino Uno tự xoay thân xe đúng một góc delta_deg bằng vòng điều khiển IMU.
 * - HOẠT ĐỘNG: Xóa cờ rotate_done cũ trước để tránh đọc nhầm kết quả của lần quay trước,
 *   rồi gửi chuỗi "R,<delta_deg làm tròn 1 chữ số thập phân>,<pwm>\n".
 */
void sendRotateCmd(float delta_deg, uint8_t pwm) {
    // Xóa cờ hoàn thành cũ (nếu còn sót) trước khi bắt đầu một lần quay mới.
    rotate_done = false; // Clear any stale completion flag before starting a new turn
    // Gửi tiền tố lệnh quay "R,".
    Serial1.print("R,");
    // Tham số thứ 2 là "1": in số thực delta_deg với đúng 1 chữ số sau dấu thập phân (ví dụ 90.0) cho gọn gói tin.
    Serial1.print(delta_deg, 1);
    // Gửi dấu phẩy phân cách.
    Serial1.print(',');
    // Gửi giá trị tốc độ PWM (0..255) kèm ký tự xuống dòng kết thúc gói lệnh.
    Serial1.println(pwm);
}

/*
 * Hàm công khai: sendStopCmd()
 * - TẠI SAO CẦN: Dừng toàn bộ động cơ ngay lập tức (khi gặp vật cản nguy hiểm hoặc kết thúc chạy).
 * - HOẠT ĐỘNG: Gửi dòng lệnh đơn ký tự "S" kèm xuống dòng sang Uno.
 */
void sendStopCmd() {
    Serial1.println("S");
}

/*
 * Hàm công khai: sendZeroYawCmd()
 * - TẠI SAO CẦN: Đặt lại mốc góc 0 độ cho IMU (ví dụ lúc bắt đầu hành trình hoặc sau khi căn chỉnh hướng).
 * - HOẠT ĐỘNG: Gửi dòng lệnh đơn ký tự "Z" kèm xuống dòng sang Uno.
 */
void sendZeroYawCmd() {
    Serial1.println("Z");
}

/*
 * Hàm công khai: sendHeartbeatCmd()
 * - TẠI SAO CẦN: Báo cho Uno biết ESP32-C6 vẫn hoạt động bình thường và kích thích Uno gửi lại gói trạng thái ST.
 * - HOẠT ĐỘNG: Gửi dòng lệnh đơn ký tự "H" kèm xuống dòng sang Uno.
 */
void sendHeartbeatCmd() {
    Serial1.println("H");
}

/*
 * Hàm công khai: getArduinoTelemetry()
 * - TẠI SAO CẦN: Cung cấp quyền đọc an toàn (chỉ đọc qua bản sao) vào struct telemetry nội bộ.
 * - HOẠT ĐỘNG: Trả về bản sao theo giá trị của biến static telemetry.
 */
ArduinoTelemetry getArduinoTelemetry() {
    return telemetry;
}

/*
 * Hàm công khai: consumeRotateDone()
 * - TẠI SAO CẦN: Cho biết phép quay R vừa yêu cầu đã hoàn tất hay chưa, đảm bảo mỗi sự kiện "DONE,R"
 *   chỉ kích hoạt chuyển trạng thái đúng 1 lần duy nhất (mô hình "read-and-clear").
 * - HOẠT ĐỘNG: Nếu rotate_done đang true thì đặt lại về false rồi trả về true; ngược lại trả về false.
 */
bool consumeRotateDone() {
    if (rotate_done) {
        rotate_done = false;
        return true;
    }
    return false;
}
