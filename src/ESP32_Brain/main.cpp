// ============================================================================
// src/ESP32_Brain/main.cpp - Bộ não ESP32-C6 (Bản Đơn Giản, Không FreeRTOS)
// ============================================================================
// Luồng chạy tuần tự cực gọn trong loop():
//   1. updateLidar()        : Đọc RPLiDAR C1 (UART0) -> gom thành 4 hướng
//                             (Trước / Trái / Phải / Sau).
//   2. updateUltrasonic()   : Mỗi 35 ms đọc lần lượt 1 trong 3 cảm biến siêu âm
//                             HC-SR04 (pulseIn 10 ms) + lọc trung vị 3 mẫu.
//   3. updateUnoTelemetry() : Đọc góc Yaw từ Arduino Uno (UART1).
//   4. updateAvoidance()    : Mỗi 50 ms gộp Siêu âm + LiDAR bằng hàm min(),
//                             dùng if/else chọn hướng đi và gửi lệnh xuống Uno.
//   5. handleUsbAndLog()    : Nhận phím [p/s/g/l/z] và in log mỗi 200 ms.
// ============================================================================

#include <Arduino.h>
#include "Config.h"

// ----------------------------------------------------------------------------
// BIẾN DỮ LIỆU CẢM BIẾN (ĐƠN VỊ: CM)
// ----------------------------------------------------------------------------
// 3 cảm biến siêu âm phía trước (Trái -60°, Giữa 0°, Phải +60°)
static float usLeft   = 200.0f;
static float usCenter = 200.0f;
static float usRight  = 200.0f;

// 4 vùng khoảng cách từ RPLiDAR C1 (tính từ tâm LiDAR)
static float lidarFront = 400.0f;
static float lidarLeft  = 400.0f;
static float lidarRight = 400.0f;
static float lidarRear  = 400.0f;
static bool  lidarOk    = false;

// Biến tạm tích lũy cho vòng quét LiDAR hiện tại
static float         workFront   = 400.0f;
static float         workLeft    = 400.0f;
static float         workRight   = 400.0f;
static float         workRear    = 400.0f;
static int           workPoints  = 0;
static uint8_t       lidarPkt[5];
static uint8_t       lidarPktLen = 0;
static unsigned long lastLidarMs = 0;

// Khoảng cách cuối cùng sau khi gộp (tính từ mép thân xe, cm)
static float frontDist = 200.0f;
static float leftDist  = 200.0f;
static float rightDist = 200.0f;
static float rearDist  = 200.0f;

// Trạng thái điều khiển & phản hồi từ Arduino Uno
static bool          paused            = false;
static bool          useLidar          = true;   // Phím 'l' để bật/tắt LiDAR so sánh
static const char*   currentCmd        = "S";
static int           currentPwm        = 0;
static unsigned long holdActionUntilMs = 0;      // Giữ động tác lùi/xoay một chút tránh giật

static float         unoYaw     = 0.0f;
static unsigned long lastUnoMs  = 0;
static char          unoBuf[32];
static uint8_t       unoBufLen  = 0;

// ----------------------------------------------------------------------------
// 1. GIAO TIẾP VỚI ARDUINO UNO (UART1: RX=4, TX=5 @ 19200)
// ----------------------------------------------------------------------------
static void sendUnoCmd(const char* cmd, int pwm = 0) {
    currentCmd = cmd;
    currentPwm = pwm;

    if (pwm > 0) {
        Serial1.print(cmd);
        Serial1.print(',');
        Serial1.println(pwm);
    } else {
        Serial1.println(cmd);
    }
}

static void updateUnoTelemetry() {
    while (Serial1.available() > 0) {
        char ch = (char)Serial1.read();
        if (ch == '\n' || ch == '\r') {
            if (unoBufLen > 0) {
                unoBuf[unoBufLen] = '\0';
                // Gói tin từ Uno có dạng: Y,<góc_yaw>
                if (unoBuf[0] == 'Y' && unoBuf[1] == ',') {
                    unoYaw    = atof(unoBuf + 2);
                    lastUnoMs = millis();
                }
                unoBufLen = 0;
            }
        } else if (unoBufLen < sizeof(unoBuf) - 1) {
            unoBuf[unoBufLen++] = ch;
        } else {
            unoBufLen = 0;
        }
    }
}

// ----------------------------------------------------------------------------
// 2. ĐỌC 3 CẢM BIẾN SIÊU ÂM HC-SR04 (MỖI 35 MS ĐỌC 1 CON + LỌC TRUNG VỊ 3 MẪU)
// ----------------------------------------------------------------------------
// Lọc trung vị 3 số (Median-3): sắp xếp 3 số rồi lấy số ở GIỮA để loại bỏ nhiễu đột biến
static float median3(float a, float b, float c) {
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    return b;
}

// Lưu 3 lần đo gần nhất của từng cảm biến (0 = Trái, 1 = Giữa, 2 = Phải)
static float   usHist[3][3] = {
    {200.0f, 200.0f, 200.0f},
    {200.0f, 200.0f, 200.0f},
    {200.0f, 200.0f, 200.0f}
};
static uint8_t usHistIdx[3] = {0, 0, 0};

// Ghi mẫu mới vào cửa sổ 3 mẫu rồi trả về giá trị trung vị
static float filterUltrasonic(uint8_t idx, float newVal) {
    usHist[idx][usHistIdx[idx]] = newVal;
    usHistIdx[idx] = (usHistIdx[idx] + 1) % 3;
    return median3(usHist[idx][0], usHist[idx][1], usHist[idx][2]);
}

static float pingUltrasonicCm(int trigPin, int echoPin) {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    // Timeout 10.000 us (~170 cm): đủ tầm né vật cản và không làm tràn bộ đệm LiDAR
    unsigned long dur = pulseIn(echoPin, HIGH, 10000UL);
    if (dur == 0) return 200.0f;

    float cm = (float)dur * 0.0343f * 0.5f;
    return (cm < 2.0f) ? 200.0f : cm;
}

static void updateUltrasonic() {
    static unsigned long lastPingMs = 0;
    static uint8_t       sensorIdx  = 0;

    if (millis() - lastPingMs < 35UL) return;
    lastPingMs = millis();

    if (sensorIdx == 0) {
        usLeft   = filterUltrasonic(0, pingUltrasonicCm(US_LEFT_TRIG, US_LEFT_ECHO));
    } else if (sensorIdx == 1) {
        usCenter = filterUltrasonic(1, pingUltrasonicCm(US_CENTER_TRIG, US_CENTER_ECHO));
    } else {
        usRight  = filterUltrasonic(2, pingUltrasonicCm(US_RIGHT_TRIG, US_RIGHT_ECHO));
    }
    sensorIdx = (sensorIdx + 1) % 3;
}

// ----------------------------------------------------------------------------
// 3. ĐỌC RPLIDAR C1 (UART0 @ 460800) -> GOM VỀ 4 HƯỚNG (TRƯỚC/TRÁI/PHẢI/SAU)
// ----------------------------------------------------------------------------
static void startLidarScan() {
    uint8_t cmdStop[2] = {0xA5, 0x25};
    uint8_t cmdScan[2] = {0xA5, 0x20};

    Serial0.write(cmdStop, 2);
    Serial0.flush();
    delay(20);
    while (Serial0.available() > 0) Serial0.read(); // Xả sạch byte cũ

    Serial0.write(cmdScan, 2);
    Serial0.flush();
    lidarPktLen = 0;
    workPoints  = 0;
}

static void updateLidar() {
    while (Serial0.available() > 0) {
        uint8_t b = (uint8_t)Serial0.read();
        lidarPkt[lidarPktLen++] = b;

        if (lidarPktLen < 5) continue;

        // Kiểm tra 3 bit đồng bộ chuẩn của gói 5 byte RPLiDAR: S phải khác !S và C phải bằng 1
        bool s  = (lidarPkt[0] & 0x01) != 0;
        bool ns = (lidarPkt[0] & 0x02) != 0;
        bool c  = (lidarPkt[1] & 0x01) != 0;

        if ((s == ns) || !c) {
            // Chưa đúng đầu gói -> trượt sang trái 1 byte để dò lại
            memmove(lidarPkt, lidarPkt + 1, 4);
            lidarPktLen = 4;
            continue;
        }

        // Gặp bit S == 1 nghĩa là vừa quay hết 1 vòng 360° -> chốt kết quả 4 hướng
        if (s) {
            if (workPoints >= 20) {
                lidarFront  = workFront;
                lidarLeft   = workLeft;
                lidarRight  = workRight;
                lidarRear   = workRear;
                lidarOk     = true;
                lastLidarMs = millis();
            }
            workFront  = 400.0f;
            workLeft   = 400.0f;
            workRight  = 400.0f;
            workRear   = 400.0f;
            workPoints = 0;
        }

        // Giải mã chất lượng tia, góc (độ) và khoảng cách (cm)
        uint8_t  quality = lidarPkt[0] >> 2;
        uint16_t angleQ6 = ((uint16_t)lidarPkt[2] << 7) | (lidarPkt[1] >> 1);
        uint16_t distQ2  = ((uint16_t)lidarPkt[4] << 8) | lidarPkt[3];
        float    distCm  = (float)distQ2 * 0.025f;

        if (quality >= 8 && distCm >= 6.0f && distCm <= 400.0f) {
            // Quy đổi góc về [-180°, +180°): 0° = Trước, âm = Trái, dương = Phải
            float deg = (float)angleQ6 / 64.0f + LIDAR_ANGLE_OFFSET;
            while (deg >= 360.0f) deg -= 360.0f;
            while (deg < 0.0f)    deg += 360.0f;
            if (deg >= 180.0f)    deg -= 360.0f;

            // Chia 360° thành đúng 4 vùng dễ hiểu
            if (deg >= -35.0f && deg <= 35.0f) {
                if (distCm < workFront) workFront = distCm;
            } else if (deg >= -120.0f && deg < -35.0f) {
                if (distCm < workLeft)  workLeft  = distCm;
            } else if (deg > 35.0f && deg <= 120.0f) {
                if (distCm < workRight) workRight = distCm;
            } else {
                if (distCm < workRear)  workRear  = distCm;
            }
            workPoints++;
        }

        lidarPktLen = 0;
    }

    // Tự khởi động lại LiDAR nếu quá 2 giây không nhận được vòng quét nào
    static unsigned long lastRestartMs = 0;
    if (millis() - lastLidarMs > 2000UL) {
        lidarOk = false;
        if (millis() - lastRestartMs > 3000UL) {
            lastRestartMs = millis();
            startLidarScan();
        }
    }
}

// ----------------------------------------------------------------------------
// 4. HỢP NHẤT CẢM BIẾN (SENSOR FUSION) & LUẬT TRÁNH VẬT CẢN IF / ELSE
// ----------------------------------------------------------------------------
static void updateAvoidance() {
    static unsigned long lastNavMs = 0;
    unsigned long now = millis();
    if (now - lastNavMs < 50UL) return; // Chạy đều 20 Hz (mỗi 50 ms)
    lastNavMs = now;

    // Quy đổi khoảng cách LiDAR từ tâm xe ra mép cản xe (cm)
    float lFront = max(0.0f, lidarFront - LIDAR_OFFSET_FRONT_CM);
    float lLeft  = max(0.0f, lidarLeft  - LIDAR_OFFSET_LEFT_CM);
    float lRight = max(0.0f, lidarRight - LIDAR_OFFSET_RIGHT_CM);
    float lRear  = max(0.0f, lidarRear  - LIDAR_OFFSET_REAR_CM);

    // Gộp dữ liệu: lấy giá trị NHỎ HƠN (an toàn hơn) giữa Siêu âm và LiDAR
    if (useLidar && lidarOk) {
        frontDist = min(usCenter, lFront);
        leftDist  = min(usLeft,   lLeft);
        rightDist = min(usRight,  lRight);
        rearDist  = lRear;
    } else {
        frontDist = usCenter;
        leftDist  = usLeft;
        rightDist = usRight;
        rearDist  = 200.0f;
    }

    // Nếu đang tạm dừng -> dừng ngay lập tức
    if (paused) {
        holdActionUntilMs = 0;
        sendUnoCmd("S");
        return;
    }

    // Nếu đang thực hiện dở 1 nhịp lùi/xoay ngắn (350 ms) thì giữ tiếp cho mượt
    if (now < holdActionUntilMs) {
        sendUnoCmd(currentCmd, currentPwm);
        return;
    }

    // --- LUẬT QUYẾT ĐỊNH TRÁNH VẬT CẢN (RẤT DỄ ĐỌC) ---
    if (frontDist < DIST_DANGER_CM) {
        // 1. Quá sát phía trước (< 20 cm): lùi nhẹ nếu sau thoáng, không thì xoay ngay
        if (rearDist > DIST_REAR_SAFE_CM) {
            holdActionUntilMs = now + 350UL;
            sendUnoCmd("B", SPEED_BACK);
        } else if (leftDist >= rightDist) {
            holdActionUntilMs = now + 350UL;
            sendUnoCmd("TL", SPEED_TURN);
        } else {
            holdActionUntilMs = now + 350UL;
            sendUnoCmd("TR", SPEED_TURN);
        }
    } else if (frontDist < DIST_AVOID_CM) {
        // 2. Có vật cản phía trước (< 50 cm): chọn bên rộng hơn để né
        bool leftIsWider = (leftDist >= rightDist);
        float widerDist  = leftIsWider ? leftDist : rightDist;

        if (widerDist > 35.0f) {
            // Bên hông rộng -> trượt ngang Mecanum né mượt qua vật cản
            sendUnoCmd(leftIsWider ? "L" : "R", SPEED_STRAFE);
        } else {
            // Hai bên đều hẹp -> xoay tại chỗ về phía rộng hơn để tìm lối thoát
            holdActionUntilMs = now + 350UL;
            sendUnoCmd(leftIsWider ? "TL" : "TR", SPEED_TURN);
        }
    } else if (leftDist < DIST_SIDE_CM && rightDist > 25.0f) {
        // 3. Đi sát tường bên trái quá -> trượt nhẹ sang phải
        sendUnoCmd("R", SPEED_STRAFE);
    } else if (rightDist < DIST_SIDE_CM && leftDist > 25.0f) {
        // 4. Đi sát tường bên phải quá -> trượt nhẹ sang trái
        sendUnoCmd("L", SPEED_STRAFE);
    } else {
        // 5. Đường trước thoáng -> tiến thẳng!
        sendUnoCmd("F", SPEED_FORWARD);
    }
}

// ----------------------------------------------------------------------------
// 5. PHÍM TẮT USB & IN LOG TRẠNG THÁI (5 HZ)
// ----------------------------------------------------------------------------
static void handleUsbAndLog() {
    while (Serial.available() > 0) {
        char ch = (char)Serial.read();
        if (ch == 'p' || ch == 'P') {
            paused = !paused;
            Serial.println(paused ? "[CMD] PAUSED" : "[CMD] RESUMED");
        } else if (ch == 's' || ch == 'S') {
            paused = true;
            sendUnoCmd("S");
            Serial.println("[CMD] STOP");
        } else if (ch == 'g' || ch == 'G') {
            paused = false;
            Serial.println("[CMD] GO");
        } else if (ch == 'l' || ch == 'L') {
            useLidar = !useLidar;
            Serial.println(useLidar ? "[CMD] LiDAR Fusion: ON" : "[CMD] LiDAR Fusion: OFF (US-Only)");
        } else if (ch == 'z' || ch == 'Z') {
            Serial1.println("Z");
            Serial.println("[CMD] Zero Uno Gyro Yaw");
        }
    }

    static unsigned long lastLogMs = 0;
    if (millis() - lastLogMs >= 200UL && Serial.availableForWrite() >= 80) {
        lastLogMs = millis();
        bool unoAlive = (lastUnoMs > 0) && (millis() - lastUnoMs < 1500UL);

        Serial.printf(
            "[%s] Cmd=%-2s | F=%.0f L=%.0f R=%.0f B=%.0fcm | US(%.0f,%.0f,%.0f) | LiDAR=%s(%s) | Uno=%s(Yaw=%.1f)\n",
            paused ? "PAUSE" : "GO",
            currentCmd,
            frontDist, leftDist, rightDist, rearDist,
            usLeft, usCenter, usRight,
            useLidar ? "ON" : "OFF",
            lidarOk  ? "OK" : "--",
            unoAlive ? "OK" : "NO",
            unoYaw
        );
    }
}

// ----------------------------------------------------------------------------
// 6. SETUP & LOOP CHÍNH
// ----------------------------------------------------------------------------
void setup() {
    Serial.begin(USB_BAUD);
    delay(400);

    Serial.println("====================================================");
    Serial.println("  ESP32-C6 Simple Brain (3x HC-SR04 + RPLiDAR C1)   ");
    Serial.println("====================================================");
    Serial.println("Phim tat: [p]=Pause [s]=Stop [g]=Go [l]=LiDAR [z]=ZeroYaw");

    // Cấu hình chân 3 cảm biến siêu âm
    pinMode(US_LEFT_TRIG,   OUTPUT); pinMode(US_LEFT_ECHO,   INPUT);
    pinMode(US_CENTER_TRIG, OUTPUT); pinMode(US_CENTER_ECHO, INPUT);
    pinMode(US_RIGHT_TRIG,  OUTPUT); pinMode(US_RIGHT_ECHO,  INPUT);

    // Mở UART1 giao tiếp với Arduino Uno
    Serial1.begin(LINK_BAUD, SERIAL_8N1, ESP_LINK_RX_PIN, ESP_LINK_TX_PIN);

    // Mở UART0 giao tiếp với RPLiDAR C1 (bộ đệm 4096 byte chống tràn khi đọc siêu âm)
    Serial0.setRxBufferSize(4096);
    Serial0.begin(LIDAR_BAUD, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);
    startLidarScan();
    lastLidarMs = millis();

    // Chờ nhẹ 1.5s cho Arduino Uno cân bằng Gyro xong rồi mới chạy
    delay(1500);
}

void loop() {
    updateLidar();         // 1. Đọc dữ liệu laser 360° -> 4 hướng
    updateUltrasonic();    // 2. Đọc lần lượt 1 siêu âm mỗi 35 ms
    updateUnoTelemetry();  // 3. Nhận góc Yaw từ Arduino Uno
    updateAvoidance();     // 4. Gộp cảm biến & gửi lệnh lái mỗi 50 ms
    handleUsbAndLog();     // 5. Nhận phím tắt & in log ra Serial Monitor
}
