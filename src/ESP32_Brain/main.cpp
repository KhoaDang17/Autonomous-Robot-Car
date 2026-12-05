// ============================================================================
// src/ESP32_Brain/main.cpp - Bộ não ESP32-C6 (Chạy Tự Hành Thuần)
// ============================================================================
// Luồng chạy tuần tự trong loop():
//   1. updateLidar()      : Đọc RPLiDAR C1 (UART0) -> gom thành 4 hướng.
//   2. updateUltrasonic() : Mỗi 35 ms đọc lần lượt 1 siêu âm + lọc trung vị 3 mẫu.
//   3. updateAvoidance()  : Mỗi 50 ms gộp Siêu âm + LiDAR bằng min(),
//                           dùng if/else chọn hướng và gửi lệnh xuống Uno.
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

// Trạng thái lệnh đang gửi xuống Arduino Uno
static const char*   currentCmd        = "S";
static int           currentPwm        = 0;
static unsigned long holdActionUntilMs = 0;  // Giữ nhịp lùi/xoay ngắn cho mượt

// ----------------------------------------------------------------------------
// 1. GỬI LỆNH XUỐNG ARDUINO UNO (UART1: RX=4, TX=5 @ 19200)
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

// ----------------------------------------------------------------------------
// 2. ĐỌC 3 CẢM BIẾN SIÊU ÂM HC-SR04 (MỖI 35 MS ĐỌC 1 CON + LỌC TRUNG VỊ 3 MẪU)
// ----------------------------------------------------------------------------
// Lọc trung vị 3 số (Median-3): sắp xếp 3 số rồi lấy số ở GIỮA để loại nhiễu đột biến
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
    while (Serial0.available() > 0) Serial0.read();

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

        // Kiểm tra 3 bit đồng bộ của gói 5 byte RPLiDAR: S != !S và C == 1
        bool s  = (lidarPkt[0] & 0x01) != 0;
        bool ns = (lidarPkt[0] & 0x02) != 0;
        bool c  = (lidarPkt[1] & 0x01) != 0;

        if ((s == ns) || !c) {
            memmove(lidarPkt, lidarPkt + 1, 4);
            lidarPktLen = 4;
            continue;
        }

        // Bắt đầu vòng 360° mới -> chốt khoảng cách nhỏ nhất của 4 hướng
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
            // Đổi góc về [-180°, +180°): 0° = Trước, âm = Trái, dương = Phải
            float deg = (float)angleQ6 / 64.0f + LIDAR_ANGLE_OFFSET;
            while (deg >= 360.0f) deg -= 360.0f;
            while (deg < 0.0f)    deg += 360.0f;
            if (deg >= 180.0f)    deg -= 360.0f;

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

    // Tự khởi động lại LiDAR nếu quá 2 giây không có dữ liệu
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
// 4. HỢP NHẤT CẢM BIẾN & TRÁNH VẬT CẢN IF / ELSE (20 HZ)
// ----------------------------------------------------------------------------
static void updateAvoidance() {
    static unsigned long lastNavMs = 0;
    unsigned long now = millis();
    if (now - lastNavMs < 50UL) return;
    lastNavMs = now;

    // Quy đổi khoảng cách LiDAR từ tâm xe ra mép cản xe (cm)
    float lFront = max(0.0f, lidarFront - LIDAR_OFFSET_FRONT_CM);
    float lLeft  = max(0.0f, lidarLeft  - LIDAR_OFFSET_LEFT_CM);
    float lRight = max(0.0f, lidarRight - LIDAR_OFFSET_RIGHT_CM);
    float lRear  = max(0.0f, lidarRear  - LIDAR_OFFSET_REAR_CM);

    // Gộp dữ liệu: lấy khoảng cách NHỎ HƠN giữa Siêu âm và LiDAR
    float frontDist = lidarOk ? min(usCenter, lFront) : usCenter;
    float leftDist  = lidarOk ? min(usLeft,   lLeft)  : usLeft;
    float rightDist = lidarOk ? min(usRight,  lRight) : usRight;
    float rearDist  = lidarOk ? lRear                 : 200.0f;

    // Giữ nốt nhịp lùi/xoay ngắn (350 ms) để xe không bị giật
    if (now < holdActionUntilMs) {
        sendUnoCmd(currentCmd, currentPwm);
        return;
    }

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
        // 2. Có vật cản phía trước (< 50 cm): né về phía rộng hơn
        bool  leftIsWider = (leftDist >= rightDist);
        float widerDist   = leftIsWider ? leftDist : rightDist;

        if (widerDist > 35.0f) {
            sendUnoCmd(leftIsWider ? "L" : "R", SPEED_STRAFE);
        } else {
            holdActionUntilMs = now + 350UL;
            sendUnoCmd(leftIsWider ? "TL" : "TR", SPEED_TURN);
        }
    } else if (leftDist < DIST_SIDE_CM && rightDist > 25.0f) {
        // 3. Quá sát tường trái -> trượt nhẹ sang phải
        sendUnoCmd("R", SPEED_STRAFE);
    } else if (rightDist < DIST_SIDE_CM && leftDist > 25.0f) {
        // 4. Quá sát tường phải -> trượt nhẹ sang trái
        sendUnoCmd("L", SPEED_STRAFE);
    } else {
        // 5. Đường thoáng -> chạy thẳng
        sendUnoCmd("F", SPEED_FORWARD);
    }
}

// ----------------------------------------------------------------------------
// 5. SETUP & LOOP CHÍNH
// ----------------------------------------------------------------------------
void setup() {
    // Cấu hình chân 3 cảm biến siêu âm
    pinMode(US_LEFT_TRIG,   OUTPUT); pinMode(US_LEFT_ECHO,   INPUT);
    pinMode(US_CENTER_TRIG, OUTPUT); pinMode(US_CENTER_ECHO, INPUT);
    pinMode(US_RIGHT_TRIG,  OUTPUT); pinMode(US_RIGHT_ECHO,  INPUT);

    // Mở UART1 gửi lệnh xuống Arduino Uno
    Serial1.begin(LINK_BAUD, SERIAL_8N1, ESP_LINK_RX_PIN, ESP_LINK_TX_PIN);

    // Mở UART0 nhận dữ liệu RPLiDAR C1 (bộ đệm 4096 byte chống tràn)
    Serial0.setRxBufferSize(4096);
    Serial0.begin(LIDAR_BAUD, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);
    startLidarScan();
    lastLidarMs = millis();

    // Chờ 1.5s cho Arduino Uno cân bằng Gyro xong rồi mới bắt đầu chạy
    delay(1500);
}

void loop() {
    updateLidar();       // 1. Đọc LiDAR 360° -> 4 hướng
    updateUltrasonic();  // 2. Đọc lần lượt 1 siêu âm mỗi 35 ms (có lọc trung vị)
    updateAvoidance();   // 3. Gộp cảm biến & gửi lệnh lái mỗi 50 ms
}
