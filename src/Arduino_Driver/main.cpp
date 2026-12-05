// ============================================================================
// src/Arduino_Driver/main.cpp - Bộ lái động cơ Arduino Uno (Bản Đơn Giản)
// ============================================================================
// Nhiệm vụ của Arduino Uno:
//   1. Nhận lệnh ASCII từ ESP32-C6 qua SoftwareSerial (D7 RX / D4 TX @ 19200)
//      hoặc gõ trực tiếp từ Serial Monitor USB để test nhanh:
//        F,<pwm>  : Tiến thẳng       | B,<pwm>  : Lùi thẳng
//        L,<pwm>  : Trượt ngang trái | R,<pwm>  : Trượt ngang phải
//        TL,<pwm> : Xoay tại chỗ trái| TR,<pwm> : Xoay tại chỗ phải
//        S        : Dừng xe          | Z        : Reset góc Gyro về 0°
//   2. Đọc trục Gyro Z của Grove IMU (ICM20600, I2C A4/A5) mỗi 10 ms để giữ
//      xe chạy thẳng không bị lệch hướng (bộ điều khiển P đơn giản).
//   3. Watchdog an toàn 600 ms: nếu mất kết nối từ ESP32 -> tự dừng 4 bánh.
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <SoftwareSerial.h>
#include <stdlib.h>
#include <string.h>

#include "ICM20600.h"
#include "MecanumCar_v2.h"
#include "Config.h"

// Đối tượng phần cứng
static mecanumCar     car(CAR_SDA_PIN, CAR_SCL_PIN);
static SoftwareSerial espSerial(UNO_LINK_RX_PIN, UNO_LINK_TX_PIN);
static ICM20600       icmHigh(true);    // Địa chỉ mặc định 0x69
static ICM20600       icmLow(false);    // Địa chỉ dự phòng 0x68
static ICM20600*      icm = nullptr;

// Biến trạng thái Gyro Z (tính góc xoay yaw)
static bool  gyroReady   = false;
static float gyroBiasDps = 0.0f;
static float currentYaw  = 0.0f;        // Góc hiện tại (-180..+180 độ, + là xoay trái)
static float targetYaw   = 0.0f;        // Góc mục tiêu để giữ thẳng

// Biến lệnh chuyển động hiện tại
static int           cmdVx          = 0;     // + tiến, - lùi
static int           cmdVy          = 0;     // + trượt phải, - trượt trái
static int           cmdOmega       = 0;     // + xoay trái, - xoay phải
static bool          holdHeading    = false; // true khi đang chạy thẳng/ngang
static bool          lastCmdFromEsp = false;
static unsigned long lastEspCmdMs   = 0;

// Bộ đệm nhận chuỗi lệnh UART (tách riêng cho ESP32 và USB)
static char    espBuf[32];
static uint8_t espLen = 0;
static char    usbBuf[32];
static uint8_t usbLen = 0;

// ----------------------------------------------------------------------------
// 1. HÀM TOÁN HỌC & ĐIỀU KHIỂN 4 BÁNH MECANUM
// ----------------------------------------------------------------------------
static float wrapAngle180(float deg) {
    while (deg > 180.0f)  deg -= 360.0f;
    while (deg <= -180.0f) deg += 360.0f;
    return deg;
}

// Trộn vận tốc (vx, vy, omega) ra 4 bánh Mecanum
static void driveMecanum(int vx, int vy, int omega) {
    int ul = vx + vy - omega;   // Trước - Trái
    int ll = vx - vy - omega;   // Sau   - Trái
    int ur = vx - vy + omega;   // Trước - Phải
    int lr = vx + vy + omega;   // Sau   - Phải

    // Nếu bánh nào vượt quá 255 thì thu nhỏ đều cả 4 bánh theo tỷ lệ
    int maxVal = max(max(abs(ul), abs(ll)), max(abs(ur), abs(lr)));
    if (maxVal > 255) {
        ul = (int)((long)ul * 255L / maxVal);
        ll = (int)((long)ll * 255L / maxVal);
        ur = (int)((long)ur * 255L / maxVal);
        lr = (int)((long)lr * 255L / maxVal);
    }

    car.Motor_Upper_L(ul >= 0, abs(ul));
    car.Motor_Lower_L(ll >= 0, abs(ll));
    car.Motor_Upper_R(ur >= 0, abs(ur));
    car.Motor_Lower_R(lr >= 0, abs(lr));
}

static void stopAll() {
    cmdVx = 0;
    cmdVy = 0;
    cmdOmega = 0;
    holdHeading = false;
    car.Stop();
}

// ----------------------------------------------------------------------------
// 2. KHỞI TẠO & CẬP NHẬT GYRO Z (CHỈ DÙNG ICM20600, BỎ TỪ KẾ CHO ĐƠN GIẢN)
// ----------------------------------------------------------------------------
static bool i2cExists(uint8_t addr) {
    Wire.beginTransmission(addr);
    return (Wire.endTransmission() == 0);
}

static void initGyro() {
    Wire.begin();
    Wire.setClock(400000UL);

    if (i2cExists(ICM20600_I2C_ADDR2))      icm = &icmHigh;
    else if (i2cExists(ICM20600_I2C_ADDR1)) icm = &icmLow;
    else {
        gyroReady = false;
        return;
    }

    icm->initialize();
    icm->setPowerMode(ICM_6AXIS_LOW_NOISE);
    icm->setGyroScaleRange(RANGE_500_DPS);         // 65.536 LSB / (deg/s)
    icm->setGyroOutputDataRate(GYRO_RATE_1K_BW_41);
    delay(50);

    // Đo độ lệch tĩnh (bias) trong ~1 giây lúc xe đứng yên
    float sum = 0.0f;
    for (int i = 0; i < 200; i++) {
        sum += ((float)icm->getRawGyroscopeZ() / 65.536f) * GYRO_Z_SIGN;
        delay(5);
    }
    gyroBiasDps = sum / 200.0f;
    currentYaw  = 0.0f;
    targetYaw   = 0.0f;
    gyroReady   = true;
}

// Đọc tốc độ xoay và tích phân thành góc yaw (gọi mỗi 10 ms)
static void updateGyro(float dtSec) {
    if (!gyroReady) return;

    float gz = ((float)icm->getRawGyroscopeZ() / 65.536f) * GYRO_Z_SIGN - gyroBiasDps;
    // Bỏ qua nhiễu nhỏ hơn 0.3 độ/giây khi xe đứng yên
    if (fabsf(gz) < 0.3f) gz = 0.0f;

    currentYaw = wrapAngle180(currentYaw + gz * dtSec);
}

// ----------------------------------------------------------------------------
// 3. GIẢI MÃ LỆNH ASCII (DÙNG CHUNG CHO CẢ ESP32 VÀ USB SERIAL MONITOR)
// ----------------------------------------------------------------------------
static void handleCommand(char* line, bool fromEsp) {
    char* cmd = strtok(line, ", \t\r\n");
    if (cmd == nullptr) return;
    char* arg = strtok(nullptr, ", \t\r\n");

    int pwm = (arg != nullptr) ? constrain(atoi(arg), 0, 255) : 95;

    if (fromEsp) {
        lastEspCmdMs   = millis();
        lastCmdFromEsp = true;
    } else {
        lastCmdFromEsp = false;
    }

    if (strcasecmp(cmd, "F") == 0) {
        if (!holdHeading) targetYaw = currentYaw;   // Khóa hướng thẳng hiện tại
        cmdVx = pwm;  cmdVy = 0;    cmdOmega = 0;   holdHeading = true;
    } else if (strcasecmp(cmd, "B") == 0) {
        if (!holdHeading) targetYaw = currentYaw;
        cmdVx = -pwm; cmdVy = 0;    cmdOmega = 0;   holdHeading = true;
    } else if (strcasecmp(cmd, "L") == 0) {
        if (!holdHeading) targetYaw = currentYaw;
        cmdVx = 0;    cmdVy = -pwm; cmdOmega = 0;   holdHeading = true;
    } else if (strcasecmp(cmd, "R") == 0) {
        if (!holdHeading) targetYaw = currentYaw;
        cmdVx = 0;    cmdVy = pwm;  cmdOmega = 0;   holdHeading = true;
    } else if (strcasecmp(cmd, "TL") == 0) {
        cmdVx = 0;    cmdVy = 0;    cmdOmega = pwm;  holdHeading = false;
    } else if (strcasecmp(cmd, "TR") == 0) {
        cmdVx = 0;    cmdVy = 0;    cmdOmega = -pwm; holdHeading = false;
    } else if (strcasecmp(cmd, "S") == 0) {
        stopAll();
    } else if (strcasecmp(cmd, "Z") == 0) {
        currentYaw = 0.0f;
        targetYaw  = 0.0f;
    }
}

// Hàm đọc từng dòng từ một cổng Stream (ESP32 hoặc USB)
static void readLineFrom(Stream& port, char* buf, uint8_t& len, uint8_t maxLen, bool fromEsp) {
    while (port.available() > 0) {
        char ch = (char)port.read();
        if (ch == '\n' || ch == '\r') {
            if (len > 0) {
                buf[len] = '\0';
                handleCommand(buf, fromEsp);
                len = 0;
            }
        } else if (len < maxLen - 1) {
            buf[len++] = ch;
        } else {
            len = 0; // Quá dài -> bỏ dòng lỗi
        }
    }
}

// ----------------------------------------------------------------------------
// 4. SETUP & LOOP CHÍNH
// ----------------------------------------------------------------------------
void setup() {
    Serial.begin(USB_BAUD);
    espSerial.begin(LINK_BAUD);

    car.Init();
    car.Stop();

    Serial.println(F("Arduino Uno Simple Driver: Giu xe dung yen 1s de can bang Gyro..."));
    initGyro();
    Serial.print(F("Gyro ready: "));
    Serial.println(gyroReady ? F("YES") : F("NO (chay khong IMU)"));
    Serial.println(F("Lenh test USB: F/B/L/R/TL/TR <pwm>, S, Z"));
}

void loop() {
    // 1. Đọc lệnh từ ESP32-C6 và từ USB Serial Monitor
    readLineFrom(espSerial, espBuf, espLen, sizeof(espBuf), true);
    readLineFrom(Serial,    usbBuf, usbLen, sizeof(usbBuf), false);

    // 2. Watchdog an toàn: nếu đang chạy theo ESP32 mà mất tín hiệu > 600ms -> dừng xe
    bool isMoving = (cmdVx != 0 || cmdVy != 0 || cmdOmega != 0);
    if (lastCmdFromEsp && isMoving && (millis() - lastEspCmdMs > UNO_WATCHDOG_MS)) {
        stopAll();
    }

    // 3. Vòng điều khiển 100 Hz (mỗi 10 ms): cập nhật Gyro + chạy động cơ
    static unsigned long lastCtrlUs = micros();
    unsigned long nowUs = micros();
    if (nowUs - lastCtrlUs >= 10000UL) {
        float dtSec = (float)(nowUs - lastCtrlUs) * 1e-6f;
        lastCtrlUs  = nowUs;

        updateGyro(dtSec);

        if (isMoving) {
            int omegaOut = cmdOmega;
            // Nếu đang đi thẳng / đi ngang và có Gyro -> tự bù lái nhẹ để không bị lệch
            if (holdHeading && gyroReady) {
                float err = wrapAngle180(targetYaw - currentYaw);
                omegaOut = constrain((int)(err * HEADING_KP), -HEADING_MAX_CORR, HEADING_MAX_CORR);
            }
            driveMecanum(cmdVx, cmdVy, omegaOut);
        }
    }

    // 4. Gửi góc Yaw về ESP32-C6 mỗi 200 ms (5 Hz) để ESP32 biết Uno đang sống
    static unsigned long lastSendMs = 0;
    if (millis() - lastSendMs >= 200UL) {
        lastSendMs = millis();
        espSerial.print(F("Y,"));
        espSerial.println(currentYaw, 1);
    }
}
