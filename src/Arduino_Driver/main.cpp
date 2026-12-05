// ============================================================================
// src/Arduino_Driver/main.cpp - Bộ lái động cơ Arduino Uno (Chạy Thuần)
// ============================================================================
// Nhiệm vụ:
//   1. Nhận lệnh từ ESP32-C6 qua SoftwareSerial (D7 RX / D4 TX @ 19200):
//        F,<pwm>  : Tiến thẳng        | B,<pwm>  : Lùi thẳng
//        L,<pwm>  : Trượt ngang trái  | R,<pwm>  : Trượt ngang phải
//        TL,<pwm> : Xoay tại chỗ trái | TR,<pwm> : Xoay tại chỗ phải
//        S        : Dừng xe
//   2. Đọc Gyro Z (ICM20600, I2C A4/A5) mỗi 10 ms để giữ thẳng hướng.
//   3. Watchdog an toàn 600 ms: mất tín hiệu từ ESP32 -> tự dừng 4 bánh.
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <SoftwareSerial.h>
#include <stdlib.h>
#include <string.h>

#include "ICM20600.h"
#include "MecanumCar_v2.h"
#include "Config.h"

// Phần cứng
static mecanumCar     car(CAR_SDA_PIN, CAR_SCL_PIN);
static SoftwareSerial espSerial(UNO_LINK_RX_PIN, UNO_LINK_TX_PIN);
static ICM20600       icmHigh(true);    // Địa chỉ mặc định 0x69
static ICM20600       icmLow(false);    // Địa chỉ dự phòng 0x68
static ICM20600*      icm = nullptr;

// Trạng thái Gyro Z
static bool  gyroReady   = false;
static float gyroBiasDps = 0.0f;
static float currentYaw  = 0.0f;        // Góc hiện tại (-180..+180 độ, + là xoay trái)
static float targetYaw   = 0.0f;        // Góc mục tiêu để giữ thẳng

// Trạng thái lệnh vận tốc hiện tại
static int           cmdVx        = 0;     // + tiến, - lùi
static int           cmdVy        = 0;     // + trượt phải, - trượt trái
static int           cmdOmega     = 0;     // + xoay trái, - xoay phải
static bool          holdHeading  = false; // true khi đi thẳng / trượt ngang
static unsigned long lastCmdMs    = 0;

// Bộ đệm nhận chuỗi lệnh từ ESP32-C6
static char    rxBuf[32];
static uint8_t rxLen = 0;

// ----------------------------------------------------------------------------
// 1. ĐIỀU KHIỂN 4 BÁNH MECANUM
// ----------------------------------------------------------------------------
static float wrapAngle180(float deg) {
    while (deg > 180.0f)  deg -= 360.0f;
    while (deg <= -180.0f) deg += 360.0f;
    return deg;
}

static void driveMecanum(int vx, int vy, int omega) {
    int ul = vx + vy - omega;   // Trước - Trái
    int ll = vx - vy - omega;   // Sau   - Trái
    int ur = vx - vy + omega;   // Trước - Phải
    int lr = vx + vy + omega;   // Sau   - Phải

    // Thu nhỏ đều 4 bánh nếu có bánh vượt quá 255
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
// 2. KHỞI TẠO & CẬP NHẬT GYRO Z (ICM20600)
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

static void updateGyro(float dtSec) {
    if (!gyroReady) return;

    float gz = ((float)icm->getRawGyroscopeZ() / 65.536f) * GYRO_Z_SIGN - gyroBiasDps;
    if (fabsf(gz) < 0.3f) gz = 0.0f;

    currentYaw = wrapAngle180(currentYaw + gz * dtSec);
}

// ----------------------------------------------------------------------------
// 3. NHẬN & GIẢI MÃ LỆNH TỪ ESP32-C6
// ----------------------------------------------------------------------------
static void handleCommand(char* line) {
    char* cmd = strtok(line, ", \t\r\n");
    if (cmd == nullptr) return;
    char* arg = strtok(nullptr, ", \t\r\n");

    int pwm   = (arg != nullptr) ? constrain(atoi(arg), 0, 255) : 95;
    lastCmdMs = millis();

    if (strcmp(cmd, "F") == 0) {
        if (!holdHeading) targetYaw = currentYaw;   // Khóa hướng thẳng hiện tại
        cmdVx = pwm;  cmdVy = 0;    cmdOmega = 0;   holdHeading = true;
    } else if (strcmp(cmd, "B") == 0) {
        if (!holdHeading) targetYaw = currentYaw;
        cmdVx = -pwm; cmdVy = 0;    cmdOmega = 0;   holdHeading = true;
    } else if (strcmp(cmd, "L") == 0) {
        if (!holdHeading) targetYaw = currentYaw;
        cmdVx = 0;    cmdVy = -pwm; cmdOmega = 0;   holdHeading = true;
    } else if (strcmp(cmd, "R") == 0) {
        if (!holdHeading) targetYaw = currentYaw;
        cmdVx = 0;    cmdVy = pwm;  cmdOmega = 0;   holdHeading = true;
    } else if (strcmp(cmd, "TL") == 0) {
        cmdVx = 0;    cmdVy = 0;    cmdOmega = pwm;  holdHeading = false;
    } else if (strcmp(cmd, "TR") == 0) {
        cmdVx = 0;    cmdVy = 0;    cmdOmega = -pwm; holdHeading = false;
    } else if (strcmp(cmd, "S") == 0) {
        stopAll();
    }
}

static void readEspCommands() {
    while (espSerial.available() > 0) {
        char ch = (char)espSerial.read();
        if (ch == '\n' || ch == '\r') {
            if (rxLen > 0) {
                rxBuf[rxLen] = '\0';
                handleCommand(rxBuf);
                rxLen = 0;
            }
        } else if (rxLen < sizeof(rxBuf) - 1) {
            rxBuf[rxLen++] = ch;
        } else {
            rxLen = 0;
        }
    }
}

// ----------------------------------------------------------------------------
// 4. SETUP & LOOP CHÍNH
// ----------------------------------------------------------------------------
void setup() {
    espSerial.begin(LINK_BAUD);
    car.Init();
    car.Stop();
    initGyro();
}

void loop() {
    // 1. Đọc lệnh mới từ ESP32-C6
    readEspCommands();

    // 2. Watchdog an toàn: quá 600 ms không có lệnh từ ESP32 -> dừng xe
    bool isMoving = (cmdVx != 0 || cmdVy != 0 || cmdOmega != 0);
    if (isMoving && (millis() - lastCmdMs > UNO_WATCHDOG_MS)) {
        stopAll();
    }

    // 3. Vòng điều khiển 100 Hz (mỗi 10 ms): cập nhật Gyro + chạy 4 bánh
    static unsigned long lastCtrlUs = micros();
    unsigned long nowUs = micros();
    if (nowUs - lastCtrlUs >= 10000UL) {
        float dtSec = (float)(nowUs - lastCtrlUs) * 1e-6f;
        lastCtrlUs  = nowUs;

        updateGyro(dtSec);

        if (isMoving) {
            int omegaOut = cmdOmega;
            if (holdHeading && gyroReady) {
                float err = wrapAngle180(targetYaw - currentYaw);
                omegaOut  = constrain((int)(err * HEADING_KP), -HEADING_MAX_CORR, HEADING_MAX_CORR);
            }
            driveMecanum(cmdVx, cmdVy, omegaOut);
        }
    }
}
