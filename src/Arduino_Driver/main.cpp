#include <Arduino.h>
#include <Wire.h>
#include <stdlib.h>
#include <string.h>

#include "ArduinoPinConfig.h"
#include "CarMotion.h"
#include "ImuHeading.h"

// ============================================================================
// RUN MODE SELECTOR (CHANGE ACTIVE_RUN_MODE AND RE-UPLOAD AS NEEDED)
// ============================================================================
#define MODE_IMU_CALIBRATE 1  // Motors OFF: spin car 360 deg by hand to get AK09918 min/max
#define MODE_DEMO_LOOP     2  // Repeats closed-loop demo sequence continuously
#define MODE_SERIAL_TEST   3  // Interactive Serial Monitor command prompt

#ifndef ACTIVE_RUN_MODE
#define ACTIVE_RUN_MODE    MODE_DEMO_LOOP
#endif

// ============================================================================
// DEFAULT TEST PARAMETERS
// ============================================================================
constexpr uint8_t       DEFAULT_TEST_PWM = 100;
constexpr float         DEMO_DIST_CM     = 30.0f;
constexpr float         DEMO_ROTATE_DEG  = 90.0f;
constexpr unsigned long STEP_PAUSE_MS    = 800;
constexpr unsigned long CYCLE_PAUSE_MS   = 3000;

static void printImuSnapshot() {
    ImuState st = getImuState();
    Serial.print(F("IMU ready="));
    Serial.print(st.imu_ready ? F("YES") : F("NO"));
    Serial.print(F(" | Yaw="));
    Serial.print(st.yaw_deg, 1);
    Serial.print(F(" deg | Gz="));
    Serial.print(st.gyro_z_dps, 1);
    Serial.print(F(" dps | MagYaw="));
    Serial.print(st.mag_yaw_deg, 1);
    Serial.print(F(" deg | B_xy="));
    Serial.print(st.mag_field_ut, 1);
    Serial.print(F(" uT | Clean="));
    Serial.println(st.mag_clean ? F("YES") : F("NO"));
}

// Keep the IMU filter running cleanly during idle pauses between moves
static void pauseWithImuTracking(unsigned long pause_ms) {
    unsigned long start_ms = millis();
    unsigned long prev_us  = micros();
    while (millis() - start_ms < pause_ms) {
        unsigned long now_us = micros();
        if (now_us - prev_us >= CONTROL_LOOP_PERIOD_US) {
            float dt = static_cast<float>(now_us - prev_us) * 1e-6f;
            prev_us = now_us;
            updateImuHeading(dt);
        }
    }
}

static void runTargetDemoStep(const char* label, float target, const char* unit,
                              void (*move_fn)(float, uint8_t)) {
    Serial.print(F("  -> "));
    Serial.print(label);
    Serial.print(F(" ("));
    Serial.print(target, 1);
    Serial.print(F(" "));
    Serial.print(unit);
    Serial.print(F(", pwm="));
    Serial.print(DEFAULT_TEST_PWM);
    Serial.print(F(") | start_yaw="));
    Serial.print(getImuState().yaw_deg, 1);

    move_fn(target, DEFAULT_TEST_PWM);

    Serial.print(F(" -> end_yaw="));
    Serial.println(getImuState().yaw_deg, 1);
    pauseWithImuTracking(STEP_PAUSE_MS);
}

static void executeDemoCycle() {
    Serial.println(F("\n[Demo Cycle] Starting IMU-assisted Mecanum moves..."));
    runTargetDemoStep("Move Forward",  DEMO_DIST_CM,    "cm",  moveForwardCm);
    runTargetDemoStep("Move Backward", DEMO_DIST_CM,    "cm",  moveBackwardCm);
    runTargetDemoStep("Strafe Right",  DEMO_DIST_CM,    "cm",  strafeRightCm);
    runTargetDemoStep("Strafe Left",   DEMO_DIST_CM,    "cm",  strafeLeftCm);
    runTargetDemoStep("Rotate Right",  DEMO_ROTATE_DEG, "deg", rotateRightDeg);
    runTargetDemoStep("Rotate Left",   DEMO_ROTATE_DEG, "deg", rotateLeftDeg);
    stopCar();
    Serial.println(F("[Demo Cycle] Complete."));
}

// ============================================================================
// MODE 1: IMU CALIBRATION HELPER (HAND-SPIN 360 DEG)
// ============================================================================
#if ACTIVE_RUN_MODE == MODE_IMU_CALIBRATE
static float mx_min =  9999.0f;
static float mx_max = -9999.0f;
static float my_min =  9999.0f;
static float my_max = -9999.0f;
static unsigned long last_print_ms   = 0;
static unsigned long last_summary_ms = 0;

static void runCalibrateLoop() {
    static unsigned long prev_us = micros();
    unsigned long now_us = micros();
    if (now_us - prev_us < CONTROL_LOOP_PERIOD_US) {
        return;
    }
    float dt = static_cast<float>(now_us - prev_us) * 1e-6f;
    prev_us = now_us;

    ImuState st = updateImuHeading(dt);
    if (st.mag_raw_x_ut != 0.0f || st.mag_raw_y_ut != 0.0f) {
        if (st.mag_raw_x_ut < mx_min) mx_min = st.mag_raw_x_ut;
        if (st.mag_raw_x_ut > mx_max) mx_max = st.mag_raw_x_ut;
        if (st.mag_raw_y_ut < my_min) my_min = st.mag_raw_y_ut;
        if (st.mag_raw_y_ut > my_max) my_max = st.mag_raw_y_ut;
    }

    unsigned long now_ms = millis();
    if (now_ms - last_print_ms >= 250UL) {
        last_print_ms = now_ms;
        Serial.print(F("Gz="));     Serial.print(st.gyro_z_dps, 1);
        Serial.print(F(" | Yaw=")); Serial.print(st.yaw_deg, 1);
        Serial.print(F(" | mx="));  Serial.print(st.mag_raw_x_ut, 1);
        Serial.print(F(" my="));    Serial.print(st.mag_raw_y_ut, 1);
        Serial.print(F(" | MagYaw=")); Serial.println(st.mag_yaw_deg, 1);
    }

    if (now_ms - last_summary_ms >= 2500UL && mx_max > mx_min && my_max > my_min) {
        last_summary_ms = now_ms;
        float ox = 0.5f * (mx_max + mx_min);
        float oy = 0.5f * (my_max + my_min);
        float rx = 0.5f * (mx_max - mx_min);
        float ry = 0.5f * (my_max - my_min);
        float bref = 0.5f * (rx + ry);

        Serial.println(F("\n--- Paste into include/ArduinoPinConfig.h after spinning 360 deg ---"));
        Serial.println(F("#define MAG_CALIBRATED           1"));
        Serial.print(F("#define MAG_OFFSET_X_UT          ")); Serial.print(ox, 2);   Serial.println(F("f"));
        Serial.print(F("#define MAG_OFFSET_Y_UT          ")); Serial.print(oy, 2);   Serial.println(F("f"));
        Serial.print(F("#define MAG_RADIUS_X_UT          ")); Serial.print(rx, 2);   Serial.println(F("f"));
        Serial.print(F("#define MAG_RADIUS_Y_UT          ")); Serial.print(ry, 2);   Serial.println(F("f"));
        Serial.print(F("#define MAG_REF_FIELD_UT         ")); Serial.print(bref, 2); Serial.println(F("f\n"));
    }
}
#endif

// ============================================================================
// MODE 3: INTERACTIVE SERIAL COMMAND PARSER
// ============================================================================
#if ACTIVE_RUN_MODE == MODE_SERIAL_TEST
static char   cmd_buf[40];
static size_t cmd_len = 0;

static void printSerialHelp() {
    Serial.println(F("\nCommands (newline terminated):"));
    Serial.println(F("  F/B/SR/SL <cm> <pwm>    : Distance move with IMU heading hold"));
    Serial.println(F("  TR/TL <deg> <pwm>       : Closed-loop IMU rotation"));
    Serial.println(F("  FT/BT/SRT/SLT <ms> <pwm>: Timed move with IMU heading hold"));
    Serial.println(F("  TRT/TLT <ms> <pwm>      : Timed rotation"));
    Serial.println(F("  IMU | ZERO | DEMO | STOP | HELP"));
}

static uint8_t parsePwmArg(const char* tok) {
    if (tok == nullptr) {
        return DEFAULT_TEST_PWM;
    }
    int v = atoi(tok);
    return static_cast<uint8_t>(constrain(v, 0, 255));
}

static void handleSerialLine(char* line) {
    char* cmd  = strtok(line, " \t\r\n");
    if (cmd == nullptr) return;
    char* arg1 = strtok(nullptr, " \t\r\n");
    char* arg2 = strtok(nullptr, " \t\r\n");

    float val = (arg1 != nullptr) ? static_cast<float>(atof(arg1)) : 0.0f;
    unsigned long ms = (arg1 != nullptr) ? static_cast<unsigned long>(atol(arg1)) : 0UL;
    uint8_t pwm = parsePwmArg(arg2);

    if      (strcasecmp(cmd, "F")   == 0) moveForwardCm(val, pwm);
    else if (strcasecmp(cmd, "B")   == 0) moveBackwardCm(val, pwm);
    else if (strcasecmp(cmd, "SR")  == 0) strafeRightCm(val, pwm);
    else if (strcasecmp(cmd, "SL")  == 0) strafeLeftCm(val, pwm);
    else if (strcasecmp(cmd, "TR")  == 0) rotateRightDeg(val, pwm);
    else if (strcasecmp(cmd, "TL")  == 0) rotateLeftDeg(val, pwm);
    else if (strcasecmp(cmd, "FT")  == 0) moveForwardForMs(ms, pwm);
    else if (strcasecmp(cmd, "BT")  == 0) moveBackwardForMs(ms, pwm);
    else if (strcasecmp(cmd, "SRT") == 0) strafeRightForMs(ms, pwm);
    else if (strcasecmp(cmd, "SLT") == 0) strafeLeftForMs(ms, pwm);
    else if (strcasecmp(cmd, "TRT") == 0) rotateRightForMs(ms, pwm);
    else if (strcasecmp(cmd, "TLT") == 0) rotateLeftForMs(ms, pwm);
    else if (strcasecmp(cmd, "IMU") == 0) { printImuSnapshot(); return; }
    else if (strcasecmp(cmd, "ZERO")== 0) { resetImuYaw(0.0f); Serial.println(F("Yaw reset to 0.0")); return; }
    else if (strcasecmp(cmd, "DEMO")== 0) { executeDemoCycle(); return; }
    else if (strcasecmp(cmd, "STOP")== 0) { stopCar(); Serial.println(F("Stopped.")); return; }
    else if (strcasecmp(cmd, "HELP")== 0) { printSerialHelp(); return; }
    else { Serial.println(F("Unknown command. Type HELP.")); return; }

    Serial.print(F("Done. "));
    printImuSnapshot();
}

static void runSerialLoop() {
    static unsigned long prev_us = micros();
    unsigned long now_us = micros();
    if (now_us - prev_us >= CONTROL_LOOP_PERIOD_US) {
        float dt = static_cast<float>(now_us - prev_us) * 1e-6f;
        prev_us = now_us;
        updateImuHeading(dt);
    }

    while (Serial.available() > 0) {
        char ch = static_cast<char>(Serial.read());
        if (ch == '\n' || ch == '\r') {
            if (cmd_len > 0) {
                cmd_buf[cmd_len] = '\0';
                handleSerialLine(cmd_buf);
                cmd_len = 0;
            }
        } else if (cmd_len < sizeof(cmd_buf) - 1) {
            cmd_buf[cmd_len++] = ch;
        }
    }
}
#endif

// ============================================================================
// ARDUINO SETUP & LOOP
// ============================================================================
void setup() {
    Serial.begin(ARDUINO_SERIAL_BAUD);
    Serial.println(F("=================================================="));
    Serial.println(F("  Arduino Uno Mecanum Car + Grove IMU 9-DOF       "));
    Serial.println(F("=================================================="));
    Serial.println(F("Keep car still for ~2.5s (driver + Gyro Z bias calibration)..."));

    initCarMotion();
    printImuSnapshot();

    if (!isCarImuReady()) {
        Serial.println(F("WARNING: Grove IMU not detected on A4/A5 -> Open-loop fallback active."));
    } else if (!MAG_CALIBRATED) {
        Serial.println(F("NOTE: MAG_CALIBRATED=0 -> Running Gyro Z only. Run MODE_IMU_CALIBRATE to calibrate AK09918."));
    }

#if ACTIVE_RUN_MODE == MODE_IMU_CALIBRATE
    Serial.println(F("\n[MODE_IMU_CALIBRATE] Motors OFF. Slowly rotate the car 360 deg on a flat floor!"));
#elif ACTIVE_RUN_MODE == MODE_DEMO_LOOP
    Serial.println(F("\n[MODE_DEMO_LOOP] Starting closed-loop demo in 2 seconds..."));
    pauseWithImuTracking(2000);
#elif ACTIVE_RUN_MODE == MODE_SERIAL_TEST
    Serial.println(F("\n[MODE_SERIAL_TEST] Ready for commands."));
    printSerialHelp();
#endif
}

void loop() {
#if ACTIVE_RUN_MODE == MODE_IMU_CALIBRATE
    runCalibrateLoop();
#elif ACTIVE_RUN_MODE == MODE_DEMO_LOOP
    executeDemoCycle();
    Serial.println(F("Pausing 3 seconds before next cycle..."));
    pauseWithImuTracking(CYCLE_PAUSE_MS);
#elif ACTIVE_RUN_MODE == MODE_SERIAL_TEST
    runSerialLoop();
#endif
}
