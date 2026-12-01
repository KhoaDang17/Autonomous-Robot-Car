#include <Arduino.h>
#include "ESP32PinConfig.h"
#include "RobotProtocol.h"
#include "UltrasonicSensor.h"
#include "ArduinoLink.h"
#include "NavigationLogic.h"

static constexpr unsigned long DEBUG_PRINT_PERIOD_MS = 200UL;
static unsigned long last_debug_print_ms = 0;

// Optional USB-C Serial Monitor control keys for safe bench/floor testing:
//   p : Pause / Resume autonomous driving
//   s : Immediate Stop & Pause
//   g : Go / Resume
//   z : Reset Arduino IMU Yaw to 0 deg
static void handleUsbDebugCommands() {
    while (Serial.available() > 0) {
        char ch = static_cast<char>(Serial.read());
        if (ch == 'p' || ch == 'P') {
            bool next_paused = !isNavigationPaused();
            setNavigationPaused(next_paused);
            Serial.println(next_paused ? "[CMD] Autonomous PAUSED." : "[CMD] Autonomous RESUMED.");
        } else if (ch == 's' || ch == 'S') {
            setNavigationPaused(true);
            Serial.println("[CMD] EMERGENCY STOP & PAUSED.");
        } else if (ch == 'g' || ch == 'G') {
            setNavigationPaused(false);
            Serial.println("[CMD] GO / RESUMED.");
        } else if (ch == 'z' || ch == 'Z') {
            sendZeroYawCmd();
            Serial.println("[CMD] Requested Arduino IMU Yaw zero.");
        }
    }
}

static void printTelemetry(const NavDebugSnapshot& nav) {
    ArduinoTelemetry drv = getArduinoTelemetry();

    Serial.print("[");
    Serial.print(navStateToString(nav.state));
    Serial.print("] US(cm) L(-60)=");
    Serial.print(nav.eff_left_cm, 1);
    Serial.print(" C(0)=");
    Serial.print(nav.eff_center_cm, 1);
    Serial.print(" R(+60)=");
    Serial.print(nav.eff_right_cm, 1);

    Serial.print(" | Uno=");
    if (drv.link_alive) {
        Serial.print("OK(");
        Serial.print(drv.driver_mode);
        Serial.print(",rx=");
        Serial.print(drv.rx_count);
        Serial.print(",raw=");
        Serial.print(drv.raw_bytes);
        Serial.print(')');
    } else {
        Serial.print("NO_RX");
    }
    Serial.print(" IMU=");
    Serial.print(drv.imu_ready ? "YES" : "NO");
    Serial.print(" Yaw=");
    Serial.print(drv.yaw_deg, 1);

    if (nav.state == NAV_ROTATING) {
        Serial.print(" | ROT=");
        Serial.print(nav.cmd_rot_deg, 0);
        Serial.println(" deg");
    } else {
        Serial.print(" | V=(");
        Serial.print(nav.cmd_vx);
        Serial.print(',');
        Serial.print(nav.cmd_vy);
        Serial.print(',');
        Serial.print(nav.cmd_omega);
        Serial.println(')');
    }
}

void setup() {
    Serial.begin(DEBUG_SERIAL_BAUD);
    delay(400);

    Serial.println("============================================================");
    Serial.println("  FireBeetle 2 ESP32-C6 Autonomous Brain (3x HC-SR04 /-\\)   ");
    Serial.println("============================================================");
    Serial.println("Sensors (TRIG,ECHO): L=(3,2) -60deg | C=(18,6) 0deg | R=(19,20) +60deg");
    Serial.println("Arduino UART1      : RX=GPIO4 (Uno D4 TX) | TX=GPIO5 (Uno D7 RX) @ 19200");
    Serial.println("RPLiDAR UART0      : Reserved RX=GPIO17 | TX=GPIO16 @ 460800");
    Serial.println("USB Debug Keys     : [p]=Pause/Resume  [s]=Stop  [g]=Go  [z]=ZeroYaw");

    initUltrasonicSensors();
    initArduinoLink();
    initNavigation();
}

void loop() {
    handleUsbDebugCommands();
    pollArduinoLink();

    // 1. Read denoised 3-sensor trapezoid HC-SR04 array
    PerceptionInput perception;
    perception.us = readFilteredUltrasonicSensors();

    // 2. Placeholder for Milestone 6 RPLiDAR C1 sector fusion on Serial1 (RX=17, TX=16)
    perception.lidar.front_cm = MAX_VALID_DISTANCE_CM;
    perception.lidar.left_cm  = MAX_VALID_DISTANCE_CM;
    perception.lidar.right_cm = MAX_VALID_DISTANCE_CM;
    perception.lidar.is_valid = false;

    // Poll Uno again right after ultrasonic pings so DONE,R / ST arrives immediately
    pollArduinoLink();

    // 3. Advance autonomous collision-avoidance state machine
    NavDebugSnapshot nav = updateNavigation(perception);

    // 4. Stream debug telemetry on state transitions or every 200 ms
    unsigned long now_ms = millis();
    if (nav.state_changed || (now_ms - last_debug_print_ms >= DEBUG_PRINT_PERIOD_MS)) {
        last_debug_print_ms = now_ms;
        printTelemetry(nav);
    }
}
