#include <Arduino.h>
#include <stdio.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "ESP32PinConfig.h"
#include "RobotProtocol.h"
#include "UltrasonicSensor.h"
#include "LidarSensor.h"
#include "ArduinoLink.h"
#include "NavigationLogic.h"

// ============================================================================
// SHARED INTER-TASK STATE (SINGLE-CORE ESP32-C6, SPINLOCK PROTECTED)
// ============================================================================
struct SharedTelemetry {
    NavDebugSnapshot nav;
    ArduinoTelemetry drv;
    bool             ready;
};

enum UserCmdFlag : uint8_t {
    UCMD_NONE          = 0,
    UCMD_TOGGLE_PAUSE  = 1 << 0,
    UCMD_FORCE_STOP    = 1 << 1,
    UCMD_FORCE_GO      = 1 << 2,
    UCMD_ZERO_YAW      = 1 << 3,
    UCMD_TOGGLE_LIDAR  = 1 << 4
};

static portMUX_TYPE    shared_mux      = portMUX_INITIALIZER_UNLOCKED;
static SharedTelemetry shared_telem;
static uint8_t         pending_ucmds   = UCMD_NONE;
static bool            print_radar_req = false;

static void queueUserCmd(uint8_t flag) {
    portENTER_CRITICAL(&shared_mux);
    pending_ucmds |= flag;
    portEXIT_CRITICAL(&shared_mux);
}

static uint8_t consumeUserCmds() {
    portENTER_CRITICAL(&shared_mux);
    uint8_t flags = pending_ucmds;
    pending_ucmds = UCMD_NONE;
    portEXIT_CRITICAL(&shared_mux);
    return flags;
}

// ============================================================================
// TASK 1 (HIGHEST PRIORITY): RPLIDAR C1 UART0 STREAM PARSER (460800 BPS)
// ============================================================================
static void lidarTask(void* /*param*/) {
    constexpr uint8_t MAX_BURSTS_BEFORE_YIELD = 4;

    for (;;) {
        uint8_t bursts = 0;
        while (pollLidarSensor() && bursts < MAX_BURSTS_BEFORE_YIELD) {
            bursts++;
        }
        // 2 ms yield (~92 bytes at 460800 bps vs 4096-byte RX ring buffer)
        // keeps UART0 overflow-free while giving ample CPU to control & telemetry.
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// ============================================================================
// TASK 2 (MEDIUM PRIORITY, 100 HZ): ULTRASONIC ISR + FUSION + VFH-LITE + UNO
// ============================================================================
static void controlTask(void* /*param*/) {
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS);

    // Static struct keeps large 72-sector scan off the task stack
    static PerceptionInput perception;

    for (;;) {
        // 1. Apply any USB debug command flags safely inside the single owner of Serial1/Nav
        uint8_t cmds = consumeUserCmds();
        if (cmds & UCMD_FORCE_STOP) {
            setNavigationPaused(true);
        } else if (cmds & UCMD_FORCE_GO) {
            setNavigationPaused(false);
        } else if (cmds & UCMD_TOGGLE_PAUSE) {
            setNavigationPaused(!isNavigationPaused());
        }
        if (cmds & UCMD_ZERO_YAW) {
            sendZeroYawCmd();
        }
        if (cmds & UCMD_TOGGLE_LIDAR) {
            setLidarFusionEnabled(!isLidarFusionEnabled());
        }

        // 2. Non-blocking round-robin HC-SR04 ISR scheduler (ZERO pulseIn)
        updateUltrasonicSensors();

        // 3. Drain non-blocking telemetry from Arduino Uno (Serial1)
        pollArduinoLink();

        // 4. Snapshot latest sensors (ultrasonic + double-buffered 72-sector LiDAR)
        perception.us = getUltrasonicData();
        getLidarScanSnapshot(perception.lidar);

        // 5. Run Conservative Minimum Fusion + VFH-lite obstacle avoidance
        NavDebugSnapshot nav = updateNavigation(perception);
        ArduinoTelemetry drv = getArduinoTelemetry();

        // 6. Publish snapshot for low-priority 10 Hz telemetryTask
        portENTER_CRITICAL(&shared_mux);
        shared_telem.nav   = nav;
        shared_telem.drv   = drv;
        shared_telem.ready = true;
        portEXIT_CRITICAL(&shared_mux);

        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

// ============================================================================
// TASK 3 (LOWEST PRIORITY, 10 HZ): USB-CDC TELEMETRY & INTERACTIVE DEBUG KEYS
// ============================================================================
static void handleUsbDebugCommands() {
    while (Serial.available() > 0) {
        char ch = static_cast<char>(Serial.read());
        if (ch == 'p' || ch == 'P') {
            queueUserCmd(UCMD_TOGGLE_PAUSE);
            Serial.println("[CMD] Toggle Pause/Resume requested.");
        } else if (ch == 's' || ch == 'S') {
            queueUserCmd(UCMD_FORCE_STOP);
            Serial.println("[CMD] EMERGENCY STOP & PAUSED.");
        } else if (ch == 'g' || ch == 'G') {
            queueUserCmd(UCMD_FORCE_GO);
            Serial.println("[CMD] GO / RESUMED.");
        } else if (ch == 'z' || ch == 'Z') {
            queueUserCmd(UCMD_ZERO_YAW);
            Serial.println("[CMD] Requested Arduino IMU Yaw zero.");
        } else if (ch == 'l' || ch == 'L') {
            queueUserCmd(UCMD_TOGGLE_LIDAR);
            Serial.println("[CMD] Toggled RPLiDAR C1 sensor fusion (Multisensor <-> US-Only).");
        } else if (ch == 'r' || ch == 'R') {
            print_radar_req = true;
        }
    }
}

static void printPolarRadarStrip() {
    static float sec_mm[LIDAR_NUM_SECTORS];
    static char  bar[LIDAR_NUM_SECTORS + 1];
    getLastFusedSectorsMm(sec_mm);

    // Compact 72-char polar bar (LiDAR-center distances): idx 0 = -180 deg, idx 36 = 0 deg (front)
    // Legend: '#' < D_STOP (36cm / 20cm bumper), '!' < 65cm, ':' < D_AVOID (96cm), '.' clear
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        float d = sec_mm[i];
        if (d < D_STOP_MM)       bar[i] = '#';
        else if (d < 650.0f)     bar[i] = '!';
        else if (d < D_AVOID_MM) bar[i] = ':';
        else                     bar[i] = '.';
    }
    bar[LIDAR_NUM_SECTORS] = '\0';

    Serial.println("[RADAR -180..0..+175 deg] (#<36cm !<65cm :<96cm .clear | LiDAR center)");
    Serial.print("  ");
    Serial.println(bar);
    Serial.println("  ^                 ^                 ^                 ^");
    Serial.println(" -180              -90                0                +90");
}

static void telemetryTask(void* /*param*/) {
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(TELEMETRY_TASK_PERIOD_MS);
    static char line[224];

    for (;;) {
        handleUsbDebugCommands();

        // Guard against USB-CDC blocking if PC Serial Monitor is not connected
        if (Serial.availableForWrite() >= 96) {
            if (print_radar_req) {
                print_radar_req = false;
                printPolarRadarStrip();
            }

            SharedTelemetry snap;
            portENTER_CRITICAL(&shared_mux);
            snap = shared_telem;
            portEXIT_CRITICAL(&shared_mux);

            if (snap.ready) {
                LidarDiagnostics ld = getLidarDiagnostics();
                const NavDebugSnapshot& nav = snap.nav;
                const ArduinoTelemetry& drv = snap.drv;

                int n = 0;
                if (nav.state == NAV_ROTATING) {
                    n = snprintf(
                        line, sizeof(line),
                        "[%-9s] F=%.0f L=%.0f R=%.0f B=%.0fcm | US(%.0f,%.0f,%.0f)%s | "
                        "LiDAR=%s(%.1fHz,%up,rs=%lu)%s | Gap=%.0f | Uno=%s(%c,Y=%.1f) | ROT=%.0f",
                        navStateToString(nav.state),
                        nav.eff_center_cm, nav.eff_left_cm, nav.eff_right_cm, nav.eff_rear_cm,
                        nav.us_left_cm, nav.us_center_cm, nav.us_right_cm,
                        nav.us_emergency ? "!EMERG" : "",
                        lidarStateToString(ld.state), ld.scan_hz,
                        static_cast<unsigned>(ld.last_valid_points),
                        static_cast<unsigned long>(ld.resync_count),
                        nav.lidar_used ? "[ON]" : "[OFF]",
                        nav.target_gap_deg,
                        drv.link_alive ? "OK" : "NO", drv.driver_mode, drv.yaw_deg,
                        nav.cmd_rot_deg
                    );
                } else {
                    n = snprintf(
                        line, sizeof(line),
                        "[%-9s] F=%.0f L=%.0f R=%.0f B=%.0fcm | US(%.0f,%.0f,%.0f)%s | "
                        "LiDAR=%s(%.1fHz,%up,rs=%lu)%s | Gap=%.0f | Uno=%s(%c,Y=%.1f) | V=(%d,%d,%d)",
                        navStateToString(nav.state),
                        nav.eff_center_cm, nav.eff_left_cm, nav.eff_right_cm, nav.eff_rear_cm,
                        nav.us_left_cm, nav.us_center_cm, nav.us_right_cm,
                        nav.us_emergency ? "!EMERG" : "",
                        lidarStateToString(ld.state), ld.scan_hz,
                        static_cast<unsigned>(ld.last_valid_points),
                        static_cast<unsigned long>(ld.resync_count),
                        nav.lidar_used ? "[ON]" : "[OFF]",
                        nav.target_gap_deg,
                        drv.link_alive ? "OK" : "NO", drv.driver_mode, drv.yaw_deg,
                        nav.cmd_vx, nav.cmd_vy, nav.cmd_omega
                    );
                }

                if (n > 0) {
                    Serial.println(line);
                }
            }
        }

        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

// ============================================================================
// ARDUINO SETUP & LOOP (ESP32-C6 SINGLE-CORE: xTaskCreate() ONLY)
// ============================================================================
void setup() {
    Serial.begin(DEBUG_SERIAL_BAUD);
    delay(400);

    Serial.println("====================================================================");
    Serial.println("  FireBeetle 2 ESP32-C6 Brain: RPLiDAR C1 + 3x ISR HC-SR04 VFH-lite ");
    Serial.println("====================================================================");
    Serial.println("MCU           : ESP32-C6 Single-Core RISC-V 160 MHz (xTaskCreate)");
    Serial.println("RPLiDAR UART0 : RX=GPIO17 (Yellow TX) | TX=GPIO16 (Green RX) @ 460800");
    Serial.println("Arduino UART1 : RX=GPIO4  (Uno D4 TX) | TX=GPIO5  (Uno D7 RX) @ 19200");
    Serial.println("Ultrasonics   : L=(3,2) -60deg | C=(18,6) 0deg | R=(19,20) +60deg (ISR)");
    Serial.println("USB Keys      : [p]=Pause [s]=Stop [g]=Go [z]=ZeroYaw [l]=LiDAR On/Off [r]=Radar");

    memset(&shared_telem, 0, sizeof(shared_telem));

    initUltrasonicSensors();
    initArduinoLink();
    initLidarSensor();
    initNavigation();

    // Launch FreeRTOS tasks strictly with xTaskCreate() (ESP32-C6 has no Core 1)
    xTaskCreate(lidarTask,     "LidarTask",     TASK_STACK_LIDAR,     nullptr, TASK_PRIO_LIDAR,     nullptr);
    xTaskCreate(controlTask,   "ControlTask",   TASK_STACK_CONTROL,   nullptr, TASK_PRIO_CONTROL,   nullptr);
    xTaskCreate(telemetryTask, "TelemetryTask", TASK_STACK_TELEMETRY, nullptr, TASK_PRIO_TELEMETRY, nullptr);
}

void loop() {
    // All work runs in dedicated FreeRTOS tasks; remove default loopTask to free RAM.
    vTaskDelete(nullptr);
}
