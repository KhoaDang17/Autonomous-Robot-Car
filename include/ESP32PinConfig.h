#ifndef ESP32_PIN_CONFIG_H
#define ESP32_PIN_CONFIG_H

#include <Arduino.h>

// ============================================================================
// 1. SERIAL INTERFACES (DFROBOT FIREBEETLE 2 ESP32-C6)
// ============================================================================

// USB-C CDC Serial Monitor for PC debugging
#define DEBUG_SERIAL_BAUD        115200UL

// UART1 (Serial1) -> Arduino Uno Motor & IMU Driver (SoftwareSerial on D7/D4)
// Wiring: Arduino D7 (RX) <- ESP32 GPIO 5 (TX)  [direct]
//         Arduino D4 (TX) -> ESP32 GPIO 4 (RX)  [via 5V -> 3.3V voltage divider]
#define ARDUINO_UART_RX_PIN      4
#define ARDUINO_UART_TX_PIN      5
#define ARDUINO_UART_BAUD        19200UL

// UART0 (Serial0 native pins) -> Reserved for RPLiDAR C1 (Milestone 6)
// Wiring: RPLiDAR RX <- ESP32 GPIO 16 (TX)
//         RPLiDAR TX -> ESP32 GPIO 17 (RX)
#define LIDAR_UART_RX_PIN        17
#define LIDAR_UART_TX_PIN        16
#define LIDAR_UART_BAUD          460800UL

// ============================================================================
// 2. THREE FRONT ULTRASONIC SENSORS (TRAPEZOID /-\ ARRAY, 120 DEG INTERIOR)
// ============================================================================
// Physical mounting geometry:
//   - Center sensor faces straight ahead (0 deg).
//   - Left & Right sensors sit on angled faces forming 120 deg interior angles
//     with the center face (/-\), so their beam normals point at -60 deg and +60 deg.
//
// Array index mapping: 0 = Front-Left (-60 deg), 1 = Front-Center (0 deg), 2 = Front-Right (+60 deg)
#define NUM_ULTRASONIC_SENSORS   3
#define US_LEFT_IDX              0
#define US_CENTER_IDX            1
#define US_RIGHT_IDX             2

// Pin mapping (TRIG, ECHO): Left=(3,2), Center=(18,6), Right=(19,20)
const int TRIG_PINS[NUM_ULTRASONIC_SENSORS] = {3, 18, 19};
const int ECHO_PINS[NUM_ULTRASONIC_SENSORS] = {2, 6, 20};

// Sensor beam angles relative to forward axis (degrees: -Left, 0=Forward, +Right)
const float US_ANGLES_DEG[NUM_ULTRASONIC_SENSORS] = {-60.0f, 0.0f, 60.0f};

// Pulse timeout (~22 ms -> ~377 cm max range) and cross-talk dissipation delay
#define ULTRASONIC_TIMEOUT_US    22000UL
#define MAX_VALID_DISTANCE_CM    350.0f
#define MIN_VALID_DISTANCE_CM    2.0f
#define ULTRASONIC_INTER_PING_MS 10
#define ULTRASONIC_MEDIAN_WINDOW 3

// ============================================================================
// 3. AUTONOMOUS OBSTACLE AVOIDANCE THRESHOLDS & SPEEDS
// ============================================================================

// Front-Center sensor (0 deg) thresholds
#define CENTER_SLOW_DISTANCE_CM      55.0f   // Begin smooth deceleration
#define SAFE_FRONT_DISTANCE_CM       35.0f   // Trigger front avoidance maneuver
#define EMERGENCY_STOP_DISTANCE_CM   18.0f   // Immediate stop & backup

// Side sensors (-60 deg / +60 deg) thresholds
// Note: At +/-60 deg, radial distance d corresponds to lateral offset d * 0.866
//       and forward projection d * 0.500.
#define SAFE_SIDE_DISTANCE_CM        28.0f   // Side obstacle close (~24 cm lateral) -> strafe nudge
#define CRITICAL_SIDE_DISTANCE_CM    15.0f   // Very close to side wall (~13 cm lateral) -> urgent strafe/escape

// Hysteresis margin to prevent rapid state oscillation near thresholds
#define CLEAR_HYSTERESIS_CM          8.0f

// Mecanum PWM speed presets (gentle indoor autonomous driving)
#define NAV_CRUISE_PWM               75      // Normal straight cruise speed
#define NAV_SLOW_PWM                 60      // Cautious speed when approaching obstacles / corridor
#define NAV_STRAFE_PWM               80      // Lateral strafe PWM (overcomes Mecanum roller friction)
#define NAV_ROTATE_PWM               78      // Closed-loop IMU rotation max PWM (> ROTATE_MIN_PWM=55)
#define NAV_REVERSE_PWM              68      // Controlled backup PWM

// Closed-loop turn angles (degrees)
#define NAV_TURN_SMALL_DEG           45.0f   // Standard turn when chosen side is wide open
#define NAV_TURN_MEDIUM_DEG          60.0f   // Steeper turn when space is tighter
#define NAV_TURN_UTURN_DEG           160.0f  // Escape turn after dead-end backup

// Timing constants (ms)
#define NAV_DRIVER_WAIT_TIMEOUT_MS   4000UL  // Max wait for Uno boot/IMU calibration banner
#define NAV_SETTLE_PAUSE_MS          120UL   // Short brake settle before taking decision reading
#define NAV_EMERGENCY_BACKUP_MS      500UL   // Backup duration on emergency front/side proximity
#define NAV_DEADEND_BACKUP_MS        700UL   // Backup duration when boxed in on all 3 sides
#define NAV_ROTATE_WAIT_TIMEOUT_MS   5000UL  // Fallback timeout if DONE,R is missed
#define NAV_TURN_MEMORY_MS           2500UL  // Remember previous turn direction to prevent L/R oscillation
#define NAV_MAX_CONSECUTIVE_TURNS    3       // Escalate to dead-end backup after 3 turns without clearing
#define NAV_CMD_KEEPALIVE_MS         100UL   // Refresh rate to keep Uno watchdog fed (Uno timeout = 500 ms)

#endif // ESP32_PIN_CONFIG_H
