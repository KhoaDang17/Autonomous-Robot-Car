#ifndef ESP32_PIN_CONFIG_H
#define ESP32_PIN_CONFIG_H

#include <Arduino.h>

// ============================================================================
// 1. SERIAL INTERFACES (DFROBOT FIREBEETLE 2 ESP32-C6 - SINGLE-CORE RISC-V)
// ============================================================================

// USB-C CDC Serial Monitor for PC debug telemetry & interactive keys
#define DEBUG_SERIAL_BAUD             115200UL

// UART1 (Serial1) -> Arduino Uno Motor & IMU Driver (SoftwareSerial on D7/D4)
// Wiring: Arduino D7 (RX) <- ESP32 GPIO 5 (TX)  [direct]
//         Arduino D4 (TX) -> ESP32 GPIO 4 (RX)  [via 5V -> 3.3V voltage divider]
#define ARDUINO_UART_RX_PIN           4
#define ARDUINO_UART_TX_PIN           5
#define ARDUINO_UART_BAUD             19200UL

// UART0 (Serial0 native pins) -> SLAMTEC RPLiDAR C1 (3.3V TTL, 460800 bps 8N1)
// Wiring: RPLiDAR Yellow (TX) -> ESP32 GPIO 17 (RX)
//         RPLiDAR Green  (RX) <- ESP32 GPIO 16 (TX)
//         RPLiDAR Red   (VCC) <- Dedicated 5V (>= 800mA startup, 260mA run)
//         RPLiDAR Black (GND) -- Common GND with ESP32-C6
#define LIDAR_UART_RX_PIN             17
#define LIDAR_UART_TX_PIN             16
#define LIDAR_UART_BAUD               460800UL
#define LIDAR_UART_RX_BUF_SIZE        4096

// ============================================================================
// 2. MEASURED PHYSICAL ROBOT GEOMETRY (ALL ORIGIN AT LIDAR ROTATION CENTER)
// ============================================================================
// Measured chassis dimensions:
//   - Total length: 240 mm | Total width: 210 mm | Mecanum wheel dia: 58 mm
//   - LiDAR optical height: ~260 mm above floor | HC-SR04 height: ~25 mm above floor
//   - LiDAR & IMU center is offset slightly right & rearward relative to front mount:
//       * Front-most bumper (US mount tip) : +160 mm ahead of LiDAR center
//       * Rear edge                        :  -80 mm behind LiDAR center
//       * Left edge                        : -120 mm to the left of LiDAR center
//       * Right edge                       :  +90 mm to the right of LiDAR center
#define ROBOT_LENGTH_MM               240.0f
#define ROBOT_WIDTH_MM                210.0f
#define LIDAR_TO_FRONT_MM             160.0f
#define LIDAR_TO_REAR_MM              80.0f
#define LIDAR_TO_LEFT_MM              120.0f
#define LIDAR_TO_RIGHT_MM             90.0f

// Extra clearance margin (LiDAR +/-30 mm spec + Mecanum roller slip)
#define ROBOT_SAFETY_MARGIN_MM        45.0f

// Asymmetric lateral inflation extents & rectangular collision box half-widths
#define INFLATE_LEFT_EXTENT_MM        (LIDAR_TO_LEFT_MM  + ROBOT_SAFETY_MARGIN_MM)   // 165 mm
#define INFLATE_RIGHT_EXTENT_MM       (LIDAR_TO_RIGHT_MM + ROBOT_SAFETY_MARGIN_MM)   // 135 mm
#define COLLISION_BOX_LEFT_MM         (LIDAR_TO_LEFT_MM  + 40.0f)                    // 160 mm
#define COLLISION_BOX_RIGHT_MM        (LIDAR_TO_RIGHT_MM + 40.0f)                    // 130 mm

// Circumscribed worst-case corner radius (front-left = sqrt(160^2 + 120^2) = 200 mm)
#define ROBOT_RADIUS_MM               200.0f

// ============================================================================
// 3. RPLIDAR C1 PROTOCOL, POLAR SECTOR BINNING & THIN-OBJECT FILTERING
// ============================================================================

// Polar histogram resolution: 72 sectors x 5 deg/sector = 360 deg
// Sector index 36 is centered at 0.0 deg (straight ahead).
// Negative angles [-180, 0) = Left; Positive angles (0, +180) = Right.
#define LIDAR_NUM_SECTORS             72
#define LIDAR_SECTOR_WIDTH_DEG        5.0f
#define LIDAR_CENTER_SECTOR_IDX       36

// Mechanical mounting offset added to raw RPLiDAR C1 clockwise angle (deg).
// 0.0f when the top triangle arrow (0 deg) points straight forward.
#define LIDAR_MOUNT_ANGLE_OFFSET_DEG  0.0f

// Point filtering thresholds (tuned to catch thin dark/stainless chair legs)
#define LIDAR_MIN_VALID_MM            50.0f    // Datasheet blind zone < 0.05 m
#define LIDAR_MAX_AVOID_MM            4000.0f  // Cap obstacle-avoidance horizon at 4.0 m
#define LIDAR_MIN_QUALITY             5        // Lowered from 10->5 to retain thin matte-black/steel legs
#define LIDAR_MIN_POINTS_PER_SCAN     30       // Ignore tiny partial frames during motor spin-up
#define LIDAR_THIN_OBJ_TOL_MM         180.0f   // Cross-sector / temporal match window for single-hit thin legs

// Stream watchdog & recovery timing
#define LIDAR_WATCHDOG_TIMEOUT_MS     1000UL   // Auto-recover if no valid sample for > 1 s
#define LIDAR_SCAN_FRESH_MAX_AGE_MS   500UL    // Max age for a scan snapshot to be trusted
#define LIDAR_STOP_WAIT_MS            20UL     // >= 10 ms per SLAMTEC protocol rev 2.8
#define LIDAR_RESET_WAIT_MS           600UL    // >= 500 ms per SLAMTEC protocol rev 2.8
#define LIDAR_DESC_TIMEOUT_MS         300UL    // Descriptor response wait timeout

// ============================================================================
// 4. THREE FRONT ULTRASONIC SENSORS (TRAPEZOID /-\ ARRAY, NON-BLOCKING ISR)
// ============================================================================
// Physical mounting geometry (~25 mm height above floor — catches low chair bases/casters):
//   - Center sensor faces straight ahead (0 deg), mounted at +LIDAR_TO_FRONT_MM (160 mm).
//   - Left & Right sensors sit on angled faces (-60 deg / +60 deg), ~110 mm radial offset.
//
// Array index mapping: 0 = Front-Left (-60 deg), 1 = Front-Center (0 deg), 2 = Front-Right (+60 deg)
#define NUM_ULTRASONIC_SENSORS        3
#define US_LEFT_IDX                   0
#define US_CENTER_IDX                 1
#define US_RIGHT_IDX                  2

// Pin mapping (TRIG, ECHO): Left=(3,2), Center=(18,6), Right=(19,20)
const int TRIG_PINS[NUM_ULTRASONIC_SENSORS] = {3, 18, 19};
const int ECHO_PINS[NUM_ULTRASONIC_SENSORS] = {2, 6, 20};

// Sensor beam angles relative to forward axis (degrees: -Left, 0=Forward, +Right)
const float US_ANGLES_DEG[NUM_ULTRASONIC_SENSORS] = {-60.0f, 0.0f, 60.0f};

// Non-blocking round-robin timing & validity bounds (NO pulseIn!)
#define ULTRASONIC_TIMEOUT_US         22000UL  // ~377 cm max echo wait
#define ULTRASONIC_PING_INTERVAL_MS   35UL     // 35 ms between sensors -> ~105 ms full cycle (no crosstalk)
#define ULTRASONIC_FRESH_MAX_AGE_MS   250UL    // Reject stale readings older than 250 ms
#define MAX_VALID_DISTANCE_CM         350.0f
#define MIN_VALID_DISTANCE_CM         2.0f
#define ULTRASONIC_MEDIAN_WINDOW      3

// Ultrasonic-to-LiDAR frame alignment offsets & fusion cones (mm)
#define US_FUSION_MIN_MM              20.0f
#define US_FUSION_MAX_MM              1500.0f
#define US_CENTER_MOUNT_OFFSET_MM     LIDAR_TO_FRONT_MM  // 160 mm forward from LiDAR center
#define US_SIDE_MOUNT_OFFSET_MM       110.0f             // ~110 mm radial offset for angled side sensors
#define US_EMERGENCY_BUMPER_MM        150.0f             // Direct US emergency bypass (< 15 cm from front bumper)
#define US_SIDE_CRIT_BUMPER_MM        140.0f             // Direct US critical side bypass (< 14 cm from side mount)
#define US_CENTER_CONE_MIN_DEG       -20.0f              // Center HC-SR04 covers [-20, +20] deg
#define US_CENTER_CONE_MAX_DEG        20.0f
#define US_LEFT_CONE_MIN_DEG         -80.0f              // Left HC-SR04 (-60 deg) covers [-80, -25] deg
#define US_LEFT_CONE_MAX_DEG         -25.0f
#define US_RIGHT_CONE_MIN_DEG         25.0f              // Right HC-SR04 (+60 deg) covers [+25, +80] deg
#define US_RIGHT_CONE_MAX_DEG         80.0f

// ============================================================================
// 5. VFH-LITE SENSOR FUSION & OBSTACLE AVOIDANCE THRESHOLDS (LIDAR FRAME)
// ============================================================================
#define VFH_MAX_INFLATE_SECTORS       14       // Cap angular inflation to +/-70 deg per side

// Desired clearances measured from the FRONT BUMPER / BODY EDGES (mm)
#define BUMPER_EMERGENCY_MM           140.0f   // < 14 cm from front bumper -> immediate stop & backup
#define BUMPER_STOP_MM                200.0f   // < 20 cm from front bumper -> danger stop & IMU rotate
#define BUMPER_AVOID_MM               800.0f   // < 80 cm from front bumper -> smooth VFH-lite avoidance
#define SIDE_BODY_SAFE_MM             170.0f   // Safe lateral margin outside left/right chassis edge
#define SIDE_BODY_CRITICAL_MM         95.0f    // Critical lateral margin outside left/right chassis edge
#define REAR_BODY_SAFE_MM             180.0f   // Safe margin behind rear edge before backing up

// Equivalent radial thresholds from LiDAR rotation center (mm)
#define D_EMERGENCY_MM                (LIDAR_TO_FRONT_MM + BUMPER_EMERGENCY_MM)  // 300 mm
#define D_STOP_MM                     (LIDAR_TO_FRONT_MM + BUMPER_STOP_MM)       // 360 mm
#define D_AVOID_MM                    (LIDAR_TO_FRONT_MM + BUMPER_AVOID_MM)      // 960 mm
#define D_SIDE_LEFT_SAFE_MM           (LIDAR_TO_LEFT_MM  + SIDE_BODY_SAFE_MM)    // 290 mm
#define D_SIDE_RIGHT_SAFE_MM          (LIDAR_TO_RIGHT_MM + SIDE_BODY_SAFE_MM)    // 260 mm
#define D_SIDE_LEFT_CRIT_MM           (LIDAR_TO_LEFT_MM  + SIDE_BODY_CRITICAL_MM)// 215 mm
#define D_SIDE_RIGHT_CRIT_MM          (LIDAR_TO_RIGHT_MM + SIDE_BODY_CRITICAL_MM)// 185 mm
#define D_REAR_SAFE_MM                (LIDAR_TO_REAR_MM  + REAR_BODY_SAFE_MM)    // 260 mm
#define CLEAR_HYSTERESIS_MM           80.0f    // Hysteresis margin to avoid rapid zone oscillation

// Legacy cm aliases kept for clarity & compatibility
#define CENTER_SLOW_DISTANCE_CM       (D_AVOID_MM * 0.1f)
#define SAFE_FRONT_DISTANCE_CM        (D_STOP_MM * 0.1f)
#define EMERGENCY_STOP_DISTANCE_CM    (D_EMERGENCY_MM * 0.1f)
#define SAFE_SIDE_DISTANCE_CM         (D_SIDE_LEFT_SAFE_MM * 0.1f)
#define CRITICAL_SIDE_DISTANCE_CM     (D_SIDE_LEFT_CRIT_MM * 0.1f)
#define CLEAR_HYSTERESIS_CM           (CLEAR_HYSTERESIS_MM * 0.1f)

// VFH-lite gap-finding & continuous steering parameters
#define VFH_FORWARD_FOV_HALF_DEG      120.0f   // Search gaps in forward 240 deg arc [-120, +120]
#define VFH_MIN_GAP_SECTORS           2        // >= 10 deg after asymmetric body inflation
#define VFH_VALLEY_EDGE_MARGIN_DEG    14.0f    // Stay inside wide valleys with safety margin from obstacle edges
#define VFH_STRAIGHT_DEADBAND_DEG     6.0f     // Use IMU heading-hold straight cruise within +/-6 deg
#define VFH_ROTATE_INPLACE_DEG        72.0f    // If best forward gap is steeper than 72 deg, rotate in place
#define VFH_STEER_OMEGA_KP            1.20f    // Proportional yaw rate (PWM per degree of gap angle)
#define VFH_STEER_MAX_OMEGA_PWM       74       // Max continuous turning PWM while avoiding
#define VFH_STEER_MIN_OMEGA_PWM       34       // Minimum effective omega PWM to overcome Mecanum friction
#define VFH_STRAFE_MAX_PWM            78       // Max lateral strafe PWM during smooth avoidance

// Mecanum PWM speed presets (gentle indoor autonomous driving)
#define NAV_CRUISE_PWM                74       // Normal straight cruise speed
#define NAV_SLOW_PWM                  54       // Cautious speed when weaving around thin obstacles
#define NAV_STRAFE_PWM                80       // Pure lateral strafe PWM
#define NAV_ROTATE_PWM                78       // Closed-loop IMU rotation max PWM (> ROTATE_MIN_PWM=55)
#define NAV_REVERSE_PWM               68       // Controlled backup PWM

// Closed-loop fallback turn angles (degrees)
#define NAV_TURN_SMALL_DEG            45.0f
#define NAV_TURN_MEDIUM_DEG           65.0f
#define NAV_TURN_UTURN_DEG            160.0f

// Timing constants (ms)
#define NAV_DRIVER_WAIT_TIMEOUT_MS    4000UL   // Max wait for Uno boot/IMU calibration banner
#define NAV_SETTLE_PAUSE_MS           120UL    // Short brake settle before committing rotation
#define NAV_EMERGENCY_BACKUP_MS       450UL    // Backup duration on emergency proximity
#define NAV_DEADEND_BACKUP_MS         650UL    // Backup duration when boxed in
#define NAV_ROTATE_WAIT_TIMEOUT_MS    5000UL   // Fallback timeout if DONE,R is missed
#define NAV_TURN_MEMORY_MS            2500UL   // Anti-oscillation turn memory
#define NAV_MAX_CONSECUTIVE_TURNS     3        // Escalate to dead-end escape after 3 turns
#define NAV_CMD_KEEPALIVE_MS          100UL    // Keep Uno watchdog fed (Uno timeout = 600 ms)

// ============================================================================
// 6. FREERTOS TASK CONFIGURATION (ESP32-C6 SINGLE-CORE: xTaskCreate ONLY!)
// ============================================================================
#define TASK_PRIO_LIDAR               4        // Highest: drain 460800 bps UART0 continuously
#define TASK_PRIO_CONTROL             2        // Medium: 100 Hz ultrasonic ISR poll + VFH-lite + Uno link
#define TASK_PRIO_TELEMETRY           1        // Lowest: 10 Hz USB-CDC telemetry + command keys

#define TASK_STACK_LIDAR              4096
#define TASK_STACK_CONTROL            4096
#define TASK_STACK_TELEMETRY          4096

#define CONTROL_TASK_PERIOD_MS        10UL     // 100 Hz control & ultrasonic poll tick
#define TELEMETRY_TASK_PERIOD_MS      100UL    // 10 Hz USB telemetry print rate

#endif // ESP32_PIN_CONFIG_H
