#ifndef ARDUINO_PIN_CONFIG_H
#define ARDUINO_PIN_CONFIG_H

#include <Arduino.h>

// ============================================================================
// 1. SERIAL MONITOR CONFIGURATION (ARDUINO UNO)
// ============================================================================
#define ARDUINO_SERIAL_BAUD      115200

// ============================================================================
// 2. STC8 MOTOR DRIVER SHIELD (SOFTWARE I2C)
// ============================================================================
#define CAR_I2C_SDA_PIN          3      // Software I2C Data pin (D3)
#define CAR_I2C_SCL_PIN          5      // Software I2C Clock pin (D5)

// ============================================================================
// 3. OPEN-LOOP DISTANCE CALIBRATION CONSTANTS (NO ENCODERS)
// ============================================================================
// Linear/strafe distances (cm) are converted to motor run durations (ms) using
// reference speeds measured at CALIBRATION_REF_PWM while IMU holds heading.
#define CALIBRATION_REF_PWM      100
#define MOTOR_PWM_DEADZONE       25

#define FORWARD_SPEED_CM_PER_SEC 25.0f  // Forward/backward speed (cm/s) at CALIBRATION_REF_PWM
#define STRAFE_SPEED_CM_PER_SEC  20.0f  // Left/right strafe speed (cm/s) at CALIBRATION_REF_PWM
#define ROTATE_SPEED_DEG_PER_SEC 90.0f  // Open-loop fallback rotation speed (deg/s)

// ============================================================================
// 4. GROVE IMU 9-DOF (ICM20600 + AK09918 ON UNO HARDWARE I2C: A4 SDA / A5 SCL)
// ============================================================================
#define IMU_USE_MAGNETOMETER     1      // 1 = fuse AK09918 compass to stop long-term drift
#define MAG_CALIBRATED           0      // Set to 1 AFTER running MODE_IMU_CALIBRATE and pasting values below

// Sign convention: +yaw and +gyro_z must be Counter-Clockwise (turning LEFT).
// If rotating the car left by hand decreases gyro_z or mag_yaw, flip the sign to -1.0f.
#define IMU_GYRO_Z_SIGN          1.0f
#define IMU_MAG_YAW_SIGN         1.0f

#define IMU_GYRO_CALIB_SAMPLES   300    // Stationary samples averaged on boot (~1.5 s)
#define IMU_GYRO_DEADBAND_DPS    0.3f   // Ignore tiny stationary gyro noise below 0.3 deg/s

// 2D Hard-Iron & Scale calibration values for AK09918 (paste from MODE_IMU_CALIBRATE)
#define MAG_OFFSET_X_UT          0.0f
#define MAG_OFFSET_Y_UT          0.0f
#define MAG_RADIUS_X_UT          40.0f
#define MAG_RADIUS_Y_UT          40.0f
#define MAG_REF_FIELD_UT         40.0f
#define MAG_ANOMALY_RATIO        0.25f  // Reject compass if |B_xy - B_ref| > 25% of B_ref

// Complementary filter weight: 98% short-term Gyro Z + 2% long-term Magnetometer
#define IMU_COMP_ALPHA           0.98f

// ============================================================================
// 5. CLOSED-LOOP MOTION CONTROL (100 HZ PD HEADING HOLD & ANGLE ROTATION)
// ============================================================================
#define CONTROL_LOOP_PERIOD_US   10000UL // 10 ms = 100 Hz control loop
#define HEADING_HOLD_KP          3.0f    // Proportional gain for holding straight heading
#define HEADING_HOLD_KD          0.2f    // Derivative damping gain using Gyro Z rate
#define HEADING_HOLD_MAX_CORR    60      // Maximum steering omega correction (+/- PWM)

#define ROTATE_KP                2.5f    // Proportional gain for in-place closed-loop turns
#define ROTATE_MIN_PWM           55      // Minimum PWM needed to overcome static friction
#define ROTATE_TOLERANCE_DEG     1.5f    // Stop turning within +/- 1.5 degrees of target
#define ROTATE_SETTLE_TICKS      3       // Require 3 consecutive settled ticks (30 ms)
#define ROTATE_TIMEOUT_MS        4500UL  // Safety timeout for any single turn

// ============================================================================
// 6. INTER-MCU UART LINK (SOFTWARESERIAL D7/D4 <-> ESP32-C6 GPIO 5/4)
// ============================================================================
// Wiring (avoids Hardware Serial D0/D1 USB-chip conflict on Arduino Uno):
//   Arduino Uno D7 (RX) <- ESP32-C6 GPIO 5 (TX)  [direct]
//   Arduino Uno D4 (TX) -> ESP32-C6 GPIO 4 (RX)  [via 5V -> 3.3V divider]
//   Arduino Uno GND     -- ESP32-C6 GND
#define UNO_ESP_RX_PIN           7
#define UNO_ESP_TX_PIN           4

#define UART_COMMAND_TIMEOUT_MS  600UL   // Stop motors if ESP32 stops sending velocity commands
#define UART_STATUS_PERIOD_MS    200UL   // Send ST,<mode>,<yaw>,<imu>,<rx>,<raw> at 5 Hz

#endif // ARDUINO_PIN_CONFIG_H
