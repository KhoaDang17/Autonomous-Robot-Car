#ifndef ARDUINO_PIN_CONFIG_H
#define ARDUINO_PIN_CONFIG_H

#include <Arduino.h>

// ============================================================================
// 1. SERIAL MONITOR CONFIGURATION (ARDUINO UNO)
// ============================================================================
#define ARDUINO_SERIAL_BAUD 115200

// ============================================================================
// 2. STC8 MOTOR DRIVER SHIELD (SOFTWARE I2C)
// ============================================================================
#define CAR_I2C_SDA_PIN 3  // Software I2C Data pin (D3)
#define CAR_I2C_SCL_PIN 5  // Software I2C Clock pin (D5)

// ============================================================================
// 3. OPEN-LOOP MOTION CALIBRATION CONSTANTS (NO ENCODERS)
// ============================================================================
// Because this chassis has no wheel encoders, distance (cm) and rotation angle
// (deg) are converted into an estimated motor run duration (ms).
//
// How to calibrate on your floor surface:
//   1. Run a 1000 ms move at CALIBRATION_REF_PWM (e.g., PWM = 100).
//   2. Measure the actual distance moved with a ruler (cm) or angle turned
//      with a protractor (deg) during that 1.0 second interval.
//   3. Update FORWARD_SPEED_CM_PER_SEC, STRAFE_SPEED_CM_PER_SEC, and
//      ROTATE_SPEED_DEG_PER_SEC below with those measured values.
#define CALIBRATION_REF_PWM      100
#define MOTOR_PWM_DEADZONE       25

#define FORWARD_SPEED_CM_PER_SEC 25.0f  // Forward/backward speed (cm/s) at CALIBRATION_REF_PWM
#define STRAFE_SPEED_CM_PER_SEC  20.0f  // Left/right strafe speed (cm/s) at CALIBRATION_REF_PWM
#define ROTATE_SPEED_DEG_PER_SEC 90.0f  // In-place rotation speed (deg/s) at CALIBRATION_REF_PWM

#endif // ARDUINO_PIN_CONFIG_H
