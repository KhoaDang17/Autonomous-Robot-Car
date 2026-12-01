#ifndef CAR_MOTION_H
#define CAR_MOTION_H

#include <Arduino.h>
#include "ArduinoPinConfig.h"

// ============================================================================
// INITIALIZATION & LOW-LEVEL MECANUM KINEMATICS
// ============================================================================

/**
 * Initialize the MecanumCar_v2 motor driver (Software I2C on D3/D5) and
 * the Grove IMU 9-DOF sensor fusion module (Hardware I2C on A4/A5).
 */
void initCarMotion();

/** Return true if the Grove IMU 9-DOF was detected and calibrated on startup. */
bool isCarImuReady();

/** Immediately stop all four Mecanum wheels. */
void stopCar();

/** Apply the same PWM speed (0 - 255) to all four Mecanum wheels. */
void setAllWheelSpeeds(uint8_t pwm);

/**
 * Drive all 4 Mecanum wheels from signed velocity commands:
 *   vx    : +forward / -backward (-255 .. +255)
 *   vy    : +strafe right / -strafe left (-255 .. +255)
 *   omega : +rotate left CCW / -rotate right CW (-255 .. +255)
 * Automatically normalizes wheel outputs proportionally if any wheel > 255.
 */
void driveMecanum(int vx, int vy, int omega);

/**
 * Estimate motor run duration (ms) for a target distance (cm) or angle (deg)
 * at the given PWM, scaled from the reference speed measured at CALIBRATION_REF_PWM.
 */
unsigned long estimateDurationMs(float target_amount, float speed_at_ref_pwm, uint8_t pwm);

// ============================================================================
// CLOSED-LOOP IMU MOVEMENT HELPERS
// ============================================================================

/**
 * Drive at (vx, vy) for duration_ms while holding the starting heading with
 * a 100 Hz PD controller using fused IMU Yaw & Gyro Z.
 * Falls back to open-loop driving if the IMU is not connected.
 */
void moveWithHeadingHoldMs(int vx, int vy, unsigned long duration_ms);

/**
 * Rotate in place by delta_deg (+CCW left / -CW right) using closed-loop
 * IMU feedback, proportional ramp-down, and safety timeout.
 * Falls back to open-loop timed rotation if the IMU is not connected.
 */
void rotateByDegClosedLoop(float delta_deg, uint8_t max_pwm,
                           unsigned long timeout_ms = ROTATE_TIMEOUT_MS);

// ============================================================================
// TIME-BASED MOVEMENT FUNCTIONS (DURATION IN MILLISECONDS + PWM)
// ============================================================================

/** Move straight forward for duration_ms at the given PWM (0 - 255), then stop. */
void moveForwardForMs(unsigned long duration_ms, uint8_t pwm);

/** Move straight backward for duration_ms at the given PWM (0 - 255), then stop. */
void moveBackwardForMs(unsigned long duration_ms, uint8_t pwm);

/** Strafe sideways to the right for duration_ms at the given PWM (0 - 255), then stop. */
void strafeRightForMs(unsigned long duration_ms, uint8_t pwm);

/** Strafe sideways to the left for duration_ms at the given PWM (0 - 255), then stop. */
void strafeLeftForMs(unsigned long duration_ms, uint8_t pwm);

/** Rotate clockwise (right) in place for duration_ms at the given PWM (0 - 255), then stop. */
void rotateRightForMs(unsigned long duration_ms, uint8_t pwm);

/** Rotate counter-clockwise (left) in place for duration_ms at the given PWM (0 - 255), then stop. */
void rotateLeftForMs(unsigned long duration_ms, uint8_t pwm);

// ============================================================================
// DISTANCE / ANGLE-BASED MOVEMENT FUNCTIONS
// ============================================================================

/** Move straight forward by approximately distance_cm at PWM (IMU heading-held), then stop. */
void moveForwardCm(float distance_cm, uint8_t pwm);

/** Move straight backward by approximately distance_cm at PWM (IMU heading-held), then stop. */
void moveBackwardCm(float distance_cm, uint8_t pwm);

/** Strafe sideways to the right by approximately distance_cm at PWM (IMU heading-held), then stop. */
void strafeRightCm(float distance_cm, uint8_t pwm);

/** Strafe sideways to the left by approximately distance_cm at PWM (IMU heading-held), then stop. */
void strafeLeftCm(float distance_cm, uint8_t pwm);

/** Rotate clockwise (right) in place by angle_deg (IMU closed-loop if ready), then stop. */
void rotateRightDeg(float angle_deg, uint8_t pwm);

/** Rotate counter-clockwise (left) in place by angle_deg (IMU closed-loop if ready), then stop. */
void rotateLeftDeg(float angle_deg, uint8_t pwm);

#endif // CAR_MOTION_H
