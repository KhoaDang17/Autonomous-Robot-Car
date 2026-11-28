#ifndef CAR_MOTION_H
#define CAR_MOTION_H

#include <Arduino.h>

// ============================================================================
// INITIALIZATION & BASIC MOTOR CONTROL
// ============================================================================

/**
 * Initialize the MecanumCar_v2 motor driver over Software I2C and ensure
 * all four motors start stopped.
 */
void initCarMotion();

/**
 * Immediately stop all four Mecanum wheels.
 */
void stopCar();

/**
 * Apply the same PWM speed (0 - 255) to all four Mecanum wheels.
 */
void setAllWheelSpeeds(uint8_t pwm);

/**
 * Estimate motor run duration (ms) for a target distance (cm) or angle (deg)
 * at the given PWM, scaled from the reference speed measured at CALIBRATION_REF_PWM.
 */
unsigned long estimateDurationMs(float target_amount, float speed_at_ref_pwm, uint8_t pwm);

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
// DISTANCE / ANGLE-BASED MOVEMENT FUNCTIONS (OPEN-LOOP + PWM)
// ============================================================================

/** Move straight forward by approximately distance_cm at the given PWM (0 - 255), then stop. */
void moveForwardCm(float distance_cm, uint8_t pwm);

/** Move straight backward by approximately distance_cm at the given PWM (0 - 255), then stop. */
void moveBackwardCm(float distance_cm, uint8_t pwm);

/** Strafe sideways to the right by approximately distance_cm at the given PWM (0 - 255), then stop. */
void strafeRightCm(float distance_cm, uint8_t pwm);

/** Strafe sideways to the left by approximately distance_cm at the given PWM (0 - 255), then stop. */
void strafeLeftCm(float distance_cm, uint8_t pwm);

/** Rotate clockwise (right) in place by approximately angle_deg degrees at the given PWM (0 - 255), then stop. */
void rotateRightDeg(float angle_deg, uint8_t pwm);

/** Rotate counter-clockwise (left) in place by approximately angle_deg degrees at the given PWM (0 - 255), then stop. */
void rotateLeftDeg(float angle_deg, uint8_t pwm);

#endif // CAR_MOTION_H
