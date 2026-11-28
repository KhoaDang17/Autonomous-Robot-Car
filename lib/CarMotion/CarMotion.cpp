#include "CarMotion.h"
#include "ArduinoPinConfig.h"
#include "MecanumCar_v2.h"

// Single static driver instance using Software I2C pins from ArduinoPinConfig.h
static mecanumCar car(CAR_I2C_SDA_PIN, CAR_I2C_SCL_PIN);

/**
 * Shared helper that sets all wheel speeds, invokes the requested MecanumCar_v2
 * direction method for duration_ms, and stops all motors afterward.
 */
static void executeTimedMove(void (mecanumCar::*move_method)(), unsigned long duration_ms, uint8_t pwm) {
    if (duration_ms == 0 || pwm == 0) {
        car.Stop();
        return;
    }

    setAllWheelSpeeds(pwm);
    (car.*move_method)();
    delay(duration_ms);
    car.Stop();
}

void initCarMotion() {
    car.Init();
    car.Stop();
}

void stopCar() {
    car.Stop();
}

void setAllWheelSpeeds(uint8_t pwm) {
    speed_Upper_L = pwm;
    speed_Lower_L = pwm;
    speed_Upper_R = pwm;
    speed_Lower_R = pwm;
}

unsigned long estimateDurationMs(float target_amount, float speed_at_ref_pwm, uint8_t pwm) {
    if (target_amount <= 0.0f || speed_at_ref_pwm <= 0.0f || pwm == 0) {
        return 0;
    }

    // Account for static-friction PWM deadzone when both target PWM and reference PWM exceed it
    float speed_ratio;
    if (pwm > MOTOR_PWM_DEADZONE && CALIBRATION_REF_PWM > MOTOR_PWM_DEADZONE) {
        speed_ratio = static_cast<float>(pwm - MOTOR_PWM_DEADZONE) /
                      static_cast<float>(CALIBRATION_REF_PWM - MOTOR_PWM_DEADZONE);
    } else {
        speed_ratio = static_cast<float>(pwm) / static_cast<float>(CALIBRATION_REF_PWM);
    }

    float estimated_speed = speed_at_ref_pwm * speed_ratio;
    if (estimated_speed <= 0.0f) {
        return 0;
    }

    float duration_ms_f = (target_amount / estimated_speed) * 1000.0f;
    return static_cast<unsigned long>(duration_ms_f + 0.5f);
}

// ============================================================================
// TIME-BASED MOVEMENT FUNCTIONS
// ============================================================================

void moveForwardForMs(unsigned long duration_ms, uint8_t pwm) {
    executeTimedMove(&mecanumCar::Advance, duration_ms, pwm);
}

void moveBackwardForMs(unsigned long duration_ms, uint8_t pwm) {
    executeTimedMove(&mecanumCar::Back, duration_ms, pwm);
}

void strafeRightForMs(unsigned long duration_ms, uint8_t pwm) {
    executeTimedMove(&mecanumCar::R_Move, duration_ms, pwm);
}

void strafeLeftForMs(unsigned long duration_ms, uint8_t pwm) {
    executeTimedMove(&mecanumCar::L_Move, duration_ms, pwm);
}

void rotateRightForMs(unsigned long duration_ms, uint8_t pwm) {
    executeTimedMove(&mecanumCar::Turn_Right, duration_ms, pwm);
}

void rotateLeftForMs(unsigned long duration_ms, uint8_t pwm) {
    executeTimedMove(&mecanumCar::Turn_Left, duration_ms, pwm);
}

// ============================================================================
// DISTANCE / ANGLE-BASED MOVEMENT FUNCTIONS
// ============================================================================

void moveForwardCm(float distance_cm, uint8_t pwm) {
    unsigned long duration_ms = estimateDurationMs(distance_cm, FORWARD_SPEED_CM_PER_SEC, pwm);
    moveForwardForMs(duration_ms, pwm);
}

void moveBackwardCm(float distance_cm, uint8_t pwm) {
    unsigned long duration_ms = estimateDurationMs(distance_cm, FORWARD_SPEED_CM_PER_SEC, pwm);
    moveBackwardForMs(duration_ms, pwm);
}

void strafeRightCm(float distance_cm, uint8_t pwm) {
    unsigned long duration_ms = estimateDurationMs(distance_cm, STRAFE_SPEED_CM_PER_SEC, pwm);
    strafeRightForMs(duration_ms, pwm);
}

void strafeLeftCm(float distance_cm, uint8_t pwm) {
    unsigned long duration_ms = estimateDurationMs(distance_cm, STRAFE_SPEED_CM_PER_SEC, pwm);
    strafeLeftForMs(duration_ms, pwm);
}

void rotateRightDeg(float angle_deg, uint8_t pwm) {
    unsigned long duration_ms = estimateDurationMs(angle_deg, ROTATE_SPEED_DEG_PER_SEC, pwm);
    rotateRightForMs(duration_ms, pwm);
}

void rotateLeftDeg(float angle_deg, uint8_t pwm) {
    unsigned long duration_ms = estimateDurationMs(angle_deg, ROTATE_SPEED_DEG_PER_SEC, pwm);
    rotateLeftForMs(duration_ms, pwm);
}
