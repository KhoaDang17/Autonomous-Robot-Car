#include "CarMotion.h"
#include "ImuHeading.h"
#include "MecanumCar_v2.h"

#include <math.h>

// Single static driver instance using Software I2C pins from ArduinoPinConfig.h
static mecanumCar car(CAR_I2C_SDA_PIN, CAR_I2C_SCL_PIN);
static bool imu_available = false;

/**
 * Run a constant (vx, vy, omega) drive for duration_ms while keeping the
 * 100 Hz IMU heading filter updated when the IMU is connected.
 */
static void executeOpenOrTrackedSpin(int omega, unsigned long duration_ms) {
    if (duration_ms == 0 || omega == 0) {
        car.Stop();
        return;
    }

    if (!imu_available) {
        driveMecanum(0, 0, omega);
        delay(duration_ms);
        car.Stop();
        return;
    }

    unsigned long start_ms = millis();
    unsigned long prev_us  = micros();
    driveMecanum(0, 0, omega);

    while (millis() - start_ms < duration_ms) {
        unsigned long now_us = micros();
        if (now_us - prev_us < CONTROL_LOOP_PERIOD_US) {
            continue;
        }
        float dt = static_cast<float>(now_us - prev_us) * 1e-6f;
        prev_us = now_us;
        updateImuHeading(dt);
    }
    car.Stop();
}

void initCarMotion() {
    car.Init();
    car.Stop();
    imu_available = initImuHeading();
}

bool isCarImuReady() {
    return imu_available;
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

void driveMecanum(int vx, int vy, int omega) {
    int u_ul = vx + vy - omega;
    int u_ll = vx - vy - omega;
    int u_ur = vx - vy + omega;
    int u_lr = vx + vy + omega;

    // Normalize proportionally if any wheel command exceeds 255 to preserve direction
    int max_val = max(max(abs(u_ul), abs(u_ll)), max(abs(u_ur), abs(u_lr)));
    if (max_val > 255) {
        u_ul = static_cast<int>((static_cast<long>(u_ul) * 255L) / max_val);
        u_ll = static_cast<int>((static_cast<long>(u_ll) * 255L) / max_val);
        u_ur = static_cast<int>((static_cast<long>(u_ur) * 255L) / max_val);
        u_lr = static_cast<int>((static_cast<long>(u_lr) * 255L) / max_val);
    }

    car.Motor_Upper_L(u_ul >= 0, abs(u_ul));
    car.Motor_Lower_L(u_ll >= 0, abs(u_ll));
    car.Motor_Upper_R(u_ur >= 0, abs(u_ur));
    car.Motor_Lower_R(u_lr >= 0, abs(u_lr));
}

unsigned long estimateDurationMs(float target_amount, float speed_at_ref_pwm, uint8_t pwm) {
    if (target_amount <= 0.0f || speed_at_ref_pwm <= 0.0f || pwm == 0) {
        return 0;
    }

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

void moveWithHeadingHoldMs(int vx, int vy, unsigned long duration_ms) {
    if (duration_ms == 0 || (vx == 0 && vy == 0)) {
        car.Stop();
        return;
    }

    if (!imu_available) {
        driveMecanum(vx, vy, 0);
        delay(duration_ms);
        car.Stop();
        return;
    }

    float target_yaw = getImuState().yaw_deg;
    unsigned long start_ms = millis();
    unsigned long prev_us  = micros();

    driveMecanum(vx, vy, 0);

    while (millis() - start_ms < duration_ms) {
        unsigned long now_us = micros();
        if (now_us - prev_us < CONTROL_LOOP_PERIOD_US) {
            continue;
        }
        float dt = static_cast<float>(now_us - prev_us) * 1e-6f;
        prev_us = now_us;

        ImuState st = updateImuHeading(dt);
        float err = wrapAngle180(target_yaw - st.yaw_deg);
        int omega = constrain(
            static_cast<int>(HEADING_HOLD_KP * err - HEADING_HOLD_KD * st.gyro_z_dps),
            -HEADING_HOLD_MAX_CORR,
            HEADING_HOLD_MAX_CORR
        );
        driveMecanum(vx, vy, omega);
    }

    car.Stop();
}

void rotateByDegClosedLoop(float delta_deg, uint8_t max_pwm, unsigned long timeout_ms) {
    if (fabsf(delta_deg) <= ROTATE_TOLERANCE_DEG || max_pwm == 0) {
        car.Stop();
        return;
    }

    // Fallback to open-loop timed rotation when IMU is absent
    if (!imu_available) {
        unsigned long duration_ms = estimateDurationMs(
            fabsf(delta_deg), ROTATE_SPEED_DEG_PER_SEC, max_pwm
        );
        int omega = (delta_deg >= 0.0f) ? static_cast<int>(max_pwm) : -static_cast<int>(max_pwm);
        executeOpenOrTrackedSpin(omega, duration_ms);
        return;
    }

    float target_yaw = wrapAngle180(getImuState().yaw_deg + delta_deg);
    int min_pwm = min(static_cast<int>(ROTATE_MIN_PWM), static_cast<int>(max_pwm));
    int settled_ticks = 0;

    unsigned long start_ms = millis();
    unsigned long prev_us  = micros();

    while (millis() - start_ms < timeout_ms) {
        unsigned long now_us = micros();
        if (now_us - prev_us < CONTROL_LOOP_PERIOD_US) {
            continue;
        }
        float dt = static_cast<float>(now_us - prev_us) * 1e-6f;
        prev_us = now_us;

        ImuState st = updateImuHeading(dt);
        float err = wrapAngle180(target_yaw - st.yaw_deg);

        if (fabsf(err) <= ROTATE_TOLERANCE_DEG) {
            car.Stop();
            if (++settled_ticks >= ROTATE_SETTLE_TICKS) {
                break;
            }
            continue;
        }
        settled_ticks = 0;

        int mag_pwm = constrain(
            static_cast<int>(fabsf(err) * ROTATE_KP),
            min_pwm,
            static_cast<int>(max_pwm)
        );
        int omega = (err > 0.0f) ? mag_pwm : -mag_pwm;
        driveMecanum(0, 0, omega);
    }

    car.Stop();
}

// ============================================================================
// TIME-BASED MOVEMENT FUNCTIONS
// ============================================================================

void moveForwardForMs(unsigned long duration_ms, uint8_t pwm) {
    moveWithHeadingHoldMs(static_cast<int>(pwm), 0, duration_ms);
}

void moveBackwardForMs(unsigned long duration_ms, uint8_t pwm) {
    moveWithHeadingHoldMs(-static_cast<int>(pwm), 0, duration_ms);
}

void strafeRightForMs(unsigned long duration_ms, uint8_t pwm) {
    moveWithHeadingHoldMs(0, static_cast<int>(pwm), duration_ms);
}

void strafeLeftForMs(unsigned long duration_ms, uint8_t pwm) {
    moveWithHeadingHoldMs(0, -static_cast<int>(pwm), duration_ms);
}

void rotateRightForMs(unsigned long duration_ms, uint8_t pwm) {
    executeOpenOrTrackedSpin(-static_cast<int>(pwm), duration_ms);
}

void rotateLeftForMs(unsigned long duration_ms, uint8_t pwm) {
    executeOpenOrTrackedSpin(static_cast<int>(pwm), duration_ms);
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
    rotateByDegClosedLoop(-fabsf(angle_deg), pwm);
}

void rotateLeftDeg(float angle_deg, uint8_t pwm) {
    rotateByDegClosedLoop(fabsf(angle_deg), pwm);
}
