#include <Arduino.h>
#include "ArduinoPinConfig.h"
#include "CarMotion.h"

// ============================================================================
// STANDALONE ARDUINO MOTOR TEST PARAMETERS
// ============================================================================
constexpr uint8_t       TEST_PWM         = 100;   // Motor speed (0 - 255)
constexpr unsigned long TEST_DURATION_MS = 1000;  // Duration for time-based test moves (ms)
constexpr float         TEST_DISTANCE_CM = 30.0f; // Target distance for linear/strafe moves (cm)
constexpr float         TEST_ROTATE_DEG  = 90.0f; // Target angle for rotation moves (degrees)
constexpr unsigned long STEP_PAUSE_MS    = 1000;  // Pause between individual moves (ms)
constexpr unsigned long CYCLE_PAUSE_MS   = 3000;  // Pause before repeating the full cycle (ms)

// Helper to log a timed step, run it, and pause afterward
static void runTimedStep(const char* label, void (*move_fn)(unsigned long, uint8_t)) {
    Serial.print(F("  -> "));
    Serial.print(label);
    Serial.print(F(" (duration="));
    Serial.print(TEST_DURATION_MS);
    Serial.print(F(" ms, pwm="));
    Serial.print(TEST_PWM);
    Serial.println(F(")"));

    move_fn(TEST_DURATION_MS, TEST_PWM);
    delay(STEP_PAUSE_MS);
}

// Helper to log a distance/angle step, run it, and pause afterward
static void runTargetStep(const char* label, float target, const char* unit, void (*move_fn)(float, uint8_t)) {
    Serial.print(F("  -> "));
    Serial.print(label);
    Serial.print(F(" (target="));
    Serial.print(target, 1);
    Serial.print(F(" "));
    Serial.print(unit);
    Serial.print(F(", pwm="));
    Serial.print(TEST_PWM);
    Serial.println(F(")"));

    move_fn(target, TEST_PWM);
    delay(STEP_PAUSE_MS);
}

void setup() {
    Serial.begin(ARDUINO_SERIAL_BAUD);
    initCarMotion(); // Includes 1000 ms driver startup delay and stops all motors

    Serial.println(F("=================================================="));
    Serial.println(F("  Arduino Uno Mecanum Car - Standalone Motor Test "));
    Serial.println(F("=================================================="));
    Serial.print(F("Software I2C pins: SDA=D"));
    Serial.print(CAR_I2C_SDA_PIN);
    Serial.print(F(", SCL=D"));
    Serial.println(CAR_I2C_SCL_PIN);
    Serial.print(F("Calibration Ref PWM: "));
    Serial.print(CALIBRATION_REF_PWM);
    Serial.print(F(" | Forward: "));
    Serial.print(FORWARD_SPEED_CM_PER_SEC, 1);
    Serial.print(F(" cm/s | Strafe: "));
    Serial.print(STRAFE_SPEED_CM_PER_SEC, 1);
    Serial.print(F(" cm/s | Rotate: "));
    Serial.print(ROTATE_SPEED_DEG_PER_SEC, 1);
    Serial.println(F(" deg/s"));
    Serial.println(F("Starting continuous test loop in 2 seconds..."));

    delay(2000);
}

void loop() {
    // ------------------------------------------------------------------------
    // PHASE 1: TIME-BASED MOVEMENT TEST
    // ------------------------------------------------------------------------
    Serial.println(F("\n[Phase 1] Time-based movement test"));
    runTimedStep("Move Forward",  moveForwardForMs);
    runTimedStep("Move Backward", moveBackwardForMs);
    runTimedStep("Strafe Right",  strafeRightForMs);
    runTimedStep("Strafe Left",   strafeLeftForMs);
    runTimedStep("Rotate Right",  rotateRightForMs);
    runTimedStep("Rotate Left",   rotateLeftForMs);

    // ------------------------------------------------------------------------
    // PHASE 2: DISTANCE & ANGLE-BASED MOVEMENT TEST
    // ------------------------------------------------------------------------
    Serial.println(F("\n[Phase 2] Distance & angle-based movement test"));
    runTargetStep("Move Forward",  TEST_DISTANCE_CM, "cm",  moveForwardCm);
    runTargetStep("Move Backward", TEST_DISTANCE_CM, "cm",  moveBackwardCm);
    runTargetStep("Strafe Right",  TEST_DISTANCE_CM, "cm",  strafeRightCm);
    runTargetStep("Strafe Left",   TEST_DISTANCE_CM, "cm",  strafeLeftCm);
    runTargetStep("Rotate Right",  TEST_ROTATE_DEG,  "deg", rotateRightDeg);
    runTargetStep("Rotate Left",   TEST_ROTATE_DEG,  "deg", rotateLeftDeg);

    stopCar();
    Serial.println(F("\nCycle complete. Pausing 3 seconds before repeating..."));
    delay(CYCLE_PAUSE_MS);
}
