#ifndef ULTRASONIC_SENSOR_H
#define ULTRASONIC_SENSOR_H

#include <Arduino.h>
#include "ESP32PinConfig.h"

// Non-blocking, interrupt-driven distance measurements from the 3 front
// trapezoid (/-\) HC-SR04 sensors:
//   - index 0 (Left)   : -60 deg (TRIG=3,  ECHO=2)
//   - index 1 (Center) :   0 deg (TRIG=18, ECHO=6)
//   - index 2 (Right)  : +60 deg (TRIG=19, ECHO=20)
struct UltrasonicArrayData {
    float         left_cm;
    float         center_cm;
    float         right_cm;
    float         dist_mm[NUM_ULTRASONIC_SENSORS];         // Filtered distance (mm)
    unsigned long last_update_ms[NUM_ULTRASONIC_SENSORS];  // millis() of last completed echo/timeout
    bool          fresh[NUM_ULTRASONIC_SENSORS];           // True if updated within ULTRASONIC_FRESH_MAX_AGE_MS
    bool          emergency_close;                         // Direct safety bypass flag (< D_EMERGENCY_MM)
};

// Configure TRIG/ECHO pins, attach CHANGE interrupts (IRAM_ATTR) on all 3 ECHO
// pins, and reset the 3-sample median filter buffers. NEVER uses pulseIn().
void initUltrasonicSensors();

// Reset sliding median filter history and freshness flags (e.g., after rotating).
void resetUltrasonicFilter();

// Non-blocking round-robin scheduler (35 ms inter-ping spacing, L -> R -> C).
// Call frequently (e.g., every 10 ms from controlTask) to process completed ISR
// echo captures, enforce echo timeouts, and trigger the next sensor.
void updateUltrasonicSensors();

// Return the latest denoised & timestamp-checked ultrasonic snapshot (thread-safe).
UltrasonicArrayData getUltrasonicData();

// Convenience wrapper: returns true if distance_cm is valid (> 0) and < threshold_cm.
bool isObstacleDetected(float distance_cm, float threshold_cm = SAFE_FRONT_DISTANCE_CM);

// Project radial distance from sensor_index onto robot-frame 2D coordinates (cm):
//   x_cm : lateral offset (+right, -left)
//   y_cm : forward distance straight ahead
void projectUltrasonicTo2D(uint8_t sensor_index, float distance_cm, float& x_cm, float& y_cm);

#endif // ULTRASONIC_SENSOR_H
