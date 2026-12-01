#ifndef ULTRASONIC_SENSOR_H
#define ULTRASONIC_SENSOR_H

#include <Arduino.h>
#include "ESP32PinConfig.h"

// Distance measurements (cm) from the 3 front trapezoid (/-\) HC-SR04 sensors:
//   - left_cm   : Sensor 0 at -60 deg (TRIG=3,  ECHO=2)
//   - center_cm : Sensor 1 at   0 deg (TRIG=18, ECHO=6)
//   - right_cm  : Sensor 2 at +60 deg (TRIG=19, ECHO=20)
struct UltrasonicArrayData {
    float left_cm;
    float center_cm;
    float right_cm;
};

// Configure TRIG_PINS as OUTPUT and ECHO_PINS as INPUT for all 3 sensors,
// and clear the median filter history.
void initUltrasonicSensors();

// Reset the sliding median filter buffers (call after rotating to flush stale data).
void resetUltrasonicFilter();

// Trigger one sensor by index (US_LEFT_IDX, US_CENTER_IDX, US_RIGHT_IDX)
// and return raw radial distance in cm (returns MAX_VALID_DISTANCE_CM on timeout).
float readSingleUltrasonicCm(uint8_t sensor_index);

// Sequentially read Left, Center, and Right sensors (raw readings) with a short
// cross-talk pause between pings.
UltrasonicArrayData readAllUltrasonicSensors();

// Read all 3 sensors, push into a 3-sample sliding median filter per channel,
// and return denoised distances (rejects single-frame echo spikes).
UltrasonicArrayData readFilteredUltrasonicSensors();

// Take `samples` consecutive full scans to populate a fresh median snapshot
// (useful right after stopping or finishing a turn).
UltrasonicArrayData scanFreshUltrasonicSensors(uint8_t samples = ULTRASONIC_MEDIAN_WINDOW);

// Return true if distance_cm is valid (> 0) and closer than threshold_cm.
bool isObstacleDetected(float distance_cm, float threshold_cm = SAFE_FRONT_DISTANCE_CM);

// Project radial distance from sensor_index onto robot-frame 2D coordinates (cm):
//   x_cm : lateral offset (+right, -left)
//   y_cm : forward distance straight ahead
void projectUltrasonicTo2D(uint8_t sensor_index, float distance_cm, float& x_cm, float& y_cm);

#endif // ULTRASONIC_SENSOR_H
