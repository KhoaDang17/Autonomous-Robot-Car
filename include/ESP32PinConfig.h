#ifndef ESP32_PIN_CONFIG_H
#define ESP32_PIN_CONFIG_H

#include <Arduino.h>

// ============================================================================
// 1. SERIAL COMMUNICATION (DFROBOT FIREBEETLE 2 ESP32-C6)
// ============================================================================

// USB-C CDC Serial baud rate (PC Serial Monitor debugging)
#define DEBUG_SERIAL_BAUD 115200

// ============================================================================
// 2. THREE FRONT ULTRASONIC SENSORS (TRAPEZOID ARRAY)
// ============================================================================
// Array index mapping: 0 = Front-Left, 1 = Front-Center, 2 = Front-Right
#define NUM_ULTRASONIC_SENSORS 3
#define US_LEFT_IDX   0
#define US_CENTER_IDX 1
#define US_RIGHT_IDX  2

const int TRIG_PINS[NUM_ULTRASONIC_SENSORS] = {18, 14, 3};
const int ECHO_PINS[NUM_ULTRASONIC_SENSORS] = {1, 2, 6};

// Pulse timeout (~25 ms corresponds to ~400 cm max range) and cross-talk pause
#define ULTRASONIC_TIMEOUT_US    25000UL
#define MAX_VALID_DISTANCE_CM    400.0f
#define ULTRASONIC_INTER_PING_MS 5

// Default obstacle detection threshold (cm) used by UltrasonicSensor::isObstacleDetected
#define SAFE_FRONT_DISTANCE_CM   35.0f

#endif // ESP32_PIN_CONFIG_H
