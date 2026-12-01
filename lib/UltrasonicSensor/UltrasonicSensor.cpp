#include "UltrasonicSensor.h"
#include <math.h>

// Sliding 3-sample ring buffer per sensor for spike-free median filtering
static float   median_buf[NUM_ULTRASONIC_SENSORS][ULTRASONIC_MEDIAN_WINDOW];
static uint8_t median_count[NUM_ULTRASONIC_SENSORS] = {0, 0, 0};
static uint8_t median_idx[NUM_ULTRASONIC_SENSORS]   = {0, 0, 0};

static float computeMedian3(float a, float b, float c) {
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    return b;
}

static float pushAndFilter(uint8_t sensor_index, float raw_cm) {
    if (sensor_index >= NUM_ULTRASONIC_SENSORS) {
        return MAX_VALID_DISTANCE_CM;
    }

    median_buf[sensor_index][median_idx[sensor_index]] = raw_cm;
    median_idx[sensor_index] = (median_idx[sensor_index] + 1) % ULTRASONIC_MEDIAN_WINDOW;
    if (median_count[sensor_index] < ULTRASONIC_MEDIAN_WINDOW) {
        median_count[sensor_index]++;
    }

    uint8_t count = median_count[sensor_index];
    if (count == 1) {
        return median_buf[sensor_index][0];
    }
    if (count == 2) {
        // With 2 samples, prefer the closer reading for safety if both are valid
        return fminf(median_buf[sensor_index][0], median_buf[sensor_index][1]);
    }
    return computeMedian3(
        median_buf[sensor_index][0],
        median_buf[sensor_index][1],
        median_buf[sensor_index][2]
    );
}

void resetUltrasonicFilter() {
    for (uint8_t i = 0; i < NUM_ULTRASONIC_SENSORS; i++) {
        median_count[i] = 0;
        median_idx[i]   = 0;
        for (uint8_t j = 0; j < ULTRASONIC_MEDIAN_WINDOW; j++) {
            median_buf[i][j] = MAX_VALID_DISTANCE_CM;
        }
    }
}

void initUltrasonicSensors() {
    for (uint8_t i = 0; i < NUM_ULTRASONIC_SENSORS; i++) {
        pinMode(TRIG_PINS[i], OUTPUT);
        pinMode(ECHO_PINS[i], INPUT);
        digitalWrite(TRIG_PINS[i], LOW);
    }
    resetUltrasonicFilter();
}

float readSingleUltrasonicCm(uint8_t sensor_index) {
    if (sensor_index >= NUM_ULTRASONIC_SENSORS) {
        return MAX_VALID_DISTANCE_CM;
    }

    int trig_pin = TRIG_PINS[sensor_index];
    int echo_pin = ECHO_PINS[sensor_index];

    // Send a clean 10-microsecond HIGH trigger pulse
    digitalWrite(trig_pin, LOW);
    delayMicroseconds(2);
    digitalWrite(trig_pin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trig_pin, LOW);

    // Measure echo pulse width in microseconds (bounded by timeout)
    unsigned long duration_us = pulseIn(echo_pin, HIGH, ULTRASONIC_TIMEOUT_US);

    // Treat missing echo (0 us) as clear space rather than false 0 cm obstacle
    if (duration_us == 0) {
        return MAX_VALID_DISTANCE_CM;
    }

    // Distance (cm) = (time_us * 0.0343 cm/us) / 2
    float distance_cm = (duration_us * 0.0343f) * 0.5f;

    if (distance_cm < MIN_VALID_DISTANCE_CM || distance_cm > MAX_VALID_DISTANCE_CM) {
        return MAX_VALID_DISTANCE_CM;
    }

    return distance_cm;
}

UltrasonicArrayData readAllUltrasonicSensors() {
    UltrasonicArrayData result;

    // Trigger sensors sequentially (Left -> Right -> Center) to maximize
    // acoustic separation between the two angled side sensors and the center.
    result.left_cm = readSingleUltrasonicCm(US_LEFT_IDX);
    delay(ULTRASONIC_INTER_PING_MS);

    result.right_cm = readSingleUltrasonicCm(US_RIGHT_IDX);
    delay(ULTRASONIC_INTER_PING_MS);

    result.center_cm = readSingleUltrasonicCm(US_CENTER_IDX);
    delay(ULTRASONIC_INTER_PING_MS);

    return result;
}

UltrasonicArrayData readFilteredUltrasonicSensors() {
    UltrasonicArrayData raw = readAllUltrasonicSensors();
    UltrasonicArrayData filtered;
    filtered.left_cm   = pushAndFilter(US_LEFT_IDX,   raw.left_cm);
    filtered.center_cm = pushAndFilter(US_CENTER_IDX, raw.center_cm);
    filtered.right_cm  = pushAndFilter(US_RIGHT_IDX,  raw.right_cm);
    return filtered;
}

UltrasonicArrayData scanFreshUltrasonicSensors(uint8_t samples) {
    resetUltrasonicFilter();
    if (samples == 0) {
        samples = 1;
    }
    UltrasonicArrayData result = {MAX_VALID_DISTANCE_CM, MAX_VALID_DISTANCE_CM, MAX_VALID_DISTANCE_CM};
    for (uint8_t i = 0; i < samples; i++) {
        result = readFilteredUltrasonicSensors();
    }
    return result;
}

bool isObstacleDetected(float distance_cm, float threshold_cm) {
    return (distance_cm > 0.0f && distance_cm < threshold_cm);
}

void projectUltrasonicTo2D(uint8_t sensor_index, float distance_cm, float& x_cm, float& y_cm) {
    if (sensor_index >= NUM_ULTRASONIC_SENSORS || distance_cm >= MAX_VALID_DISTANCE_CM) {
        x_cm = 0.0f;
        y_cm = MAX_VALID_DISTANCE_CM;
        return;
    }
    float rad = US_ANGLES_DEG[sensor_index] * DEG_TO_RAD;
    x_cm = distance_cm * sinf(rad);
    y_cm = distance_cm * cosf(rad);
}
