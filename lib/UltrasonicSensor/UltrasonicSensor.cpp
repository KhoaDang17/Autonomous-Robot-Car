#include "UltrasonicSensor.h"
#include <math.h>
#include <driver/gpio.h>

// ============================================================================
// NON-BLOCKING ISR + ROUND-ROBIN HC-SR04 ARRAY (ZERO pulseIn() BLOCKING)
// ============================================================================

struct UltrasonicChannelState {
    volatile uint32_t rise_us;
    volatile uint32_t pulse_us;
    volatile bool     armed;
    volatile bool     rising_seen;
    volatile bool     echo_ready;

    float             median_buf[ULTRASONIC_MEDIAN_WINDOW];
    uint8_t           median_count;
    uint8_t           median_idx;
    float             filtered_cm;
    unsigned long     last_update_ms;
    bool              has_sample;
};

static UltrasonicChannelState channels[NUM_ULTRASONIC_SENSORS];
static portMUX_TYPE           us_mux = portMUX_INITIALIZER_UNLOCKED;

// Fire Left (-60) -> Right (+60) -> Center (0) to maximize acoustic separation
static constexpr uint8_t PING_ORDER[NUM_ULTRASONIC_SENSORS] = {
    US_LEFT_IDX, US_RIGHT_IDX, US_CENTER_IDX
};

static uint8_t       rr_step            = 0;
static int8_t        active_ping_idx    = -1;
static uint32_t      ping_trigger_us    = 0;
static unsigned long last_ping_start_ms = 0;

// IRAM-resident CHANGE ISR: records rising/falling timestamps using micros()
// without blocking CPU or interfering with 460800 bps RPLiDAR UART RX.
static void IRAM_ATTR ultrasonicEchoISR(void* arg) {
    uint8_t idx = static_cast<uint8_t>(reinterpret_cast<uintptr_t>(arg));
    if (idx >= NUM_ULTRASONIC_SENSORS) {
        return;
    }

    UltrasonicChannelState& ch = channels[idx];
    if (!ch.armed) {
        return;
    }

    uint32_t now_us = micros();
    int level = gpio_get_level(static_cast<gpio_num_t>(ECHO_PINS[idx]));

    if (level != 0) {
        if (!ch.rising_seen) {
            ch.rise_us     = now_us;
            ch.rising_seen = true;
        }
    } else {
        if (ch.rising_seen && !ch.echo_ready) {
            ch.pulse_us   = now_us - ch.rise_us;
            ch.echo_ready = true;
            ch.armed      = false;
        }
    }
}

static float computeMedian3(float a, float b, float c) {
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    return b;
}

static void pushSampleToChannel(uint8_t idx, float raw_cm, unsigned long now_ms) {
    UltrasonicChannelState& ch = channels[idx];
    ch.median_buf[ch.median_idx] = raw_cm;
    ch.median_idx = (ch.median_idx + 1) % ULTRASONIC_MEDIAN_WINDOW;
    if (ch.median_count < ULTRASONIC_MEDIAN_WINDOW) {
        ch.median_count++;
    }

    float result_cm = raw_cm;
    if (ch.median_count == 2) {
        // Conservative min with 2 samples for fast obstacle reaction after reset
        result_cm = fminf(ch.median_buf[0], ch.median_buf[1]);
    } else if (ch.median_count >= 3) {
        result_cm = computeMedian3(ch.median_buf[0], ch.median_buf[1], ch.median_buf[2]);
    }

    portENTER_CRITICAL(&us_mux);
    ch.filtered_cm    = result_cm;
    ch.last_update_ms = now_ms;
    ch.has_sample     = true;
    portEXIT_CRITICAL(&us_mux);
}

static void triggerSensorNonBlocking(uint8_t idx) {
    int trig_pin = TRIG_PINS[idx];
    int echo_pin = ECHO_PINS[idx];

    // Guard: if ECHO is already HIGH (stuck or disconnected wire), skip trigger
    if (gpio_get_level(static_cast<gpio_num_t>(echo_pin)) != 0) {
        return;
    }

    UltrasonicChannelState& ch = channels[idx];
    portENTER_CRITICAL(&us_mux);
    ch.rise_us     = 0;
    ch.pulse_us    = 0;
    ch.rising_seen = false;
    ch.echo_ready  = false;
    ch.armed       = true;
    portEXIT_CRITICAL(&us_mux);

    // Clean 10 us trigger pulse (~0.45 byte duration at 460800 bps -> safe for UART0)
    digitalWrite(trig_pin, LOW);
    delayMicroseconds(2);
    digitalWrite(trig_pin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trig_pin, LOW);

    ping_trigger_us    = micros();
    active_ping_idx    = static_cast<int8_t>(idx);
}

void resetUltrasonicFilter() {
    portENTER_CRITICAL(&us_mux);
    for (uint8_t i = 0; i < NUM_ULTRASONIC_SENSORS; i++) {
        channels[i].armed          = false;
        channels[i].rising_seen    = false;
        channels[i].echo_ready     = false;
        channels[i].median_count   = 0;
        channels[i].median_idx     = 0;
        channels[i].filtered_cm    = MAX_VALID_DISTANCE_CM;
        channels[i].last_update_ms = 0;
        channels[i].has_sample     = false;
        for (uint8_t j = 0; j < ULTRASONIC_MEDIAN_WINDOW; j++) {
            channels[i].median_buf[j] = MAX_VALID_DISTANCE_CM;
        }
    }
    portEXIT_CRITICAL(&us_mux);
    active_ping_idx = -1;
}

void initUltrasonicSensors() {
    resetUltrasonicFilter();

    for (uint8_t i = 0; i < NUM_ULTRASONIC_SENSORS; i++) {
        pinMode(TRIG_PINS[i], OUTPUT);
        digitalWrite(TRIG_PINS[i], LOW);
        pinMode(ECHO_PINS[i], INPUT);
        attachInterruptArg(
            digitalPinToInterrupt(ECHO_PINS[i]),
            ultrasonicEchoISR,
            reinterpret_cast<void*>(static_cast<uintptr_t>(i)),
            CHANGE
        );
    }

    rr_step            = 0;
    active_ping_idx    = -1;
    last_ping_start_ms = 0;
}

void updateUltrasonicSensors() {
    unsigned long now_ms = millis();
    uint32_t      now_us = micros();

    // 1. Check active ping completion or timeout
    if (active_ping_idx >= 0) {
        uint8_t idx = static_cast<uint8_t>(active_ping_idx);
        bool     ready    = false;
        uint32_t pulse_us = 0;

        portENTER_CRITICAL(&us_mux);
        ready    = channels[idx].echo_ready;
        pulse_us = channels[idx].pulse_us;
        portEXIT_CRITICAL(&us_mux);

        if (ready) {
            float dist_cm = (static_cast<float>(pulse_us) * 0.0343f) * 0.5f;
            if (dist_cm < MIN_VALID_DISTANCE_CM || dist_cm > MAX_VALID_DISTANCE_CM) {
                dist_cm = MAX_VALID_DISTANCE_CM;
            }
            pushSampleToChannel(idx, dist_cm, now_ms);
            active_ping_idx = -1;
        } else if (static_cast<uint32_t>(now_us - ping_trigger_us) >= ULTRASONIC_TIMEOUT_US) {
            // Timed out waiting for echo -> treat as clear space
            portENTER_CRITICAL(&us_mux);
            channels[idx].armed = false;
            portEXIT_CRITICAL(&us_mux);

            pushSampleToChannel(idx, MAX_VALID_DISTANCE_CM, now_ms);
            active_ping_idx = -1;
        }
    }

    // 2. Round-robin trigger next sensor every ULTRASONIC_PING_INTERVAL_MS (35 ms)
    if (active_ping_idx < 0 && (now_ms - last_ping_start_ms >= ULTRASONIC_PING_INTERVAL_MS)) {
        uint8_t next_idx = PING_ORDER[rr_step];
        rr_step = (rr_step + 1) % NUM_ULTRASONIC_SENSORS;
        last_ping_start_ms = now_ms;
        triggerSensorNonBlocking(next_idx);
    }
}

UltrasonicArrayData getUltrasonicData() {
    UltrasonicArrayData out;
    unsigned long now_ms = millis();

    portENTER_CRITICAL(&us_mux);
    for (uint8_t i = 0; i < NUM_ULTRASONIC_SENSORS; i++) {
        float cm = channels[i].filtered_cm;
        out.dist_mm[i]        = cm * 10.0f;
        out.last_update_ms[i] = channels[i].last_update_ms;
        out.fresh[i]          = channels[i].has_sample &&
                                ((now_ms - channels[i].last_update_ms) <= ULTRASONIC_FRESH_MAX_AGE_MS);
    }
    portEXIT_CRITICAL(&us_mux);

    out.left_cm   = out.dist_mm[US_LEFT_IDX]   * 0.1f;
    out.center_cm = out.dist_mm[US_CENTER_IDX] * 0.1f;
    out.right_cm  = out.dist_mm[US_RIGHT_IDX]  * 0.1f;

    // Direct hardware-latency emergency stop bypass (bumper-relative, does not wait for 100 ms LiDAR scan)
    bool center_emerg = out.fresh[US_CENTER_IDX] &&
                        (out.dist_mm[US_CENTER_IDX] >= US_FUSION_MIN_MM) &&
                        (out.dist_mm[US_CENTER_IDX] < US_EMERGENCY_BUMPER_MM);
    bool left_crit    = out.fresh[US_LEFT_IDX] &&
                        (out.dist_mm[US_LEFT_IDX] >= US_FUSION_MIN_MM) &&
                        (out.dist_mm[US_LEFT_IDX] < US_SIDE_CRIT_BUMPER_MM);
    bool right_crit   = out.fresh[US_RIGHT_IDX] &&
                        (out.dist_mm[US_RIGHT_IDX] >= US_FUSION_MIN_MM) &&
                        (out.dist_mm[US_RIGHT_IDX] < US_SIDE_CRIT_BUMPER_MM);

    out.emergency_close = center_emerg || (left_crit && right_crit);
    return out;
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
