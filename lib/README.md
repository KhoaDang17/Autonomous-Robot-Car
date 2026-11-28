# Firmware Libraries (`lib/`) — API Reference & Code Walkthrough

Modular firmware components are organized under `lib/` as private PlatformIO libraries.

---

## [`UltrasonicSensor/`](UltrasonicSensor/) — 3-Sensor Trapezoid Array Driver

Manages the 3 front HC-SR04 sensors wired to `TRIG_PINS[3] = {18, 14, 3}` and `ECHO_PINS[3] = {1, 2, 6}`:

| Function / Struct | Description | Usage Example |
| :--- | :--- | :--- |
| `struct UltrasonicArrayData` | Holds `left_cm`, `center_cm`, `right_cm`. | `UltrasonicArrayData us = readAllUltrasonicSensors();` |
| `initUltrasonicSensors()` | Configures all `TRIG_PINS` (`OUTPUT`, `LOW`) and `ECHO_PINS` (`INPUT`). | `initUltrasonicSensors();` |
| `readSingleUltrasonicCm(idx)` | Reads one sensor (`US_LEFT_IDX`, `US_CENTER_IDX`, `US_RIGHT_IDX`). | `float front = readSingleUltrasonicCm(US_CENTER_IDX);` |
| `readAllUltrasonicSensors()` | Sequentially polls Left $\rightarrow$ Center $\rightarrow$ Right with `5 ms` cross-talk delay. | `UltrasonicArrayData d = readAllUltrasonicSensors();` |
| `isObstacleDetected(dist, thresh)` | Returns `true` if `0 < dist < thresh`. | `if (isObstacleDetected(front, 30.0f)) { ... }` |

**Internal Walkthrough (`UltrasonicSensor.cpp`):**
1. **`readSingleUltrasonicCm(uint8_t sensor_index)`** sends a $10\ \mu\text{s}$ `HIGH` trigger pulse and measures the echo width via `pulseIn(echo_pin, HIGH, ULTRASONIC_TIMEOUT_US)` (`25000 us` cap).
2. **Invalid/Timeout Handling:** If `duration_us == 0` (no echo returned within $25\text{ ms}$) or the computed distance exceeds `400.0 cm`, it returns `MAX_VALID_DISTANCE_CM` (`400.0f`) instead of `0.0f`, preventing false detections in wide open areas.
3. **Distance Formula:** $\text{distance (cm)} = \frac{\text{duration\_us} \times 0.0343}{2}$.
4. **`readAllUltrasonicSensors()`** waits `ULTRASONIC_INTER_PING_MS` (`5 ms`) between firing adjacent sensors so residual sound waves dissipate before the next receiver listens (preventing acoustic cross-talk).
