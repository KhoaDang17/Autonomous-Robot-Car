# Hardware Pinouts & Configuration Headers (`include/`)

This folder centralizes hardware pin assignments and ultrasonic sensor configuration constants. Because `platformio.ini` sets `-Iinclude` in `[env]`, every library in `lib/` and entry point in `src/` can include these headers directly.

---

## [`ESP32PinConfig.h`](ESP32PinConfig.h) — FireBeetle 2 ESP32-C6 Configuration

All hardware pins and ultrasonic parameters for `env:firebeetle2_esp32c6` are defined here:

### Serial Interface
| Macro | Value | Description |
| :--- | :---: | :--- |
| `DEBUG_SERIAL_BAUD` | `115200` | USB-C CDC Serial Monitor speed. |

### 3 Trapezoid Ultrasonic Sensors
| Array Index | Constant | `TRIG_PINS[i]` | `ECHO_PINS[i]` | Mounting Position |
| :---: | :--- | :---: | :---: | :--- |
| `0` | `US_LEFT_IDX` | `GPIO 18` | `GPIO 1` | Front-Left trapezoid angle |
| `1` | `US_CENTER_IDX` | `GPIO 14` | `GPIO 2` | Front-Center straight ahead |
| `2` | `US_RIGHT_IDX` | `GPIO 3` | `GPIO 6` | Front-Right trapezoid angle |

### Ultrasonic Timing & Detection Constants
- `ULTRASONIC_TIMEOUT_US` (`25000UL`): Caps `pulseIn()` wait time at $25\text{ ms}$ ($\approx 400\text{ cm}$ range).
- `MAX_VALID_DISTANCE_CM` (`400.0f`): Default clear-space distance returned when an ultrasonic echo times out.
- `ULTRASONIC_INTER_PING_MS` (`5`): $5\text{ ms}$ pause between firing adjacent sensors to eliminate acoustic cross-talk.
- `SAFE_FRONT_DISTANCE_CM` (`35.0f`): Default threshold used by `isObstacleDetected()`.

> [!WARNING]
> **Voltage Level Note (`5V` Echo $\rightarrow$ `3.3V` ESP32-C6):**
> The FireBeetle 2 ESP32-C6 GPIOs are **$3.3\text{V}$ logic**. Ensure the `ECHO` pins from the HC-SR04 sensors (`GPIO 1, 2, 6`) are properly level-shifted or voltage-divided ($5\text{V} \rightarrow 3.3\text{V}$) if powered at $5\text{V}$.
