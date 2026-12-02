# Hardware Pinouts & Configuration Headers (`include/`)

This folder centralizes all hardware pin assignments, physical robot geometry, sensor/VFH-lite tuning parameters, IMU/PD control gains, and the inter-MCU UART protocol. Because [`platformio.ini`](../platformio.ini) passes `-Iinclude` in `[env]`, every library in `lib/` and entry point in `src/` can include these headers directly.

---

## 1. [`ESP32PinConfig.h`](ESP32PinConfig.h) — FireBeetle 2 ESP32-C6 Brain Configuration

### 1.1 Serial Interfaces
| Macro | Pin / Value | Description |
| :--- | :---: | :--- |
| `DEBUG_SERIAL_BAUD` | `115200` | USB-C CDC Serial Monitor (`Serial`) for 10 Hz telemetry & debug keys |
| `LIDAR_UART_RX_PIN` / `TX_PIN` | `GPIO 17` / `GPIO 16` | Hardware `UART0` (`Serial0`) to SLAMTEC RPLiDAR C1 (3.3V TTL) |
| `LIDAR_UART_BAUD` / `RX_BUF_SIZE` | `460800` / `4096 B` | High-speed LiDAR stream (~25 KB/s) with 4 KB RX ring buffer |
| `ARDUINO_UART_RX_PIN` / `TX_PIN` | `GPIO 4` / `GPIO 5` | Hardware `UART1` (`Serial1`) to Arduino Uno `D4 (TX)` / `D7 (RX)` |
| `ARDUINO_UART_BAUD` | `19200` | Reliable baud rate for 16 MHz AVR `SoftwareSerial` |

### 1.2 Three Front Trapezoid HC-SR04 Ultrasonic Sensors (Non-Blocking ISR)
| Index | Constant | `TRIG_PINS[i]` | `ECHO_PINS[i]` | Beam Angle (`US_ANGLES_DEG`) | Fusion Cone |
| :---: | :--- | :---: | :---: | :---: | :---: |
| `0` | `US_LEFT_IDX` | `GPIO 3` | `GPIO 2` | `-60.0°` (Front-Left) | `[-80°, -25°]` (`+110 mm` mount offset) |
| `1` | `US_CENTER_IDX` | `GPIO 18` | `GPIO 6` | `0.0°` (Front-Center) | `[-20°, +20°]` (`+160 mm` mount offset) |
| `2` | `US_RIGHT_IDX` | `GPIO 19` | `GPIO 20` | `+60.0°` (Front-Right) | `[+25°, +80°]` (`+110 mm` mount offset) |

**Key Ultrasonic Constants:**
- `ULTRASONIC_TIMEOUT_US` (`22000UL`): Max echo wait (~377 cm); timed-out or out-of-range readings map to `MAX_VALID_DISTANCE_CM` (`350.0f`).
- `ULTRASONIC_PING_INTERVAL_MS` (`35UL`): Non-blocking round-robin spacing (`L -> R -> C`, ~105 ms full cycle, zero `pulseIn()`).
- `ULTRASONIC_MEDIAN_WINDOW` (`3`) & `ULTRASONIC_FRESH_MAX_AGE_MS` (`250UL`): 3-sample sliding median filter with 250 ms freshness gate.
- `US_EMERGENCY_BUMPER_MM` (`150.0f`) & `US_SIDE_CRIT_BUMPER_MM` (`140.0f`): Direct low-latency emergency bypass thresholds.

### 1.3 Physical Geometry & VFH-Lite Safety Thresholds (Origin = LiDAR Center)
| Parameter | Macro | Value | Meaning |
| :--- | :--- | :---: | :--- |
| Chassis Footprint | `ROBOT_LENGTH_MM` × `ROBOT_WIDTH_MM` | `240 × 210 mm` | Asymmetric LiDAR origin: `+160` front, `-80` rear, `-120` left, `+90` right |
| Asymmetric Inflation | `INFLATE_LEFT_EXTENT_MM` / `RIGHT` | `165 mm` / `135 mm` | `flank + 45 mm` margin; capped at `14` sectors (`±70°`) |
| Rectangular Collision Box | `COLLISION_BOX_LEFT_MM` / `RIGHT` | `160 mm` / `130 mm` | Cartesian swept corridor across `[-85°, +85°]` |
| Emergency Stop | `D_EMERGENCY_MM` (`BUMPER_EMERGENCY_MM`) | `300 mm` (`140 mm`) | Immediate brake & rear-checked reverse (`450 ms`) |
| Danger Stop & Turn | `D_STOP_MM` (`BUMPER_STOP_MM`) | `360 mm` (`200 mm`) | Brake, `120 ms` settle, 360° gap search & IMU turn |
| VFH Avoidance Horizon | `D_AVOID_MM` (`BUMPER_AVOID_MM`) | `960 mm` (`800 mm`) | Smooth continuous VFH-lite steering & strafing |
| Side Safe / Critical | `D_SIDE_LEFT/RIGHT_SAFE` & `CRIT` | `290/260` & `215/185 mm` | `170 mm` safe / `95 mm` critical outside chassis edges |
| Rear Safe Clearance | `D_REAR_SAFE_MM` (`REAR_BODY_SAFE_MM`) | `260 mm` (`180 mm`) | Inhibits backing up when rear LiDAR sees an obstacle |
| Clear Hysteresis | `CLEAR_HYSTERESIS_MM` | `80 mm` | Anti-oscillation exit band |

### 1.4 FreeRTOS Tasks (Single-Core ESP32-C6 — `xTaskCreate()` Only)
- `TASK_PRIO_LIDAR = 4` (`4096 B` stack): Continuous `UART0` drain with `2 ms` yield.
- `TASK_PRIO_CONTROL = 2` (`4096 B` stack, `10 ms` / `100 Hz`): Ultrasonic ISR poll, Uno link, Fusion, VFH-lite, Nav FSM.
- `TASK_PRIO_TELEMETRY = 1` (`4096 B` stack, `100 ms` / `10 Hz`): USB-CDC telemetry & debug keys.

> [!WARNING]
> **Logic-Level Safety (`5V -> 3.3V`):**
> ESP32-C6 GPIOs are strictly **3.3V logic**. All three HC-SR04 `ECHO` pins (`GPIO 2, 6, 20`) and the Arduino Uno `TX` line (`D4 -> GPIO 4`) **must** pass through voltage dividers or level shifters.

---

## 2. [`ArduinoPinConfig.h`](ArduinoPinConfig.h) — Arduino Uno Driver Configuration

| Subsystem | Macro | Value | Description |
| :--- | :--- | :---: | :--- |
| USB Serial | `ARDUINO_SERIAL_BAUD` | `115200` | USB diagnostics / calibration / interactive test |
| STC8 Motor Shield | `CAR_I2C_SDA_PIN` / `SCL_PIN` | `D3` / `D5` | Software I2C to onboard STC8 coprocessor (`0x30`) |
| Grove IMU 9-DOF | Hardware I2C (`A4` / `A5`) | `400 kHz` | `ICM20600` (`0x69`/`0x68`) + `AK09918` (`0x0C`) |
| IMU Calibration | `IMU_GYRO_CALIB_SAMPLES` / `DEADBAND` | `300` / `0.3 dps` | ~1.5 s stationary boot bias calibration; `MAG_CALIBRATED = 0` (Gyro Z default) |
| Complementary Filter | `IMU_COMP_ALPHA` / `MAG_ANOMALY_RATIO` | `0.98` / `0.25` | Active when `MAG_CALIBRATED = 1`; rejects magnetic anomalies `> ±25%` |
| 100 Hz Control Loop | `CONTROL_LOOP_PERIOD_US` | `10000 us` | Fixed 100 Hz IMU update & motion control tick |
| PD Heading Hold | `HEADING_HOLD_KP` / `KD` / `MAX_CORR` | `3.0` / `0.2` / `±60` | Straight/strafe heading stabilization using `yaw` & `gyro_z` |
| Closed-Loop Turn | `ROTATE_KP` / `MIN_PWM` / `TOL` / `SETTLE` | `2.5` / `55` / `±1.5°` / `3` | Settles for `30 ms`; `ROTATE_TIMEOUT_MS = 4500 ms` |
| ESP32 UART Link | `UNO_ESP_RX_PIN` / `TX_PIN` | `D7` / `D4` | `SoftwareSerial` @ `19200 bps` |
| Safety Watchdog | `UART_COMMAND_TIMEOUT_MS` / `STATUS_PERIOD` | `600 ms` / `200 ms` | Stops motors if ESP32 goes silent `> 600 ms`; sends `ST` at `5 Hz` |

---

## 3. [`RobotProtocol.h`](RobotProtocol.h) — Inter-MCU ASCII Protocol (`19200 bps`)

- **ESP32 $\rightarrow$ Uno:** `V,<vx>,<vy>,<omega>,<hold>\n`, `R,<delta_deg>,<pwm>\n`, `S\n`, `Z\n`, `H\n`
- **Uno $\rightarrow$ ESP32:** `RDY,<imu_ready>\n`, `ST,<mode>,<yaw>,<imu>,<rx>,<raw>\n` (`mode`: `'I'`, `'V'`, `'R'`), `DONE,R,<yaw_deg>\n`
