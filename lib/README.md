# Firmware Libraries (`lib/`) — API Reference & Code Walkthrough

All modular firmware components are organized under `lib/` as private PlatformIO libraries. [`platformio.ini`](../platformio.ini) selectively compiles ESP32-only libraries for `env:firebeetle2_esp32c6` and Uno-only libraries for `env:uno` via `lib_ignore`.

---

## ESP32-C6 High-Level Libraries (`env:firebeetle2_esp32c6`)

### 1. [`LidarSensor/`](LidarSensor/) — SLAMTEC RPLiDAR C1 Driver & Thin-Object Filter
Drives the RPLiDAR C1 over hardware `UART0` (`RX=17, TX=16 @ 460800 bps`, `4096 B` RX ring buffer) with zero dynamic heap allocation.
- **`initLidarSensor()`** — Configures `Serial0` and starts the 12-state protocol FSM (`STOP -> GET_HEALTH -> [RESET] -> SCAN -> STREAMING`).
- **`pollLidarSensor()`** — Non-blocking step called from `lidarTask` (Priority 4); validates 5-byte scan packets `(S != !S) && (C == 1)`, performs byte-by-byte sliding resync on noise, bins points into **72 × 5° polar sectors** (`sector 36 = 0°`), and enforces a `1000 ms` stream recovery watchdog.
- **Dual-Confirmation Thin-Object Filter** — Publishes the **2nd-smallest distance** when `hits >= 2` (rejects single-ray dust spikes), and preserves 1-hit thin chair/table legs via **cross-sector neighbor agreement** or **2-revolution temporal persistence** within `±180 mm`.
- **`getLidarScanSnapshot(LidarPolarScan& out)`** — Spinlock-protected copy of the latest 72-sector scan (invalidated if older than `500 ms`).
- **`getLidarDiagnostics()` / `stopLidarSensor()` / `startLidarSensor()`** — Health status, scan Hz, resync/recovery counters, and motor control.

### 2. [`UltrasonicSensor/`](UltrasonicSensor/) — Non-Blocking ISR 3-Sensor Trapezoid Array
Manages the 3 front HC-SR04 sensors (`Left = 3/2 @ -60°`, `Center = 18/6 @ 0°`, `Right = 19/20 @ +60°`) without ever calling `pulseIn()`.
- **`initUltrasonicSensors()`** — Configures `TRIG`/`ECHO` pins and attaches `IRAM_ATTR` `CHANGE` interrupts on `GPIO 2, 6, 20`.
- **`updateUltrasonicSensors()`** — Non-blocking round-robin scheduler firing **Left $\rightarrow$ Right $\rightarrow$ Center** every `35 ms` (`105 ms` full cycle) to eliminate acoustic cross-talk; enforces `22000 us` timeout (`350 cm` clear) and updates a **3-sample sliding median filter** (conservative `min` at 2 samples).
- **`getUltrasonicData()`** — Returns a thread-safe `UltrasonicArrayData` snapshot with `250 ms` freshness flags and a low-latency bumper-relative `emergency_close` bypass (`Center < 150 mm` OR `Left & Right < 140 mm`).
- **`resetUltrasonicFilter()`** — Flushes stale median history (called after rotations and on resume).
- **`isObstacleDetected()` / `projectUltrasonicTo2D()`** — Helper utilities for threshold checks and 2D projection.

### 3. [`NavigationLogic/`](NavigationLogic/) — Sensor Fusion, VFH-Lite & 9-State Nav FSM
Implements the complete autonomous collision-avoidance pipeline at **100 Hz** using static buffers only.
- **`initNavigation()`** — Initializes static 72-sector `fused_mm[]` and `inflated_mm[]` arrays and starts in `NAV_WAIT_DRIVER`.
- **`updateNavigation(const PerceptionInput& input)`** — Executes:
  1. **Asymmetric obstacle inflation** (`165 mm` left extent, `135 mm` right extent) + **coordinate-aligned `min()` ultrasonic fusion** (`+160 mm` center, `+110 mm` sides).
  2. **Asymmetric rectangular swept collision box** (`x in [-160, +130] mm`, `[-85°, +85°]`) combined with frontal cone `[-25°, +25°]`.
  3. **VFH-lite gap finder** (forward 240° arc with wide-valley clamping `±14°` and steer hysteresis; full 360° wrap-around escape scoring with turn memory).
  4. **9-state Navigation FSM**: `NAV_PAUSED`, `NAV_WAIT_DRIVER`, `NAV_CRUISE_FORWARD`, `NAV_AVOID_SMOOTH`, `NAV_SIDE_STRAFE_NUDGE`, `NAV_DECIDE_TURN`, `NAV_ROTATING`, `NAV_EMERGENCY_BACKUP`, `NAV_DEADEND_ESCAPE`.
- **`setNavigationPaused()` / `setLidarFusionEnabled()` / `getLastFusedSectorsMm()`** — Runtime pause, live Multisensor vs. US-Only switching (`l` key), and ASCII radar export (`r` key).

### 4. [`ArduinoLink/`](ArduinoLink/) — Non-Blocking Inter-MCU UART1 Driver
Manages `Serial1` (`RX=4, TX=5 @ 19200 bps`) between ESP32-C6 and Arduino Uno.
- **`initArduinoLink()` / `pollArduinoLink()`** — Initializes `UART1` and parses incoming `RDY`, `ST`, and `DONE,R` packets with a `1000 ms` `link_alive` watchdog.
- **`sendVelocityCmd()` / `sendRotateCmd()` / `sendStopCmd()` / `sendZeroYawCmd()` / `sendHeartbeatCmd()`** — Emits ASCII commands (`V`, `R`, `S`, `Z`, `H`).
- **`getArduinoTelemetry()` / `consumeRotateDone()`** — Exposes latest Uno mode, fused IMU yaw, command counters, and one-shot turn-completion flag.

---

## Arduino Uno Low-Level Libraries (`env:uno`)

### 5. [`ImuHeading/`](ImuHeading/) — Grove IMU 9-DOF Sensor Fusion (`ICM20600` + `AK09918`)
Interfaces with the Grove IMU 9-DOF over Hardware I2C (`A4/A5 @ 400 kHz`).
- **`initImuHeading()`** — Auto-probes `ICM20600` (`0x69` or `0x68`), sets `±500 dps` (`65.536 LSB/dps`) and 41 Hz hardware DLPF, averages `300` stationary samples (~1.5 s) for Gyro Z bias, and initializes `AK09918` (`100 Hz` continuous, `0.15 uT/LSB`).
- **`updateImuHeading(float dt_sec)`** — Integrates deadbanded (`0.3 dps`) Gyro Z and fuses calibrated `AK09918` heading via a **Complementary Filter** ($\alpha = 0.98$) guarded by a `±25%` magnetic anomaly gate (runs pure Gyro Z when `MAG_CALIBRATED = 0`).
- **`resetImuYaw()` / `wrapAngle180()` / `getImuState()`** — Canonical `(-180°, +180°]` angle wrapping and state snapshot.

### 6. [`CarMotion/`](CarMotion/) — Mecanum Kinematics & 100 Hz Closed-Loop Motion Control
Bridges high-level velocity/rotation goals to the 4 Mecanum wheels with IMU stabilization.
- **`driveMecanum(vx, vy, omega)`** — Computes 4WD Mecanum inverse kinematics with proportional saturation scaling when any wheel command exceeds `255`.
- **Non-Blocking Real-Time API (used by `MODE_UART_CONTROL`):**
  - `startVelocityDrive(vx, vy, omega, hold_heading)` — Latches target yaw on entry to `CAR_MODE_VELOCITY_HOLD` (`omega == 0`).
  - `startRotateByDeg(delta_deg, max_pwm)` — Starts non-blocking closed-loop rotation (`Kp = 2.5`, `min_pwm = 55`, `±1.5°` tolerance for 3 ticks, `4500 ms` timeout, open-loop fallback if IMU absent).
  - `updateCarControlLoop()` — Runs at `100 Hz` (`10 ms`), executing PD Heading Hold (`Kp = 3.0, Kd = 0.2, max = ±60`) or closed-loop rotation without blocking `SoftwareSerial`.
  - `cancelMotion()` / `getCarControlStatus()` — Immediate stop and status readout.
- **Blocking Bench-Test API (used by `MODE_DEMO_LOOP` / `MODE_SERIAL_TEST`):** `moveForwardCm`, `strafeRightCm`, `rotateLeftDeg`, `moveForwardForMs`, etc.

### 7. [`MecanumCar_v2/`](MecanumCar_v2/) — Low-Level STC8 I2C Motor Shield Driver
Bit-banged Software I2C driver (`D3 SDA`, `D5 SCL`) communicating with the Keyestudio KS0560 **STC8 coprocessor (`0x30`)** to drive 8 hardware PWM channels (`UL: 3/4`, `LL: 7/8`, `UR: 1/2`, `LR: 5/6`) and onboard LEDs (`0x09`, `0x0A`).
