# System Architecture — Autonomous 4WD Mecanum Robot Car

This document describes the complete hardware, electrical, mechanical, communication, and real-time software architecture of the **Autonomous Robot Car: Multisensor Object Detection & Collision Avoidance** system as implemented in the current firmware (`src/ESP32_Brain/` and `src/Arduino_Driver/`).

---

## 1. High-Level Dual-MCU Architecture

The robot uses a **split Dual-MCU Master–Slave architecture** to decouple high-bandwidth sensor processing and path planning from deterministic 100 Hz closed-loop motor/IMU control:

- **High-Level Brain (`env:firebeetle2_esp32c6`) — DFRobot FireBeetle 2 ESP32-C6** (160 MHz single-core RISC-V, FreeRTOS):
  - Continuously ingests 360° 2D laser scans from a **SLAMTEC RPLiDAR C1** over hardware `UART0` at **460,800 bps**.
  - Reads **3 front trapezoid HC-SR04 ultrasonic sensors** via non-blocking `IRAM_ATTR` GPIO interrupts (zero `pulseIn()` blocking).
  - Performs **asymmetric obstacle inflation**, **conservative minimum multisensor fusion**, **rectangular swept collision-box checking**, **VFH-lite (Vector Field Histogram-lite) gap finding**, and **hierarchical navigation state control** at **100 Hz**.
  - Streams diagnostic telemetry and accepts interactive debug keys over USB-C CDC Serial at **115,200 bps**.
- **Low-Level Motion & IMU Controller (`env:uno`) — Arduino Uno (ATmega328P, 16 MHz)**:
  - Receives ASCII motion commands (`V`, `R`, `S`, `Z`, `H`) over a **19,200 bps `SoftwareSerial`** bridge (`D7 RX` / `D4 TX`) and returns `RDY`, `ST`, and `DONE,R` status packets.
  - Reads the **Grove IMU 9-DOF (`ICM20600` + `AK09918`)** over hardware I2C (`A4/A5`, 400 kHz) to run a **100 Hz PD heading-hold** controller and **closed-loop in-place rotation** controller.
  - Translates holistic velocity commands `(vx, vy, omega)` via **4WD Mecanum inverse kinematics** and drives the 4 DC motors through the onboard **STC8 I2C motor coprocessor (`0x30`)** over Software I2C (`D3 SDA` / `D5 SCL`).
  - Enforces a **600 ms UART safety watchdog** that brakes all wheels automatically if the ESP32-C6 link goes silent.

```mermaid
flowchart TB
    subgraph SENSORS["Perception Layer (Dual-Elevation Sensing)"]
        LIDAR["SLAMTEC RPLiDAR C1<br/>360° 2D Laser @ ~10 Hz<br/>Height: ~260 mm"]
        USL["HC-SR04 Left (-60°)<br/>TRIG=GPIO3, ECHO=GPIO2<br/>Height: ~25 mm"]
        USC["HC-SR04 Center (0°)<br/>TRIG=GPIO18, ECHO=GPIO6<br/>Height: ~25 mm"]
        USR["HC-SR04 Right (+60°)<br/>TRIG=GPIO19, ECHO=GPIO20<br/>Height: ~25 mm"]
    end

    subgraph ESP32["High-Level Brain: FireBeetle 2 ESP32-C6 (Single-Core RISC-V 160 MHz, FreeRTOS)"]
        T1["Task 1: lidarTask (Prio 4)<br/>UART0 460800 bps, 4096B RX<br/>Protocol FSM + 72-Sector Polar Binning<br/>+ Thin-Object Dual Filter"]
        ISR["GPIO CHANGE ISRs (IRAM_ATTR)<br/>Non-blocking Echo Edge Timestamps<br/>(Zero pulseIn)"]
        T2["Task 2: controlTask (Prio 2, 100 Hz)<br/>Round-Robin US Scheduler (35 ms) + Median-3<br/>Asymmetric Inflation + Conservative Min Fusion<br/>VFH-lite Gap Finder + 9-State Nav FSM"]
        T3["Task 3: telemetryTask (Prio 1, 10 Hz)<br/>USB-CDC Telemetry + ASCII Radar<br/>Interactive Keys: p / s / g / z / l / r"]
        SPIN["Spinlock-Protected Double Buffers<br/>(lidar_mux, us_mux, shared_mux, nav_sector_mux)"]
    end

    subgraph PC["Host PC / Operator"]
        USB["USB-C CDC Serial Monitor<br/>115200 bps"]
    end

    subgraph UNO["Low-Level Motion Controller: Arduino Uno (ATmega328P 16 MHz)"]
        SS["SoftwareSerial UART Bridge<br/>D7(RX) / D4(TX) @ 19200 bps<br/>+ 600 ms Watchdog"]
        CTRL["100 Hz Non-Blocking Motion Loop<br/>PD Heading Hold (Kp=3.0, Kd=0.2)<br/>Closed-Loop Rotation (Kp=2.5, ±1.5°)"]
        IMU_F["ImuHeading Module<br/>Gyro Z Bias + Deadband<br/>Complementary Filter (α=0.98)"]
        KIN["4WD Mecanum Inverse Kinematics<br/>+ Proportional Saturation Scaling"]
    end

    subgraph ACT["Low-Level Hardware & Actuators"]
        IMU_HW["Grove IMU 9-DOF<br/>ICM20600 (0x69/0x68)<br/>+ AK09918 (0x0C)<br/>HW I2C A4/A5 @ 400 kHz"]
        STC8["Keyestudio KS0560<br/>STC8 Coprocessor (0x30)<br/>SW I2C D3(SDA)/D5(SCL)"]
        MOT["4x Mecanum DC Motors<br/>UL (ch 3,4) | LL (ch 7,8)<br/>UR (ch 1,2) | LR (ch 5,6)"]
    end

    LIDAR -- "UART0 3.3V TTL<br/>RX=17, TX=16" --> T1
    USL & USC & USR -- "5V->3.3V Divider<br/>ECHO Interrupts" --> ISR
    T1 --> SPIN
    ISR --> SPIN
    SPIN --> T2
    T2 --> SPIN
    SPIN --> T3
    T3 <--> USB

    T2 -- "UART1 TX(GPIO5) -> Uno D7(RX)<br/>V / R / S / Z / H @ 19200 bps" --> SS
    SS -- "Uno D4(TX) -> Divider -> RX(GPIO4)<br/>RDY / ST / DONE,R @ 19200 bps" --> T2

    SS <--> CTRL
    IMU_HW <--> IMU_F
    IMU_F --> CTRL
    CTRL --> KIN
    KIN -- "Bit-banged I2C<br/>0x30 << 1" --> STC8
    STC8 -- "8x PWM Channels" --> MOT
```

---

## 2. Physical Geometry & Coordinate Systems

Accurate obstacle avoidance requires accounting for the **asymmetric mounting** of the RPLiDAR C1 and the **two different sensing elevations** (floor-level ultrasonic vs. upper-deck LiDAR). All dimensions are defined in [`include/ESP32PinConfig.h`](../include/ESP32PinConfig.h) with the **coordinate origin at the LiDAR rotation center**.

### 2.1 Measured Chassis Footprint

| Physical Parameter | Macro | Value | Notes |
| :--- | :--- | :---: | :--- |
| Total chassis length | `ROBOT_LENGTH_MM` | `240 mm` | Front bumper tip (`+160`) to rear edge (`-80`) |
| Total chassis width | `ROBOT_WIDTH_MM` | `210 mm` | Left edge (`-120`) to right edge (`+90`) |
| Mecanum wheel diameter | *(documented)* | `58 mm` | 4WD omnidirectional rollers |
| LiDAR center $\rightarrow$ Front bumper | `LIDAR_TO_FRONT_MM` | `160 mm` | Distance to center HC-SR04 mount tip |
| LiDAR center $\rightarrow$ Rear edge | `LIDAR_TO_REAR_MM` | `80 mm` | Rear clearance reference for backing up |
| LiDAR center $\rightarrow$ Left edge | `LIDAR_TO_LEFT_MM` | `120 mm` | Wider flank (asymmetric) |
| LiDAR center $\rightarrow$ Right edge | `LIDAR_TO_RIGHT_MM` | `90 mm` | Narrower flank (asymmetric) |
| Extra safety margin | `ROBOT_SAFETY_MARGIN_MM` | `45 mm` | Covers LiDAR $\pm 30\text{ mm}$ spec + Mecanum roller slip |
| Asymmetric left inflation extent | `INFLATE_LEFT_EXTENT_MM` | `165 mm` | `120 + 45 mm` (protects left flank when passing right) |
| Asymmetric right inflation extent | `INFLATE_RIGHT_EXTENT_MM` | `135 mm` | `90 + 45 mm` (protects right flank when passing left) |
| Rectangular collision box left | `COLLISION_BOX_LEFT_MM` | `160 mm` | `120 + 40 mm` lateral swept half-width |
| Rectangular collision box right | `COLLISION_BOX_RIGHT_MM` | `130 mm` | `90 + 40 mm` lateral swept half-width |
| Worst-case corner radius | `ROBOT_RADIUS_MM` | `200 mm` | $\sqrt{160^2 + 120^2} = 200\text{ mm}$ (front-left corner) |
| LiDAR optical plane height | *(documented)* | `~260 mm` | Sees walls, table/chair legs, high obstacles |
| HC-SR04 acoustic plane height | *(documented)* | `~25 mm` | Sees low casters, baseboards, glass, matte-black surfaces |

### 2.2 Top-Down Geometric Diagram (Origin = LiDAR Center)

```text
                       +Y (Forward, 0 deg)
                               ^
                               |  Center HC-SR04 (0 deg, +160 mm)
                      \        |        /
     Left HC-SR04 (-60°) \  +-----+  / Right HC-SR04 (+60°)
     (~110 mm radial)     +---------+       (~110 mm radial)
                         |           |
                         |  +160 mm  |
                         |           |
           -120 mm <-----*-----------> +90 mm     --> +X (Right, +90 deg)
         (Left Edge)     |  LiDAR    |  (Right Edge)
                         |  Origin   |
                         |  -80 mm   |
                         +-----------+
                         Rear Edge (-180 deg)
```

### 2.3 Sign Conventions Across Subsystems

Paying close attention to sign conventions prevents control inversions between perception and actuation:

| Subsystem | Angle / Axis | Positive (`+`) Direction | Negative (`-`) Direction |
| :--- | :--- | :--- | :--- |
| **LiDAR Polar Frame** (`LidarSensor`, `NavigationLogic`) | `deg` $\in [-180^\circ, +180^\circ)$ | Clockwise **Right** (`+90°` = Right) | Counter-Clockwise **Left** (`-90°` = Left) |
| **Cartesian Collision Box** (`NavigationLogic`) | `(x, y)` | `+x` = Right, `+y` = Forward | `-x` = Left, `-y` = Rear |
| **Mecanum Velocity** (`CarMotion`, `RobotProtocol`) | `(vx, vy, omega)` | `+vx` Forward, `+vy` Strafe Right, `+omega` Rotate **CCW Left** | `-vx` Backward, `-vy` Strafe Left, `-omega` Rotate **CW Right** |
| **IMU Heading & Rotation** (`ImuHeading`, `R` cmd) | `yaw_deg`, `delta_deg`, `gyro_z_dps` | Counter-Clockwise (**Left**) | Clockwise (**Right**) |

> [!IMPORTANT]
> Because **LiDAR/VFH gap angles** use **clockwise-positive** (`+deg` = Right) while **IMU/Mecanum rotation** uses **CCW-positive** (`+omega`/`+delta_deg` = Left), `NavigationLogic` explicitly negates the angle when converting a target gap into a yaw rate or closed-loop rotation command:
> `raw_wz = -gap.target_deg * VFH_STEER_OMEGA_KP` and `turn_deg = -gap360.target_deg`.

---

## 3. Hardware Pinout & Electrical Interfaces

### 3.1 FireBeetle 2 ESP32-C6 (`include/ESP32PinConfig.h`)

| Subsystem | Signal | ESP32-C6 Pin | Connected To | Electrical / Protocol Notes |
| :--- | :--- | :---: | :--- | :--- |
| **USB Debug** | USB-C CDC | Native USB | Host PC | `115200 bps` (`ARDUINO_USB_MODE=1`, `ARDUINO_USB_CDC_ON_BOOT=1`) |
| **RPLiDAR C1 (`Serial0`)** | `UART0 RX` | `GPIO 17` | RPLiDAR Yellow (`TX`) | `460800 bps 8N1`, 3.3V TTL, `4096 B` RX ring buffer |
| **RPLiDAR C1 (`Serial0`)** | `UART0 TX` | `GPIO 16` | RPLiDAR Green (`RX`) | `460800 bps 8N1`, 3.3V TTL |
| **RPLiDAR C1 Power** | `VCC / GND` | External 5V | RPLiDAR Red / Black | **Dedicated 5V rail ($\ge 800\text{ mA}$ startup, $260\text{ mA}$ run)** + Common GND |
| **Arduino Link (`Serial1`)** | `UART1 TX` | `GPIO 5` | Arduino Uno `D7 (RX)` | `19200 bps 8N1`, direct (3.3V HIGH is valid for 5V AVR input) |
| **Arduino Link (`Serial1`)** | `UART1 RX` | `GPIO 4` | Arduino Uno `D4 (TX)` | `19200 bps 8N1`, **MUST use 5V $\rightarrow$ 3.3V voltage divider** |
| **HC-SR04 Left (`-60°`)** | `TRIG / ECHO` | `GPIO 3` / `GPIO 2` | Left Ultrasonic | `ECHO` via **5V $\rightarrow$ 3.3V divider**, `CHANGE` ISR |
| **HC-SR04 Center (`0°`)** | `TRIG / ECHO` | `GPIO 18` / `GPIO 6` | Center Ultrasonic | `ECHO` via **5V $\rightarrow$ 3.3V divider**, `CHANGE` ISR |
| **HC-SR04 Right (`+60°`)** | `TRIG / ECHO` | `GPIO 19` / `GPIO 20` | Right Ultrasonic | `ECHO` via **5V $\rightarrow$ 3.3V divider**, `CHANGE` ISR |

### 3.2 Arduino Uno (`include/ArduinoPinConfig.h`)

| Subsystem | Signal | Uno Pin | Connected To | Protocol / Notes |
| :--- | :--- | :---: | :--- | :--- |
| **ESP32-C6 Link (`SoftwareSerial`)** | `RX / TX` | `D7` / `D4` | ESP32 `GPIO 5` / `GPIO 4` | `19200 bps` (avoids `D0/D1` USB-UART chip conflict) |
| **Grove IMU 9-DOF (HW I2C)** | `SDA / SCL` | `A4` / `A5` | `ICM20600` + `AK09918` | `400 kHz` I2C (`0x69`/`0x68` gyro+accel, `0x0C` mag) |
| **STC8 Motor Shield (SW I2C)** | `SDA / SCL` | `D3` / `D5` | Keyestudio KS0560 STC8 | Bit-banged I2C @ slave address `0x30`, 8 PWM channels |
| **USB Debug Serial** | `UART0` | `D0 / D1` | Host PC (USB) | `115200 bps` boot diagnostics / calibration / serial test |

> [!WARNING]
> **Logic-Level Safety (5V $\leftrightarrow$ 3.3V):**
> ESP32-C6 GPIOs are strictly **3.3V tolerant**. Every 5V output feeding an ESP32-C6 input — specifically Arduino Uno `D4 (TX)` $\rightarrow$ `GPIO 4` and all three HC-SR04 `ECHO` lines $\rightarrow$ `GPIO 2, 6, 20` — must pass through a voltage divider (e.g., $1\text{ k}\Omega / 2\text{ k}\Omega$) or bidirectional level shifter.

---

## 4. Real-Time Software Architecture

### 4.1 ESP32-C6 FreeRTOS Task Architecture (`src/ESP32_Brain/main.cpp`)

The FireBeetle 2 ESP32-C6 uses a **single-core RISC-V CPU** (no Core 1), so all tasks are created strictly with `xTaskCreate()` (never `xTaskCreatePinnedToCore(..., 1)`). The default Arduino `loopTask` is deleted via `vTaskDelete(nullptr)` to reclaim stack RAM.

| Task | Function | Priority | Stack | Scheduling & Period | Core Responsibilities |
| :--- | :--- | :---: | :---: | :--- | :--- |
| **LidarTask** | `lidarTask()` | `4` (Highest) | `4096 B` | Up to 4 bursts, then `vTaskDelay(2 ms)` | Drains 460,800 bps `UART0` (~92 B per 2 ms vs. 4096 B RX buffer) without FIFO overflow; runs RPLiDAR FSM and double-buffered 72-sector binning. |
| **ControlTask** | `controlTask()` | `2` (Medium) | `4096 B` | `vTaskDelayUntil(10 ms)` (**100 Hz**) | Single owner of `Serial1` & navigation: applies USB commands, steps ultrasonic round-robin scheduler, polls Uno telemetry, runs Fusion + VFH-lite + Nav FSM, publishes `SharedTelemetry`. |
| **TelemetryTask** | `telemetryTask()` | `1` (Lowest) | `4096 B` | `vTaskDelayUntil(100 ms)` (**10 Hz**) | Reads USB-CDC debug keys (`p/s/g/z/l/r`), prints compact status lines and optional 72-char ASCII polar radar strip (guarded by `Serial.availableForWrite() >= 96` so unplugged USB never blocks). |
| **Echo ISRs** | `ultrasonicEchoISR()` | Hardware IRQ | IRAM | Edge-triggered (`CHANGE`) | Captures `micros()` timestamps on rising/falling edges of `GPIO 2, 6, 20` in nanoseconds without blocking `UART0`. |

**Concurrency & Memory Discipline:**
- **Zero Dynamic Heap Allocation**: All polar histograms (`72` floats), ultrasonic channel buffers, telemetry snapshots, and UART line buffers are statically allocated to prevent heap fragmentation during long autonomous runs.
- **Spinlock Critical Sections**: Four fine-grained `portMUX_TYPE` spinlocks (`lidar_mux`, `us_mux`, `nav_sector_mux`, `shared_mux`) protect short `memcpy`/flag exchanges between tasks and ISRs.
- **Single-Owner Peripheral Pattern**: Only `lidarTask` touches `Serial0`; only `controlTask` touches `Serial1`; only `telemetryTask` touches USB `Serial`.

### 4.2 Arduino Uno Real-Time Architecture (`src/Arduino_Driver/main.cpp`)

The Uno firmware supports 4 compile-time modes via `ACTIVE_RUN_MODE`:
1. `MODE_IMU_CALIBRATE` (`1`): Motors disabled; prints AK09918 min/max hard-iron offsets and radii for pasting into `ArduinoPinConfig.h`.
2. `MODE_DEMO_LOOP` (`2`): Executes a repeating closed-loop demo sequence (Forward, Backward, Strafe R/L, Rotate R/L).
3. `MODE_SERIAL_TEST` (`3`): Interactive USB Serial command shell (`F/B/SR/SL/TR/TL/IMU/ZERO/DEMO/STOP`).
4. `MODE_UART_CONTROL` (`4`, **Production Default**): Non-blocking real-time bridge executing 4 steps every `loop()` iteration:
   1. Drain incoming `SoftwareSerial` bytes without blocking and parse complete `\n`-terminated packets.
   2. Check the **600 ms UART watchdog** (`UART_COMMAND_TIMEOUT_MS`); call `cancelMotion()` if a velocity mode goes silent.
   3. Advance `updateCarControlLoop()` at **100 Hz** (`CONTROL_LOOP_PERIOD_US = 10000 us`), updating IMU yaw and executing PD heading hold or closed-loop rotation.
   4. Transmit `DONE,R,<yaw>` immediately upon turn completion, or periodic `ST,...` status at **5 Hz** (`UART_STATUS_PERIOD_MS = 200 ms`) when RX is idle.

---

## 5. Inter-MCU Communication Protocol (`include/RobotProtocol.h`)

The ESP32-C6 and Arduino Uno communicate via a lightweight, human-readable **line-oriented ASCII protocol (`\n`-terminated) at 19,200 bps**. `19200 bps` was chosen specifically so 16 MHz AVR `SoftwareSerial` RX remains bit-accurate without framing errors while the Uno runs I2C IMU reads and motor writes.

### 5.1 Packet Specification

| Direction | Packet Format | Parameters | Meaning |
| :--- | :--- | :--- | :--- |
| ESP32 $\rightarrow$ Uno | `V,<vx>,<vy>,<omega>,<hold>\n` | `vx,vy,omega` $\in [-255, 255]$, `hold` $\in \{0,1\}$ | Continuous Mecanum velocity; `hold=1` enables 100 Hz IMU heading hold when `omega==0`. |
| ESP32 $\rightarrow$ Uno | `R,<delta_deg>,<pwm>\n` | `delta_deg` (`+` CCW / `-` CW), `pwm` $\in [0, 255]$ | Start non-blocking closed-loop IMU rotation in place. |
| ESP32 $\rightarrow$ Uno | `S\n` | — | Immediate motor stop & cancel active motion. |
| ESP32 $\rightarrow$ Uno | `Z\n` | — | Reset fused IMU yaw to `0.0°` and reply with `ST`. |
| ESP32 $\rightarrow$ Uno | `H\n` | — | Heartbeat / watchdog keepalive & immediate `ST` query. |
| Uno $\rightarrow$ ESP32 | `RDY,<imu_ready>\n` | `imu_ready` $\in \{0,1\}$ | Sent once after boot + 300-sample Gyro Z calibration (~2.5 s). |
| Uno $\rightarrow$ ESP32 | `ST,<mode>,<yaw>,<imu>,<rx>,<raw>\n` | `mode` $\in \{\text{I},\text{V},\text{R}\}$, yaw (`deg`), counters | 5 Hz status snapshot (`rx` = valid cmds, `raw` = raw RX bytes for wiring diagnosis). |
| Uno $\rightarrow$ ESP32 | `DONE,R,<yaw_deg>\n` | Final fused yaw (`deg`) | Asynchronous completion notice for an `R` rotation command. |

### 5.2 Protocol Handshake, Keepalive & Safety Sequence

```mermaid
sequenceDiagram
    participant ESP as ESP32-C6 (controlTask 100 Hz)
    participant UNO as Arduino Uno (MODE_UART_CONTROL)

    Note over UNO: Boot + STC8 Init + 300-sample Gyro Bias Cal (~2.5 s)
    UNO->>ESP: RDY,1
    loop NAV_WAIT_DRIVER (up to 4000 ms)
        ESP->>UNO: H (every 250 ms)
        UNO-->>ESP: ST,I,0.0,1,1,2
    end
    ESP->>UNO: Z (Zero IMU yaw)
    UNO-->>ESP: ST,I,0.0,1,2,4

    Note over ESP,UNO: Autonomous Cruise / VFH-lite Avoidance
    loop Velocity Keepalive (on change or every 100 ms < 600 ms Uno Watchdog)
        ESP->>UNO: V,74,0,0,1
        Note over UNO: Latch target_yaw & run 100 Hz PD Heading Hold
    end
    UNO-->>ESP: ST,V,-0.4,1,42,418 (every 200 ms)

    Note over ESP,UNO: Obstacle in Danger Zone -> Closed-Loop Turn
    ESP->>UNO: S (Brake & settle 120 ms)
    ESP->>UNO: R,65.0,78
    loop NAV_ROTATING (heartbeat every 300 ms, timeout 5000 ms)
        ESP->>UNO: H
        UNO-->>ESP: ST,R,38.2,1,45,430
    end
    Note over UNO: |err| <= 1.5 deg for 3 ticks (30 ms) -> Stop
    UNO->>ESP: DONE,R,64.8

    Note over ESP,UNO: Watchdog Fault Protection
    Note over ESP: If ESP32 stalls / wire disconnects > 600 ms
    Note over UNO: millis() - last_cmd_ms > 600 ms -> cancelMotion() -> STOP
```

---

## 6. Interactive USB-CDC Debug & Benchmarking Interface

When connected to a PC at `115200 bps`, `telemetryTask` prints a 10 Hz live diagnostic line and accepts single-key commands (ideal for live demonstrations and Milestone 6 benchmarking):

| Key | Action | Practical Use |
| :---: | :--- | :--- |
| `p` | Toggle Pause / Resume | Safely hold or restart autonomous driving during demos |
| `s` | Immediate Emergency Stop & Pause | Instant software kill-switch (`NAV_PAUSED` + repeated `S` commands) |
| `g` | Force Go / Resume | Resume driving and reset ultrasonic filter & turn counters |
| `z` | Zero Arduino IMU Yaw | Re-reference IMU heading to `0.0°` on demand |
| `l` | Toggle RPLiDAR C1 Fusion ON / OFF | Live A/B comparison: **Multisensor (3x US + LiDAR)** vs. **Ultrasonic-Only** |
| `r` | Print 72-Sector ASCII Polar Radar Strip | Visualizes `-180°..0°..+175°` clearances (`#` `<36 cm`, `!` `<65 cm`, `:` `<96 cm`, `.` clear) |

---

## 7. Related Documentation

- **[Algorithms, Sensor Fusion & Behavior Tree](algorithms-and-behavior-tree.md)** — Deep dive into every perception, VFH-lite planning, kinematics, IMU control algorithm, and the full Behavior Tree / 9-State FSM architecture.
- **[Hardware Pinouts & Config Reference](../include/README.md)** — Complete macro tables for `ESP32PinConfig.h`, `ArduinoPinConfig.h`, and `RobotProtocol.h`.
- **[Firmware Libraries API Reference](../lib/README.md)** — Function-level walkthrough of all 7 libraries in `lib/`.
- **[Course Milestones Guide](milestones-guide.md)** & **[Testing & Evaluation Log](testing-and-evaluation.md)**.
