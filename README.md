# Autonomous Robot Car: Multisensor Object Detection & Collision Avoidance

An autonomous **4WD Mecanum Robot Car** built with a **Dual-MCU architecture**: a **DFRobot FireBeetle 2 ESP32-C6** (FreeRTOS high-level perception & VFH-lite planning brain) paired with an **Arduino Uno** (100 Hz Grove 9-DOF IMU closed-loop motion controller + Keyestudio KS0560 STC8 Mecanum motor driver).

---

## 1. Hardware & Team Overview

### Hardware Architecture
- **High-Level Brain:** DFRobot FireBeetle 2 ESP32-C6 (Single-Core RISC-V 160 MHz, FreeRTOS)
  - **2D LiDAR (`UART0` @ `460800 bps`):** SLAMTEC RPLiDAR C1 (`RX = GPIO 17`, `TX = GPIO 16`), 360° planar scan at ~10 Hz, height ~260 mm.
  - **3x Front Trapezoid Ultrasonic Sensors (Non-Blocking ISR):** HC-SR04 Left (`-60°`, `TRIG=3, ECHO=2`), Center (`0°`, `TRIG=18, ECHO=6`), Right (`+60°`, `TRIG=19, ECHO=20`), height ~25 mm.
  - **Inter-MCU UART Bridge (`UART1` @ `19200 bps`):** ESP32 `GPIO 5 (TX) -> Uno D7 (RX)` direct; `Uno D4 (TX) -> 5V-to-3.3V divider -> ESP32 GPIO 4 (RX)`.
- **Low-Level Motion Controller:** Arduino Uno (ATmega328P, 16 MHz)
  - **9-DOF IMU (Hardware I2C `A4/A5` @ `400 kHz`):** Grove IMU 9-DOF (`ICM20600` Gyro/Accel + `AK09918` Magnetometer) for 100 Hz PD heading hold and closed-loop rotations.
  - **4WD Mecanum Drivetrain (Software I2C `D3/D5` @ `0x30`):** Keyestudio KS0560 chassis with onboard STC8 motor coprocessor and 4× 58 mm Mecanum wheels.

### Project Team
- **Team Members:** Khoa Dang, Jesse Määttänen, Mitul Ahammed
- **Supervisor:** Jawad Yasin

---

## 2. Repository Structure

```text
Autonomous-Robot-Car/
├── platformio.ini                              # PlatformIO config (env:firebeetle2_esp32c6 & env:uno)
├── README.md                                   # Project overview & quick-start guide (this file)
├── .gitignore                                  # Ignores .pio/, .cache/, .vscode/, & OS temp files
│
├── include/                                    # Shared hardware pinouts, geometry & UART protocol (-Iinclude)
│   ├── README.md                               # Complete pinout, geometry & threshold reference
│   ├── ESP32PinConfig.h                        # ESP32-C6 GPIOs, geometry, LiDAR/US/VFH & FreeRTOS constants
│   ├── ArduinoPinConfig.h                      # Uno pins, IMU calibration, PD gains & watchdog constants
│   └── RobotProtocol.h                         # Line-oriented 19200 bps ASCII UART protocol (V/R/S/Z/H, RDY/ST/DONE)
│
├── lib/                                        # Modular firmware libraries
│   ├── README.md                               # API reference & walkthrough for all 7 libraries
│   ├── LidarSensor/                            # RPLiDAR C1 protocol FSM, 72-sector binning & thin-object filter (ESP32)
│   ├── UltrasonicSensor/                       # Non-blocking IRAM ISR round-robin HC-SR04 + Median-3 filter (ESP32)
│   ├── NavigationLogic/                        # Asymmetric inflation, min() fusion, VFH-lite & 9-state Nav FSM (ESP32)
│   ├── ArduinoLink/                            # Non-blocking UART1 command/telemetry driver to Arduino Uno (ESP32)
│   ├── ImuHeading/                             # ICM20600 + AK09918 Complementary Filter & anomaly gating (Uno)
│   ├── CarMotion/                              # 4WD Mecanum inverse kinematics, 100 Hz PD heading hold & turns (Uno)
│   └── MecanumCar_v2/                          # Low-level Software I2C STC8 (0x30) 8-channel PWM motor driver (Uno)
│
├── src/                                        # MCU entry points (selected via build_src_filter in platformio.ini)
│   ├── ESP32_Brain/main.cpp                    # FreeRTOS tasks: lidarTask (P4), controlTask (P2), telemetryTask (P1)
│   └── Arduino_Driver/main.cpp                 # 4-mode Uno firmware (default: MODE_UART_CONTROL + 600 ms watchdog)
│
└── docs/                                       # Architecture, Algorithms, Milestones & Evaluation Docs
    ├── system-architecture.md                  # Full Dual-MCU architecture, pinouts, FreeRTOS & UART sequence diagrams
    ├── algorithms-and-behavior-tree.md         # Perception, VFH-lite, Mecanum/IMU math, Behavior Tree & 9-state FSM
    ├── milestones-guide.md                     # Checklist & code mapping for Course Milestones 1 through 6
    ├── testing-and-evaluation.md               # Calibration tables, test course scenarios & US vs Multisensor logs
    └── Mecanum_Robot_IMU_9DOF_Guide_EN.pdf     # Grove IMU 9-DOF setup & calibration reference guide
```

---

## 3. Quick Start Guide

### Prerequisites
1. Install **[Visual Studio Code](https://code.visualstudio.com/)**.
2. Install the **[PlatformIO IDE](https://platformio.org/install/ide?install=vscode)** extension inside VS Code.

### Step 1: Clone and Open the Project
```bash
git clone <your-github-repo-url>
cd Autonomous-Robot-Car
```
Open the root **`Autonomous-Robot-Car`** folder directly in VS Code (**File $\rightarrow$ Open Folder...**). PlatformIO will detect [`platformio.ini`](platformio.ini) with both environments: `env:firebeetle2_esp32c6` and `env:uno`.

### Step 2: Build & Upload Firmware to Both MCUs
1. **Arduino Uno (`env:uno`):**
   - Verify `ACTIVE_RUN_MODE` is set to `MODE_UART_CONTROL` in [`src/Arduino_Driver/main.cpp`](src/Arduino_Driver/main.cpp) (or select `MODE_IMU_CALIBRATE` / `MODE_SERIAL_TEST` / `MODE_DEMO_LOOP` for standalone bench testing).
   - Connect the Arduino Uno via USB and run `pio run -e uno -t upload`.
   - Keep the robot completely stationary for ~2.5 s after power-on while the ICM20600 measures its 300-sample Gyro Z bias.
2. **FireBeetle 2 ESP32-C6 (`env:firebeetle2_esp32c6`):**
   - Connect the FireBeetle 2 ESP32-C6 via USB-C and run `pio run -e firebeetle2_esp32c6 -t upload`.
   - Ensure the **RPLiDAR C1** is powered by a dedicated `5V` supply ($\ge 800\text{ mA}$ startup) with a common `GND`.

### Step 3: Live USB-CDC Monitor & Debug Keys (`115200 bps`)
Open the ESP32-C6 Serial Monitor (`pio device monitor -b 115200`) to inspect 10 Hz fused telemetry or control live demos:
- `p` — Pause / Resume autonomous driving
- `s` — Immediate Emergency Stop & Pause
- `g` — Go / Resume
- `z` — Zero Arduino IMU yaw to `0.0°`
- `l` — Toggle RPLiDAR C1 fusion ON/OFF (live **Multisensor** vs. **Ultrasonic-Only** comparison)
- `r` — Print 72-sector ASCII polar radar strip (`-180°..0°..+175°`)

---

## 4. Documentation Links

- **[System Architecture](docs/system-architecture.md)** — Dual-MCU block diagram, physical geometry, pinouts, FreeRTOS tasks, and UART protocol sequence.
- **[Algorithms & Behavior Tree](docs/algorithms-and-behavior-tree.md)** — Detailed math & diagrams for RPLiDAR thin-object filtering, ISR HC-SR04, asymmetric inflation, VFH-lite, Mecanum kinematics, IMU control, Behavior Tree, and 9-state FSM.
- **[Hardware Pinouts & Config (`include/`)](include/README.md)** — Centralized macro reference for `ESP32PinConfig.h`, `ArduinoPinConfig.h`, and `RobotProtocol.h`.
- **[Firmware Libraries API (`lib/`)](lib/README.md)** — API walkthrough of all 7 PlatformIO libraries.
- **[Milestones 1–6 Guide & Checklist](docs/milestones-guide.md)** — Deliverables checklist mapped to the grading rubric (Grades 1–5).
- **[Testing, Calibration & Evaluation Log](docs/testing-and-evaluation.md)** — Calibration tables, indoor test scenarios, and Milestone 6 benchmarking tables.
