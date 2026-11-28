# Autonomous Robot Car: Object Detection & Collision Avoidance

An autonomous **4WD Mecanum Robot Car** project using a **DFRobot FireBeetle 2 ESP32-C6** and a **3-sensor front trapezoid HC-SR04 Ultrasonic array**.

> [!NOTE]
> The car driving control, inter-MCU connection, and LiDAR modules have been removed so the driving control system can be rebuilt from scratch. The ultrasonic sensor library and test bench remain intact.

---

## 1. Hardware & Team Overview

### Current Hardware Focus
- **Main Controller:** DFRobot FireBeetle 2 ESP32-C6
  - **3x Front Ultrasonic Sensors (Trapezoid Layout):** HC-SR04 Left, Center, Right (`TRIG: {18, 14, 3}`, `ECHO: {1, 2, 6}`)

### Project Team
- **Team Members:** Khoa Dang, Mitul Ahammed
- **Supervisor:** Jawad Yasin

---

## 2. Repository Structure

```text
Autonomous-Robot-Car/
├── platformio.ini                        # PlatformIO config (env:firebeetle2_esp32c6)
├── README.md                             # Project overview & quick-start guide (this file)
├── .gitignore                            # Ignores .pio/, .cache/, .vscode/, compile_commands.json, & OS temp files
│
├── include/                              # Shared hardware pin mappings & parameter configs (-Iinclude)
│   ├── README.md                         # Ultrasonic pinout tables & threshold reference
│   └── ESP32PinConfig.h                  # FireBeetle 2 ESP32-C6 GPIOs (3x Ultrasonic) & constants
│
├── lib/                                  # Modular firmware libraries
│   ├── README.md                         # UltrasonicSensor API reference & code walkthrough
│   └── UltrasonicSensor/
│       ├── UltrasonicSensor.h            # 3-sensor trapezoid HC-SR04 array declarations (ESP32)
│       └── UltrasonicSensor.cpp          # Sequential 3-sensor trigger/echo timing & timeout handling (ESP32)
│
├── src/                                  # MCU entry points (selected via build_src_filter in platformio.ini)
│   └── ESP32_Brain/
│       └── main.cpp                      # Main ESP32-C6 entry point (ready for rebuilding driving control)
│
├── test/                                 # Standalone hardware tests & PlatformIO unit tests
│   ├── README                            # PlatformIO Test Runner notes
│   └── ultrasonics_test.cpp              # Standalone 3-sensor trapezoid HC-SR04 bench test sketch
│
└── docs/                                 # Course Deliverables & Evaluation Templates
    ├── milestones-guide.md               # Checklist & code mapping for Course Milestones 1 through 6
    └── testing-and-evaluation.md         # Calibration tables & test logs for Milestones 3, 5, & 6
```

---

## 3. Quick Start Guide for Team Members

### Prerequisites
1. Install **[Visual Studio Code](https://code.visualstudio.com/)**.
2. Install the **[PlatformIO IDE](https://platformio.org/install/ide?install=vscode)** extension inside VS Code.

### Step 1: Clone and Open the Project
```bash
git clone <your-github-repo-url>
cd Autonomous-Robot-Car
```
Open the root **`Autonomous-Robot-Car`** folder directly in VS Code (**File $\rightarrow$ Open Folder...**). PlatformIO will automatically detect [`platformio.ini`](platformio.ini) and load `env:firebeetle2_esp32c6`.

### Step 2: Build & Upload the FireBeetle 2 ESP32-C6 Firmware
1. Select the PlatformIO environment **`env:firebeetle2_esp32c6`** in the bottom status bar (or run `pio run -e firebeetle2_esp32c6`).
2. Connect the **DFRobot FireBeetle 2 ESP32-C6** via USB-C and click **Build ($\checkmark$)** or **Upload ($\rightarrow$)**.
3. Read [`include/README.md`](include/README.md) and [`lib/README.md`](lib/README.md) for ultrasonic pin definitions and API usage.

---

## 4. Documentation & Milestone Links

- **[Milestones 1–6 Guide & Checklist](docs/milestones-guide.md)** — Step-by-step deliverables checklist mapped to the project grading rubric (Grades 1–5).
- **[Testing, Calibration & Evaluation Log](docs/testing-and-evaluation.md)** — Ready-to-use tables for ultrasonic distance calibration and obstacle test runs.
