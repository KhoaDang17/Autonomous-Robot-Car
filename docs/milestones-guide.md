# Project Milestones & Deliverables Guide

This guide maps the **6 Course Project Milestones** directly to the implemented files in this repository so every team member can trace each requirement and deliverable for **Grade 5 – Excellent**.

---

## Milestone Overview & Code Mapping

| Milestone | Title | Relevant Code & Docs in Repo | Target Grade |
| :---: | :--- | :--- | :---: |
| **1** | Robot Assembly & System Familiarisation | [`docs/system-architecture.md`](system-architecture.md)<br>[`include/README.md`](../include/README.md)<br>[`platformio.ini`](../platformio.ini) | Grade 1 |
| **2** | Motor Control, Mecanum Kinematics & IMU Stabilization | [`lib/MecanumCar_v2/MecanumCar_v2.cpp`](../lib/MecanumCar_v2/MecanumCar_v2.cpp)<br>[`lib/CarMotion/CarMotion.cpp`](../lib/CarMotion/CarMotion.cpp)<br>[`lib/ImuHeading/ImuHeading.cpp`](../lib/ImuHeading/ImuHeading.cpp)<br>[`src/Arduino_Driver/main.cpp`](../src/Arduino_Driver/main.cpp) | Grade 1 |
| **3** | Ultrasonic Sensor Integration & Object Detection | [`lib/UltrasonicSensor/UltrasonicSensor.h`](../lib/UltrasonicSensor/UltrasonicSensor.h)<br>[`lib/UltrasonicSensor/UltrasonicSensor.cpp`](../lib/UltrasonicSensor/UltrasonicSensor.cpp)<br>[`docs/testing-and-evaluation.md`](testing-and-evaluation.md) | Grade 1 |
| **4** | Autonomous Collision Avoidance & Inter-MCU Link | [`lib/NavigationLogic/NavigationLogic.cpp`](../lib/NavigationLogic/NavigationLogic.cpp)<br>[`lib/ArduinoLink/ArduinoLink.cpp`](../lib/ArduinoLink/ArduinoLink.cpp)<br>[`include/RobotProtocol.h`](../include/RobotProtocol.h)<br>[`docs/algorithms-and-behavior-tree.md`](algorithms-and-behavior-tree.md) | Grade 2 |
| **5** | Testing, Evaluation, & Optimisation | [`docs/testing-and-evaluation.md`](testing-and-evaluation.md)<br>[`lib/UltrasonicSensor/UltrasonicSensor.cpp`](../lib/UltrasonicSensor/UltrasonicSensor.cpp)<br>[`src/Arduino_Driver/main.cpp`](../src/Arduino_Driver/main.cpp) | Grade 3 – 4 |
| **6** | Advanced Multisensor Object Detection & VFH-Lite Avoidance (3x US + RPLiDAR C1 + 9-DOF IMU) | [`lib/LidarSensor/LidarSensor.cpp`](../lib/LidarSensor/LidarSensor.cpp)<br>[`lib/NavigationLogic/NavigationLogic.cpp`](../lib/NavigationLogic/NavigationLogic.cpp)<br>[`src/ESP32_Brain/main.cpp`](../src/ESP32_Brain/main.cpp) | **Grade 5** |

---

## Detailed Checklist per Milestone

### Milestone 1: Robot Assembly and System Familiarisation
- [x] Assemble the **Keyestudio KS0560 4WD Mecanum Robot Car** chassis (`240 × 210 mm`), Arduino Uno, Grove IMU 9-DOF, battery/power rail, and mounts for the **3 trapezoid HC-SR04 sensors** (`~25 mm` height), **FireBeetle 2 ESP32-C6**, and **SLAMTEC RPLiDAR C1** (`~260 mm` height).
- [x] Verify PlatformIO builds and uploads firmware to both Arduino Uno (`env:uno`) and ESP32-C6 (`env:firebeetle2_esp32c6`) from the unified root [`platformio.ini`](../platformio.ini).
- **Deliverables:** Photograph of assembled robot, system block diagram & geometry/pinout documentation ([`docs/system-architecture.md`](system-architecture.md)), and upload demonstration.

### Milestone 2: Motor Control, Kinematics & IMU-Assisted Movement
- [x] Implement STC8 I2C motor control (`0x30`, Software I2C `D3/D5`) in [`lib/MecanumCar_v2/`](../lib/MecanumCar_v2/) and 4WD Mecanum inverse kinematics + 100 Hz PD heading hold & closed-loop IMU rotation in [`lib/CarMotion/`](../lib/CarMotion/) + [`lib/ImuHeading/`](../lib/ImuHeading/).
- [x] Verify interactive movement (`MODE_SERIAL_TEST`, `MODE_DEMO_LOOP`) and production UART commands (`V,<vx>,<vy>,<omega>,<hold>`, `R,<delta_deg>,<pwm>`, `S`, `Z`, `H`) over `SoftwareSerial` (`D7/D4 @ 19200 bps`).
- **Deliverables:** C/C++ motor/IMU code, movement demonstration, and API explanation ([`lib/README.md`](../lib/README.md)).

### Milestone 3: Ultrasonic Sensor Integration and Object Detection
- [x] Implement non-blocking `IRAM_ATTR` GPIO interrupt timing (zero `pulseIn()`) for all 3 front trapezoid HC-SR04 sensors (`Left = 3/2 @ -60°`, `Center = 18/6 @ 0°`, `Right = 19/20 @ +60°`) with `L -> R -> C` `35 ms` round-robin scheduling and 3-sample median filtering in [`lib/UltrasonicSensor/UltrasonicSensor.cpp`](../lib/UltrasonicSensor/UltrasonicSensor.cpp).
- [ ] Measure known target distances with a ruler and record Serial Monitor readings in [`docs/testing-and-evaluation.md`](testing-and-evaluation.md).
- **Deliverables:** C/C++ ultrasonic sensing code, distance demo, calibration table, and threshold justification (`BUMPER_EMERGENCY_MM = 140 mm`, `BUMPER_STOP_MM = 200 mm`, `BUMPER_AVOID_MM = 800 mm`).

### Milestone 4: Autonomous Collision Avoidance
- [x] Run the full ESP32-C6 $\rightarrow$ `UART1 (19200 bps)` $\rightarrow$ Arduino Uno autonomous loop (`src/ESP32_Brain/main.cpp` + `src/Arduino_Driver/main.cpp`).
- **Deliverables:** Complete C/C++ avoidance code, Behavior Tree & 9-state FSM diagrams ([`docs/algorithms-and-behavior-tree.md`](algorithms-and-behavior-tree.md)), live demonstration, and decision-making explanation.

### Milestone 5: Testing, Evaluation, and Optimisation
- [ ] Evaluate the robot on an indoor test course (flat wall, thin chair legs, corridor, L-corner, U-shaped dead-end, glass/dark surfaces, open room).
- [x] Verify timeout handling (`ULTRASONIC_TIMEOUT_US = 22000 us` $\rightarrow$ `350 cm`), acoustic cross-talk prevention (`35 ms` `L -> R -> C`), median-3 noise rejection, clear hysteresis (`80 mm`), turn memory (`2500 ms`), and Arduino Uno UART watchdog (`UART_COMMAND_TIMEOUT_MS = 600 ms`).
- **Deliverables:** Updated code, test plan, recorded results, identified problems, and improvement summary in [`docs/testing-and-evaluation.md`](testing-and-evaluation.md).

### Milestone 6: Advanced Multisensor Object Detection & Collision Avoidance (Grade 5)
- [x] Complete the **RPLiDAR C1** `UART0` (`RX = 17`, `TX = 16`, `460800 bps`) protocol FSM, 72-sector polar binning, and dual-confirmation thin-object filter in [`lib/LidarSensor/LidarSensor.cpp`](../lib/LidarSensor/LidarSensor.cpp).
- [x] Implement **asymmetric obstacle inflation**, **coordinate-aligned conservative `min()` fusion**, **rectangular swept collision box**, and **VFH-lite continuous steering** in [`lib/NavigationLogic/NavigationLogic.cpp`](../lib/NavigationLogic/NavigationLogic.cpp).
- [ ] Benchmark **Ultrasonic-Only** vs. **Multisensor (3x US + RPLiDAR C1)** live using the USB Serial `l` toggle key and record metrics in [`docs/testing-and-evaluation.md`](testing-and-evaluation.md).
- **Deliverables:** Working multisensor robotic system, integrated C/C++ code, architecture & algorithm documentation, and quantitative performance comparison.
