# Testing, Calibration, and Evaluation Log

Use this document to record experimental measurements and testing evidence for **Milestone 3**, **Milestone 5**, and **Milestone 6**, as well as the final presentation/report. All pin assignments, thresholds, and algorithms below match the implemented firmware in [`include/ESP32PinConfig.h`](../include/ESP32PinConfig.h) and [`include/ArduinoPinConfig.h`](../include/ArduinoPinConfig.h).

---

## 1. Milestone 3: Ultrasonic Sensor Distance Calibration (3-Sensor Trapezoid Array)

Place a flat obstacle at known distances in front of each HC-SR04 sensor (`Left = GPIO 3/2 @ -60°`, `Center = GPIO 18/6 @ 0°`, `Right = GPIO 19/20 @ +60°`) and record the filtered `US(L,C,R)` values printed by the ESP32-C6 USB Serial Monitor (`115200 bps`).

### 1.1 Actual vs. Measured Distance Table

| Trial | Actual Distance ($\text{cm}$) | Left Sensor ($\text{cm}$) | Center Sensor ($\text{cm}$) | Right Sensor ($\text{cm}$) | Absolute Error ($\text{cm}$) | Expected Zone (Center Bumper) |
| :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | `10.0` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | `Emergency Bypass (< 15 cm)` |
| 2 | `18.0` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | `Danger Stop (< 20 cm bumper / < 36 cm LiDAR)` |
| 3 | `35.0` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | `VFH-Lite Avoidance (< 80 cm bumper)` |
| 4 | `60.0` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | `VFH-Lite Avoidance (< 80 cm bumper)` |
| 5 | `120.0` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | `Clear Cruise (> 80 cm bumper)` |

### 1.2 Justification of Selected Safety Distance Thresholds
All thresholds are defined from physical chassis edges and transformed into the unified **LiDAR-center coordinate frame** (`LIDAR_TO_FRONT_MM = 160 mm`, `LIDAR_TO_LEFT_MM = 120 mm`, `LIDAR_TO_RIGHT_MM = 90 mm`, `LIDAR_TO_REAR_MM = 80 mm`):
- **Direct US Emergency Bypass (`15.0 cm` center / `14.0 cm` both sides) & Fused Emergency (`14.0 cm` bumper = `30.0 cm` LiDAR):** Provides sub-35 ms reaction margin against braking inertia at cruise speed (`NAV_CRUISE_PWM = 74`) and sudden close-range low obstacles.
- **Danger Stop & Turn (`20.0 cm` bumper = `36.0 cm` LiDAR):** Leaves adequate rotational clearance (`ROBOT_RADIUS_MM = 200 mm` corner radius) to perform a clean in-place closed-loop IMU turn without clipping walls.
- **VFH-Lite Avoidance Horizon (`80.0 cm` bumper = `96.0 cm` LiDAR):** Gives the Mecanum drivetrain enough lead distance to smoothly combine forward motion, lateral strafing, and proportional yaw steering around chair legs and walls without stopping.

---

## 2. Milestone 5: Obstacle Avoidance Test Plan & Evaluation

### 2.1 Indoor Test Course Scenarios

| Scenario ID | Obstacle Arrangement | Expected Robot Behaviour | Observed Behaviour / Success Rate (e.g. `5/5`) | Notes / Code Module |
| :---: | :--- | :--- | :--- | :--- |
| **T1** | Flat wall straight ahead | Decelerates in `[36, 96] cm`; stops at `< 36 cm` (`NAV_DECIDE_TURN`), settles `120 ms`, executes closed-loop IMU turn toward best 360° gap | _TBD_ | `NavigationLogic.cpp` + `CarMotion.cpp` |
| **T2** | Thin chair/table leg (`2–3 cm` wide) at `30°–55°` | Detected via LiDAR dual-confirmation thin-object filter & caught by asymmetric rectangular collision box `[-160, +130] mm`; steers smoothly around via VFH-lite | _TBD_ | `LidarSensor.cpp` + `computeRectangularFrontBoxMinYMm()` |
| **T3** | Angled obstacle / wall on one flank | Enters `NAV_SIDE_STRAFE_NUDGE` (pure lateral strafe if `< 9.5 cm` edge, diagonal strafe if `< 17 cm` edge) until `+8 cm` clear hysteresis | _TBD_ | `NAV_SIDE_STRAFE_NUDGE` in `NavigationLogic.cpp` |
| **T4** | Narrow corridor (both flanks `< 17 cm` edge) | Slows to `NAV_SLOW_PWM` (`54`) and centers proportionally using true body-edge clearance `(right_edge - left_edge)` with IMU heading hold | _TBD_ | Corridor centering in `NavigationLogic.cpp` |
| **T5** | U-shaped dead-end trap | Escalates via `boxed_in` or `consecutive_turns >= 3` into `NAV_DEADEND_ESCAPE`: checks rear LiDAR (`>= 26 cm`), backs up `650 ms`, executes 360° exit / `160°` U-turn | _TBD_ | `NAV_DEADEND_ESCAPE` in `NavigationLogic.cpp` |
| **T6** | Low glass door / dark matte baseboard (`~3 cm` high) | Missed by upper LiDAR (`260 mm` height) but caught by floor-level HC-SR04 (`25 mm` height) via conservative `min()` fusion & emergency bypass | _TBD_ | `UltrasonicSensor.cpp` + `buildFusedAndInflatedHistogram()` |
| **T7** | Open room (`> 350 cm`, no echo) | Ultrasonic timeout (`22 ms`) maps to `350.0 cm`; robot cruises straight at `PWM 74` with 100 Hz PD IMU heading hold | _TBD_ | `UltrasonicSensor.cpp` + `ImuHeading.cpp` |

### 2.2 Problems Encountered & Engineering Solutions Implemented

| Problem Identified | Root Cause | Solution Implemented in Code | Effect on Performance |
| :--- | :--- | :--- | :--- |
| `pulseIn()` blocked `UART0` on single-core ESP32-C6 | Blocking echo waits (up to `25 ms`) starved the `460800 bps` RPLiDAR RX buffer | Replaced `pulseIn()` with `IRAM_ATTR` `CHANGE` interrupts + FreeRTOS Priority 4 `lidarTask` (`4096 B` RX buffer) | Zero LiDAR UART buffer overflows while polling 3 HC-SR04 channels continuously |
| Acoustic cross-talk & single-ping ultrasonic glitches | Adjacent HC-SR04 cones picked up stray echoes or transient spikes | `L -> R -> C` firing order (`120°` jump) with `35 ms` interval (`105 ms` cycle) + 3-sample sliding median filter | Eliminated phantom cross-talk readings and spurious spikes |
| Thin chair legs disappearing in noise filters | Standard 2-hit sector filtering discarded 1-ray hits on `2–3 cm` legs | Lowered `LIDAR_MIN_QUALITY` to `5` and added cross-sector neighbor + 2-revolution temporal persistence (`±180 mm`) | Reliably detects narrow dark/steel chair legs without dust false positives |
| Front-left wheel clipping angled obstacles | Asymmetric LiDAR mounting (`120 mm` left vs. `90 mm` right) & narrow angular cone | Asymmetric obstacle inflation (`165 mm` L / `135 mm` R) + Cartesian rectangular swept collision box `[-160, +130] mm` | Prevents corner clipping on asymmetric flanks |
| Mecanum straight-line drift & inaccurate open-loop turns | Unequal wheel/roller friction without wheel encoders | Added Grove IMU 9-DOF (`ICM20600` + `AK09918`) running 100 Hz PD heading hold (`Kp=3.0, Kd=0.2`) & closed-loop turns (`±1.5°`) | Straight cruising and accurate repeatable turns |
| Runaway motion if ESP32-C6 stalls or UART disconnects | Arduino Uno kept executing the last velocity command | Added `600 ms` UART watchdog (`UART_COMMAND_TIMEOUT_MS`) on Uno + `100 ms` keepalive from ESP32 | Robot automatically brakes within `0.6 s` if link drops |

---

## 3. Milestone 6: Ultrasonic-Only vs. Multisensor (3x US + RPLiDAR C1) Benchmark

Press the **`l` key** in the ESP32-C6 USB Serial Monitor (`115200 bps`) to toggle RPLiDAR C1 sensor fusion ON/OFF live (`[ON]` vs. `[OFF]`) and compare both modes on the same indoor obstacle course:

| Evaluation Metric | 3x Trapezoid Ultrasonic-Only (`l` = `[OFF]`) | Multisensor: 3x US + RPLiDAR C1 (`l` = `[ON]`) | Improvement Summary |
| :--- | :--- | :--- | :--- |
| **Field of View (FOV)** | Front trapezoid cones (`-80°` to `+80°`, blind sides/rear) | Full `360°` laser scan (`72 × 5°` sectors) + 3 low-level acoustic cones | Complete side & rear awareness (rear-safe backup + 360° exit planning) |
| **Thin / Narrow Obstacles (Chair Legs)** | Acoustic cone misses or weakly reflects off thin round legs | High-resolution laser + dual-confirmation thin-object filter detects reliably | Dramatically fewer grazing collisions on chair/table legs |
| **Glass / Dark / Low Obstacles** | Detects glass doors, matte-black surfaces & low casters (`25 mm` height) | Laser passes through glass or misses floor-level objects; `min()` fusion keeps full US protection | Best of both modalities via dual-elevation conservative fusion |
| **Trajectory Smoothness** | Frequent stop-and-turn reactions at `< 36 cm` | Early continuous VFH-lite steering & lateral strafing starting at `96 cm` | Smoother, faster continuous navigation without unnecessary stops |
| **Collision Rate (across 10 runs)** | _TBD_ | _TBD_ | _TBD_ |
| **Average Course Completion Time** | _TBD_ | _TBD_ | _TBD_ |
