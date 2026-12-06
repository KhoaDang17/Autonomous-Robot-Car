# Autonomous Robot Car: Multisensor Object Detection & Collision Avoidance

An autonomous **4WD Mecanum Robot Car** built with a **Dual-MCU architecture**: a **DFRobot FireBeetle 2 ESP32-C6** paired with an **Arduino Uno** (100 Hz Grove 9-DOF IMU closed-loop motion controller + Keyestudio KS0560 STC8 Mecanum motor driver).

---

## 1. Hardware & Team Overview

### Hardware Architecture

- **High-Level Brain:** DFRobot FireBeetle 2 ESP32-C6 (Single-Core RISC-V 160 MHz)
  - **2D LiDAR (`UART0` @ `460800 bps`):** SLAMTEC RPLiDAR C1 (`RX = GPIO 17`, `TX = GPIO 16`), 360° planar scan at ~10 Hz, height ~260 mm.
  - **3x Front Trapezoid Ultrasonic Sensors (Non-Blocking ISR):** HC-SR04 Left (`-60°`, `TRIG=3, ECHO=2`), Center (`0°`, `TRIG=18, ECHO=6`), Right (`+60°`, `TRIG=19, ECHO=20`), height ~25 mm.
  - **Inter-MCU UART Bridge (`UART1` @ `19200 bps`):** ESP32 `GPIO 5 (TX) -> Uno D7 (RX)` direct; `Uno D4 (TX) -> ESP32 GPIO 4 (RX)`.
- **Low-Level Motion Controller:** Arduino Uno (ATmega328P, 16 MHz)
  - **9-DOF IMU (Hardware I2C `A4/A5` @ `400 kHz`):** Grove IMU 9-DOF (`ICM20600` Gyro/Accel + `AK09918` Magnetometer) for heading hold and closed-loop rotations.
  - **4WD Mecanum Drivetrain (Software I2C `D3/D5` @ `0x30`):** Keyestudio KS0560 chassis with onboard STC8 motor coprocessor and 4× 58 mm Mecanum wheels.

### Project Team
- **Team Members:** Khoa Dang, Jesse Määttänen, Mitul Ahammed
- **Supervisor:** Jawad Yasin

- **Team Members:** Khoa Dang, Jesse Määttänen, Mitul Ahammed
- **Supervisor:** Jawad Yasin

## 2. Repository Structure

```text
Autonomous-Robot-Car/
├── platformio.ini               # PlatformIO config (env:firebeetle2_esp32c6 & env:uno)
├── include/Config.h             
├── lib/MecanumCar_v2/           
└── src/
    ├── ESP32_Brain/main.cpp     
    └── Arduino_Driver/main.cpp  
```

---

## 3. Operating Principle

### Arduino Uno (`src/Arduino_Driver/main.cpp`)

- Receives commands from the ESP32-C6 via UART (`SoftwareSerial D7/D4 @ 19200`):
  - `F,<pwm>` / `B,<pwm>` : Move Forward / Backward straight (with Gyro Z heading hold)
  - `L,<pwm>` / `R,<pwm>` : Strafe Left / Right (with Gyro Z heading hold)
  - `TL,<pwm>` / `TR,<pwm>` : Rotate in place Left / Right
  - `S` : Stop
- **600 ms Watchdog**: Automatically stops all 4 wheels if no signal is received from the ESP32 for more than 0.6 seconds.

### FireBeetle 2 ESP32-C6 (`src/ESP32_Brain/main.cpp`)

Runs sequentially in `loop()`:

1. **`updateLidar()`**: Reads the RPLiDAR C1 (`UART0 @ 460800`) and bins measurements into **4 directions** (`Front / Left / Right / Back`).

2. **`updateUltrasonic()`**: Every `35 ms`, reads one of the 3 HC-SR04 sensors in turn using `pulseIn(..., 10000)` combined with a **3-sample median filter (Median-3)** to suppress spike noise.

3. **`updateAvoidance()`**:
   - Converts LiDAR distances from the robot center to the chassis bumper/edges (`16 / 12 / 9 / 8 cm`), then fuses sensors via `min(Ultrasonic, LiDAR)`.
   - Performs obstacle avoidance using `if / else` logic:
     - Front `< 20 cm`: back up briefly (if rear is clear) or rotate toward the wider side.
     - Front `< 50 cm`: Mecanum strafe if the wider side is clear (`> 35 cm`), otherwise rotate in place.
     - Close to left/right wall `< 18 cm`: gently strafe away from the wall.
     - Clear path: move straight forward (`F`).
