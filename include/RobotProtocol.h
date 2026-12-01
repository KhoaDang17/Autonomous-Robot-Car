#ifndef ROBOT_PROTOCOL_H
#define ROBOT_PROTOCOL_H

#include <Arduino.h>

// ============================================================================
// INTER-MCU UART PROTOCOL (FireBeetle 2 ESP32-C6 <-> Arduino Uno)
// ============================================================================
// Wiring:
//   ESP32-C6 GPIO 5 (TX) -> Arduino Uno D0 (RX)
//   ESP32-C6 GPIO 4 (RX) <- Arduino Uno D1 (TX)  [Use 5V -> 3.3V divider!]
//   ESP32-C6 GND         -- Arduino Uno GND
//
// Line-oriented ASCII protocol terminated with '\n' at 115200 bps:
//
//   ESP32-C6 -> Arduino Uno:
//     V,<vx>,<vy>,<omega>,<hold>\n   Continuous velocity (-255..255).
//                                    hold=1 locks IMU heading when omega==0.
//     R,<delta_deg>,<pwm>\n          Non-blocking closed-loop IMU rotation
//                                    (+deg = CCW left, -deg = CW right).
//     S\n                            Immediate stop & cancel active motion.
//     Z\n                            Reset IMU yaw to 0.0 deg.
//     H\n                            Heartbeat / request status snapshot.
//
//   Arduino Uno -> ESP32-C6:
//     RDY,<imu_ready>\n              Sent once after boot + gyro calibration.
//     ST,<mode>,<yaw_deg>,<imu>\n    Periodic status (mode: I/V/R).
//     DONE,R,<yaw_deg>\n             Sent when a closed-loop R turn completes.
// ============================================================================

// Use 38400 bps for inter-MCU link: on 16 MHz ATmega328P (Uno), 115200 bps has
// a +2.1% baud error whereas 38400 bps has only +0.2% error (much more reliable
// when receiving 3.3V TX signals from ESP32-C6 on Uno D0).
#define INTER_MCU_UART_BAUD      38400UL

// Driver motion mode codes reported in ST,<mode>,...
#define DRIVER_MODE_IDLE         'I'
#define DRIVER_MODE_VELOCITY     'V'
#define DRIVER_MODE_ROTATING     'R'

// Future Milestone 6 hook: 2D LiDAR (RPLiDAR C1) sector clearances
struct LidarSectorData {
    float front_cm;
    float left_cm;
    float right_cm;
    bool  is_valid;
};

#endif // ROBOT_PROTOCOL_H
