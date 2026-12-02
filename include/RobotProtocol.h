#ifndef ROBOT_PROTOCOL_H
#define ROBOT_PROTOCOL_H

#include <Arduino.h>

// ============================================================================
// INTER-MCU UART PROTOCOL (FireBeetle 2 ESP32-C6 <-> Arduino Uno)
// ============================================================================
// Wiring:
//   ESP32-C6 GPIO 5 (TX) -> Arduino Uno D7 (SoftwareSerial RX) [direct]
//   ESP32-C6 GPIO 4 (RX) <- Arduino Uno D4 (SoftwareSerial TX) [5V -> 3.3V divider]
//   ESP32-C6 GND         -- Arduino Uno GND
//
// Line-oriented ASCII protocol terminated with '\n' at 19200 bps
// (19200 bps is required for reliable SoftwareSerial RX on 16 MHz Arduino Uno):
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
//     ST,<mode>,<yaw>,<imu>,<rx>,<raw>\n  Periodic status (mode: I/V/R).
//     DONE,R,<yaw_deg>\n             Sent when a closed-loop R turn completes.
// ============================================================================

#define INTER_MCU_UART_BAUD      19200UL

// Driver motion mode codes reported in ST,<mode>,...
#define DRIVER_MODE_IDLE         'I'
#define DRIVER_MODE_VELOCITY     'V'
#define DRIVER_MODE_ROTATING     'R'

// 2D LiDAR (RPLiDAR C1) summary clearances (cm) for quick telemetry & legacy compatibility
struct LidarSectorData {
    float front_cm;
    float left_cm;
    float right_cm;
    float rear_cm;
    bool  is_valid;
};

#endif // ROBOT_PROTOCOL_H
