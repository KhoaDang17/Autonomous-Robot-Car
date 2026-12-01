#ifndef ARDUINO_LINK_H
#define ARDUINO_LINK_H

#include <Arduino.h>
#include "ESP32PinConfig.h"
#include "RobotProtocol.h"

struct ArduinoTelemetry {
    bool          link_alive;     // True if Uno has replied within the last 1000 ms
    bool          driver_ready;   // True once RDY or ST has been received from Uno
    bool          imu_ready;      // True if Uno reports Grove IMU ready
    char          driver_mode;    // DRIVER_MODE_IDLE ('I'), VELOCITY ('V'), ROTATING ('R')
    float         yaw_deg;        // Latest fused IMU yaw reported by Uno (deg)
    unsigned long rx_count;       // Total valid commands Arduino Uno has received from ESP32
    unsigned long raw_bytes;      // Total raw UART bytes seen on Uno RX (0 = wire/pin issue)
    unsigned long last_rx_ms;     // millis() of most recent valid packet from Uno
};

// Initialize UART1 (Serial1) on ESP32-C6 (RX=GPIO 4, TX=GPIO 5) at 115200 bps.
// Keeps UART0 (Serial0 native RX=17, TX=16) free for RPLiDAR C1.
void initArduinoLink();

// Non-blocking parser for telemetry lines arriving from Arduino Uno.
void pollArduinoLink();

// Send continuous velocity command V,<vx>,<vy>,<omega>,<hold>\n.
void sendVelocityCmd(int vx, int vy, int omega, bool hold_heading = true);

// Send non-blocking closed-loop IMU rotation command R,<delta_deg>,<pwm>\n.
// (+delta_deg = CCW left, -delta_deg = CW right).
void sendRotateCmd(float delta_deg, uint8_t pwm);

// Send immediate stop command S\n.
void sendStopCmd();

// Send IMU yaw reset command Z\n.
void sendZeroYawCmd();

// Send heartbeat / status query H\n.
void sendHeartbeatCmd();

// Return latest parsed telemetry from Arduino Uno.
ArduinoTelemetry getArduinoTelemetry();

// Return true once when Arduino Uno reports DONE,R,<yaw> for the active rotation.
bool consumeRotateDone();

#endif // ARDUINO_LINK_H
