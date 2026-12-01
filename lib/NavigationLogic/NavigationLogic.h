#ifndef NAVIGATION_LOGIC_H
#define NAVIGATION_LOGIC_H

#include <Arduino.h>
#include "ESP32PinConfig.h"
#include "RobotProtocol.h"
#include "UltrasonicSensor.h"

enum NavState : uint8_t {
    NAV_PAUSED = 0,
    NAV_WAIT_DRIVER,
    NAV_CRUISE_FORWARD,
    NAV_SIDE_STRAFE_NUDGE,
    NAV_DECIDE_TURN,
    NAV_ROTATING,
    NAV_EMERGENCY_BACKUP,
    NAV_DEADEND_ESCAPE
};

// Unified perception snapshot (3x HC-SR04 now + optional RPLiDAR C1 in Milestone 6)
struct PerceptionInput {
    UltrasonicArrayData us;
    LidarSectorData     lidar;
};

struct NavDebugSnapshot {
    NavState state;
    float    eff_left_cm;
    float    eff_center_cm;
    float    eff_right_cm;
    int      cmd_vx;
    int      cmd_vy;
    int      cmd_omega;
    float    cmd_rot_deg;
    uint8_t  consecutive_turns;
    bool     state_changed;
};

// Initialize the autonomous navigation state machine (starts in NAV_WAIT_DRIVER).
void initNavigation();

// Pause or resume autonomous driving (sends immediate STOP when paused).
void setNavigationPaused(bool paused);
bool isNavigationPaused();

// Advance the autonomous navigation state machine using the latest sensor readings.
NavDebugSnapshot updateNavigation(const PerceptionInput& input);

// Human-readable name for logging on USB Serial Monitor.
const char* navStateToString(NavState state);

#endif // NAVIGATION_LOGIC_H
