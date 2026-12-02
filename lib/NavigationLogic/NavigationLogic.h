#ifndef NAVIGATION_LOGIC_H
#define NAVIGATION_LOGIC_H

#include <Arduino.h>
#include "ESP32PinConfig.h"
#include "RobotProtocol.h"
#include "UltrasonicSensor.h"
#include "LidarSensor.h"

enum NavState : uint8_t {
    NAV_PAUSED = 0,
    NAV_WAIT_DRIVER,
    NAV_CRUISE_FORWARD,
    NAV_AVOID_SMOOTH,
    NAV_SIDE_STRAFE_NUDGE,
    NAV_DECIDE_TURN,
    NAV_ROTATING,
    NAV_EMERGENCY_BACKUP,
    NAV_DEADEND_ESCAPE
};

enum AvoidanceState : uint8_t {
    AVOID_CLEAR = 0,
    AVOID_STEERING,
    AVOID_DANGER_STOP,
    AVOID_EMERGENCY
};

// Output velocity command struct from the VFH-lite obstacle avoidance planner
struct AvoidanceCmd {
    float          vx;            // Forward (+)/Backward (-) PWM (-255..255)
    float          vy;            // Strafe Right (+)/Left (-) PWM (-255..255)
    float          wz;            // Rotate CCW Left (+)/CW Right (-) PWM (-255..255)
    AvoidanceState state;
    float          target_deg;    // Selected free-gap heading in [-180, +180) deg
    bool           gap_found;
    bool           hold_heading;
};

// Unified perception snapshot (3x ISR HC-SR04 + 72-sector RPLiDAR C1 polar scan)
struct PerceptionInput {
    UltrasonicArrayData us;
    LidarPolarScan      lidar;
};

struct NavDebugSnapshot {
    NavState       state;
    AvoidanceState avoid_state;
    float          eff_left_cm;
    float          eff_center_cm;
    float          eff_right_cm;
    float          eff_rear_cm;
    float          us_left_cm;
    float          us_center_cm;
    float          us_right_cm;
    float          lidar_front_cm;
    float          target_gap_deg;
    int            cmd_vx;
    int            cmd_vy;
    int            cmd_omega;
    float          cmd_rot_deg;
    uint8_t        consecutive_turns;
    bool           lidar_used;
    bool           us_emergency;
    bool           state_changed;
};

// Initialize the autonomous navigation & VFH-lite state machine (starts in NAV_WAIT_DRIVER).
void initNavigation();

// Pause or resume autonomous driving (sends immediate STOP when paused).
void setNavigationPaused(bool paused);
bool isNavigationPaused();

// Enable or disable RPLiDAR C1 sensor fusion (useful for Milestone 6 US-only vs Multisensor benchmark).
void setLidarFusionEnabled(bool enabled);
bool isLidarFusionEnabled();

// Advance the non-blocking multisensor fusion + VFH-lite avoidance state machine.
// Zero dynamic memory allocation, zero blocking delay() calls.
NavDebugSnapshot updateNavigation(const PerceptionInput& input);

// Copy the most recent fused 72-sector distance array (mm) for optional ASCII radar diagnostics.
void getLastFusedSectorsMm(float out_mm[LIDAR_NUM_SECTORS]);

// Human-readable name for NavState.
const char* navStateToString(NavState state);

#endif // NAVIGATION_LOGIC_H
