#include "NavigationLogic.h"
#include "ArduinoLink.h"
#include <math.h>

static NavState      nav_state          = NAV_WAIT_DRIVER;
static NavState      prev_reported      = NAV_PAUSED;
static unsigned long state_enter_ms     = 0;
static unsigned long last_cmd_sent_ms   = 0;
static unsigned long last_turn_ms       = 0;

static int8_t        strafe_dir         = 0;    // +1 = strafe right, -1 = strafe left
static int8_t        last_turn_dir      = 1;    // +1 = CCW left, -1 = CW right
static uint8_t       consecutive_turns  = 0;
static uint8_t       consecutive_backups = 0;
static uint8_t       backup_phase       = 0;
static bool          decide_ready       = false;

static int           last_cmd_vx        = 0;
static int           last_cmd_vy        = 0;
static int           last_cmd_omega     = 0;
static float         last_cmd_rot_deg   = 0.0f;

static constexpr unsigned long STRAFE_MIN_HOLD_MS     = 180UL;
static constexpr unsigned long STRAFE_MAX_DURATION_MS = 1500UL;
static constexpr unsigned long CRUISE_CLEAR_RESET_MS  = 1200UL;
static constexpr unsigned long ROTATE_IDLE_GRACE_MS   = 450UL;

static void transitionTo(NavState next_state) {
    nav_state      = next_state;
    state_enter_ms = millis();
    backup_phase   = 0;
    decide_ready   = false;
    last_cmd_rot_deg = 0.0f;

    if (next_state == NAV_PAUSED ||
        next_state == NAV_DECIDE_TURN ||
        next_state == NAV_EMERGENCY_BACKUP ||
        next_state == NAV_DEADEND_ESCAPE) {
        sendStopCmd();
        last_cmd_vx      = 0;
        last_cmd_vy      = 0;
        last_cmd_omega   = 0;
        last_cmd_sent_ms = millis();
    }
}

static void issueVelocity(int vx, int vy, int omega, bool hold_heading) {
    unsigned long now_ms = millis();
    bool changed = (vx != last_cmd_vx || vy != last_cmd_vy || omega != last_cmd_omega);
    if (changed || (now_ms - last_cmd_sent_ms >= NAV_CMD_KEEPALIVE_MS)) {
        sendVelocityCmd(vx, vy, omega, hold_heading);
        last_cmd_vx      = vx;
        last_cmd_vy      = vy;
        last_cmd_omega   = omega;
        last_cmd_sent_ms = now_ms;
    }
}

static void fusePerception(const PerceptionInput& input,
                           float& left_cm, float& center_cm, float& right_cm) {
    left_cm   = input.us.left_cm;
    center_cm = input.us.center_cm;
    right_cm  = input.us.right_cm;

    // Conservative min-fusion hook for Milestone 6 (RPLiDAR C1)
    if (input.lidar.is_valid) {
        if (input.lidar.left_cm   > 0.0f) left_cm   = fminf(left_cm,   input.lidar.left_cm);
        if (input.lidar.front_cm  > 0.0f) center_cm = fminf(center_cm, input.lidar.front_cm);
        if (input.lidar.right_cm  > 0.0f) right_cm  = fminf(right_cm,  input.lidar.right_cm);
    }
}

static int computeCruiseSpeed(float center_cm) {
    if (center_cm >= CENTER_SLOW_DISTANCE_CM) {
        return NAV_CRUISE_PWM;
    }
    if (center_cm <= SAFE_FRONT_DISTANCE_CM) {
        return NAV_SLOW_PWM;
    }
    float ratio = (center_cm - SAFE_FRONT_DISTANCE_CM) /
                  (CENTER_SLOW_DISTANCE_CM - SAFE_FRONT_DISTANCE_CM);
    int pwm = NAV_SLOW_PWM + static_cast<int>(ratio * (NAV_CRUISE_PWM - NAV_SLOW_PWM) + 0.5f);
    return constrain(pwm, NAV_SLOW_PWM, NAV_CRUISE_PWM);
}

static int8_t chooseTurnDirection(float left_cm, float right_cm) {
    unsigned long now_ms = millis();
    // Anti-oscillation memory: if both sides look nearly equal right after a
    // recent turn, keep rotating in the same direction instead of flipping L/R.
    if ((now_ms - last_turn_ms <= NAV_TURN_MEMORY_MS) &&
        (fabsf(left_cm - right_cm) < 10.0f)) {
        return last_turn_dir;
    }
    return (left_cm >= right_cm) ? 1 : -1;
}

void initNavigation() {
    nav_state         = NAV_WAIT_DRIVER;
    prev_reported     = NAV_PAUSED;
    state_enter_ms    = millis();
    last_cmd_sent_ms  = 0;
    last_turn_ms      = 0;
    strafe_dir        = 0;
    last_turn_dir       = 1;
    consecutive_turns   = 0;
    consecutive_backups = 0;
    backup_phase        = 0;
    decide_ready      = false;
    last_cmd_vx       = 0;
    last_cmd_vy       = 0;
    last_cmd_omega    = 0;
    last_cmd_rot_deg  = 0.0f;
}

void setNavigationPaused(bool paused) {
    if (paused) {
        transitionTo(NAV_PAUSED);
    } else if (nav_state == NAV_PAUSED) {
        resetUltrasonicFilter();
        consecutive_turns = 0;
        transitionTo(NAV_CRUISE_FORWARD);
    }
}

bool isNavigationPaused() {
    return (nav_state == NAV_PAUSED);
}

NavDebugSnapshot updateNavigation(const PerceptionInput& input) {
    float left_cm   = MAX_VALID_DISTANCE_CM;
    float center_cm = MAX_VALID_DISTANCE_CM;
    float right_cm  = MAX_VALID_DISTANCE_CM;
    fusePerception(input, left_cm, center_cm, right_cm);

    unsigned long now_ms     = millis();
    unsigned long elapsed_ms = now_ms - state_enter_ms;
    ArduinoTelemetry drv     = getArduinoTelemetry();

    switch (nav_state) {
        case NAV_PAUSED:
            if (now_ms - last_cmd_sent_ms >= 300UL) {
                sendStopCmd();
                last_cmd_sent_ms = now_ms;
            }
            break;

        case NAV_WAIT_DRIVER:
            // Poll Uno until gyro calibration finishes and RDY/ST arrives,
            // or proceed after fallback timeout in case RX line is unplugged.
            if (now_ms - last_cmd_sent_ms >= 250UL) {
                sendHeartbeatCmd();
                last_cmd_sent_ms = now_ms;
            }
            if (drv.driver_ready || elapsed_ms >= NAV_DRIVER_WAIT_TIMEOUT_MS) {
                sendZeroYawCmd();
                scanFreshUltrasonicSensors(2);
                transitionTo(NAV_CRUISE_FORWARD);
            }
            break;

        case NAV_CRUISE_FORWARD: {
            bool front_emerg = isObstacleDetected(center_cm, EMERGENCY_STOP_DISTANCE_CM);
            bool front_close = isObstacleDetected(center_cm, SAFE_FRONT_DISTANCE_CM);
            bool left_crit   = isObstacleDetected(left_cm,   CRITICAL_SIDE_DISTANCE_CM);
            bool right_crit  = isObstacleDetected(right_cm,  CRITICAL_SIDE_DISTANCE_CM);
            bool left_close  = isObstacleDetected(left_cm,   SAFE_SIDE_DISTANCE_CM);
            bool right_close = isObstacleDetected(right_cm,  SAFE_SIDE_DISTANCE_CM);

            if (front_emerg || (left_crit && right_crit)) {
                transitionTo(NAV_EMERGENCY_BACKUP);
                break;
            }

            if (front_close) {
                transitionTo(NAV_DECIDE_TURN);
                break;
            }

            // Single-side obstacle detected by +/-60 deg sensor -> Mecanum strafe nudge
            if (left_close && !right_close) {
                strafe_dir = 1;  // Obstacle on left -> strafe RIGHT (+vy)
                transitionTo(NAV_SIDE_STRAFE_NUDGE);
                break;
            }
            if (right_close && !left_close) {
                strafe_dir = -1; // Obstacle on right -> strafe LEFT (-vy)
                transitionTo(NAV_SIDE_STRAFE_NUDGE);
                break;
            }

            // Both sides close but center open -> narrow corridor centering mode
            if (left_close && right_close) {
                float diff = right_cm - left_cm; // +diff -> more space on right (+vy)
                int vy_center = 0;
                if (fabsf(diff) > 3.0f) {
                    vy_center = constrain(static_cast<int>(diff * 3.0f), -50, 50);
                }
                issueVelocity(NAV_SLOW_PWM, vy_center, 0, true);
                break;
            }

            // All 3 sensors clear -> smooth straight cruise with IMU heading hold
            int vx = computeCruiseSpeed(center_cm);
            issueVelocity(vx, 0, 0, true);

            if (elapsed_ms >= CRUISE_CLEAR_RESET_MS) {
                consecutive_turns   = 0;
                consecutive_backups = 0;
            }
            break;
        }

        case NAV_SIDE_STRAFE_NUDGE: {
            bool front_emerg = isObstacleDetected(center_cm, EMERGENCY_STOP_DISTANCE_CM);
            bool front_close = isObstacleDetected(center_cm, SAFE_FRONT_DISTANCE_CM);

            if (front_emerg) {
                transitionTo(NAV_EMERGENCY_BACKUP);
                break;
            }
            if (front_close) {
                transitionTo(NAV_DECIDE_TURN);
                break;
            }

            float escaping_side_cm = (strafe_dir > 0) ? left_cm  : right_cm;
            float target_side_cm   = (strafe_dir > 0) ? right_cm : left_cm;

            // Stop strafing into the opposite wall if it gets critically close
            if (isObstacleDetected(target_side_cm, CRITICAL_SIDE_DISTANCE_CM)) {
                transitionTo(NAV_CRUISE_FORWARD);
                break;
            }

            // Cleared the side obstacle with hysteresis margin -> resume straight cruise
            if (elapsed_ms >= STRAFE_MIN_HOLD_MS &&
                escaping_side_cm >= (SAFE_SIDE_DISTANCE_CM + CLEAR_HYSTERESIS_CM)) {
                transitionTo(NAV_CRUISE_FORWARD);
                break;
            }

            // Avoid endless crab-walking along a long angled wall -> rotate away instead
            if (elapsed_ms >= STRAFE_MAX_DURATION_MS) {
                transitionTo(NAV_DECIDE_TURN);
                break;
            }

            // Pure lateral strafe if critically close; smooth diagonal otherwise
            if (isObstacleDetected(escaping_side_cm, CRITICAL_SIDE_DISTANCE_CM)) {
                issueVelocity(0, strafe_dir * NAV_STRAFE_PWM, 0, true);
            } else {
                int diag_vy = static_cast<int>(strafe_dir * NAV_STRAFE_PWM * 0.85f);
                issueVelocity(NAV_SLOW_PWM, diag_vy, 0, true);
            }
            break;
        }

        case NAV_DECIDE_TURN: {
            if (elapsed_ms < NAV_SETTLE_PAUSE_MS) {
                break; // Let robot come to a clean stop before sampling
            }

            if (!decide_ready) {
                // Take fresh samples while stationary for accurate direction choice
                UltrasonicArrayData fresh = scanFreshUltrasonicSensors(2);
                PerceptionInput fresh_in = input;
                fresh_in.us = fresh;
                fusePerception(fresh_in, left_cm, center_cm, right_cm);
                decide_ready = true;
            }

            // Re-check front: if a dynamic obstacle moved away, resume cruising;
            // if it got dangerously close, back up first.
            if (center_cm >= (SAFE_FRONT_DISTANCE_CM + CLEAR_HYSTERESIS_CM)) {
                consecutive_turns = 0;
                transitionTo(NAV_CRUISE_FORWARD);
                break;
            }
            if (isObstacleDetected(center_cm, EMERGENCY_STOP_DISTANCE_CM) &&
                consecutive_backups < 2) {
                consecutive_backups++;
                transitionTo(NAV_EMERGENCY_BACKUP);
                break;
            }
            consecutive_backups = 0;

            bool left_blocked  = isObstacleDetected(left_cm,  SAFE_SIDE_DISTANCE_CM);
            bool right_blocked = isObstacleDetected(right_cm, SAFE_SIDE_DISTANCE_CM);

            // Dead-end (all 3 sides blocked) or stuck rotating repeatedly -> escape
            if ((left_blocked && right_blocked) ||
                (consecutive_turns >= NAV_MAX_CONSECUTIVE_TURNS)) {
                transitionTo(NAV_DEADEND_ESCAPE);
                break;
            }

            int8_t dir = chooseTurnDirection(left_cm, right_cm);
            float open_side_cm = (dir > 0) ? left_cm : right_cm;
            float angle_mag = (open_side_cm >= 60.0f && center_cm >= 24.0f)
                                  ? NAV_TURN_SMALL_DEG
                                  : NAV_TURN_MEDIUM_DEG;
            float delta_deg = dir * angle_mag;

            last_turn_dir = dir;
            last_turn_ms  = millis();
            consecutive_turns++;

            transitionTo(NAV_ROTATING);
            last_cmd_rot_deg = delta_deg;
            sendRotateCmd(delta_deg, NAV_ROTATE_PWM);
            last_cmd_sent_ms = millis();
            break;
        }

        case NAV_ROTATING: {
            bool done = consumeRotateDone();

            // Redundant completion detection if a single DONE,R packet was dropped
            if (!done && drv.link_alive &&
                elapsed_ms >= ROTATE_IDLE_GRACE_MS &&
                drv.driver_mode == DRIVER_MODE_IDLE) {
                done = true;
            }

            // Fallback timeout if 2-way telemetry is unavailable
            unsigned long fallback_ms = drv.link_alive
                ? NAV_ROTATE_WAIT_TIMEOUT_MS
                : min(NAV_ROTATE_WAIT_TIMEOUT_MS,
                      1000UL + static_cast<unsigned long>(fabsf(last_cmd_rot_deg) * 16.0f));
            if (!done && elapsed_ms >= fallback_ms) {
                sendStopCmd();
                done = true;
            }

            if (!done) {
                if (now_ms - last_cmd_sent_ms >= 300UL) {
                    sendHeartbeatCmd();
                    last_cmd_sent_ms = now_ms;
                }
                break;
            }

            // Rotation complete: flush stale pre-turn ultrasonic readings
            delay(80);
            UltrasonicArrayData fresh = scanFreshUltrasonicSensors(2);
            PerceptionInput fresh_in = input;
            fresh_in.us = fresh;
            fusePerception(fresh_in, left_cm, center_cm, right_cm);

            if (isObstacleDetected(center_cm, EMERGENCY_STOP_DISTANCE_CM)) {
                transitionTo(NAV_EMERGENCY_BACKUP);
            } else if (center_cm >= (SAFE_FRONT_DISTANCE_CM + CLEAR_HYSTERESIS_CM)) {
                consecutive_turns = 0;
                transitionTo(NAV_CRUISE_FORWARD);
            } else {
                transitionTo(NAV_DECIDE_TURN);
            }
            break;
        }

        case NAV_EMERGENCY_BACKUP: {
            if (backup_phase == 0) {
                if (elapsed_ms >= 100UL) {
                    backup_phase = 1;
                    state_enter_ms = now_ms;
                    issueVelocity(-NAV_REVERSE_PWM, 0, 0, true);
                }
            } else {
                if (elapsed_ms < NAV_EMERGENCY_BACKUP_MS) {
                    issueVelocity(-NAV_REVERSE_PWM, 0, 0, true);
                } else {
                    transitionTo(NAV_DECIDE_TURN);
                }
            }
            break;
        }

        case NAV_DEADEND_ESCAPE: {
            if (backup_phase == 0) {
                if (elapsed_ms >= 120UL) {
                    backup_phase = 1;
                    state_enter_ms = now_ms;
                    issueVelocity(-NAV_REVERSE_PWM, 0, 0, true);
                }
            } else if (backup_phase == 1) {
                if (elapsed_ms < NAV_DEADEND_BACKUP_MS) {
                    issueVelocity(-NAV_REVERSE_PWM, 0, 0, true);
                } else {
                    sendStopCmd();
                    backup_phase = 2;
                    state_enter_ms = now_ms;
                }
            } else {
                if (elapsed_ms >= NAV_SETTLE_PAUSE_MS) {
                    UltrasonicArrayData fresh = scanFreshUltrasonicSensors(2);
                    PerceptionInput fresh_in = input;
                    fresh_in.us = fresh;
                    fusePerception(fresh_in, left_cm, center_cm, right_cm);

                    int8_t dir = (left_cm >= right_cm) ? 1 : -1;
                    last_turn_dir     = dir;
                    last_turn_ms      = millis();
                    consecutive_turns = 0;

                    float delta_deg = dir * NAV_TURN_UTURN_DEG;
                    transitionTo(NAV_ROTATING);
                    last_cmd_rot_deg = delta_deg;
                    sendRotateCmd(delta_deg, NAV_ROTATE_PWM);
                    last_cmd_sent_ms = millis();
                }
            }
            break;
        }
    }

    NavDebugSnapshot snap;
    snap.state             = nav_state;
    snap.eff_left_cm       = left_cm;
    snap.eff_center_cm     = center_cm;
    snap.eff_right_cm      = right_cm;
    snap.cmd_vx            = last_cmd_vx;
    snap.cmd_vy            = last_cmd_vy;
    snap.cmd_omega         = last_cmd_omega;
    snap.cmd_rot_deg       = last_cmd_rot_deg;
    snap.consecutive_turns = consecutive_turns;
    snap.state_changed     = (nav_state != prev_reported);
    prev_reported          = nav_state;
    return snap;
}

const char* navStateToString(NavState state) {
    switch (state) {
        case NAV_PAUSED:            return "PAUSED";
        case NAV_WAIT_DRIVER:       return "WAIT_DRIVER";
        case NAV_CRUISE_FORWARD:    return "CRUISE";
        case NAV_SIDE_STRAFE_NUDGE: return "STRAFE_NUDGE";
        case NAV_DECIDE_TURN:       return "DECIDE_TURN";
        case NAV_ROTATING:          return "ROTATING";
        case NAV_EMERGENCY_BACKUP:  return "EMERG_BACKUP";
        case NAV_DEADEND_ESCAPE:    return "DEADEND_ESC";
        default:                    return "UNKNOWN";
    }
}
