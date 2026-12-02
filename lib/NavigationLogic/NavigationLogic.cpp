#include "NavigationLogic.h"
#include "ArduinoLink.h"
#include <math.h>
#include <string.h>

// ============================================================================
// INTERNAL NAVIGATION STATE (ALL STATIC, ZERO DYNAMIC ALLOCATION)
// ============================================================================
static NavState      nav_state           = NAV_WAIT_DRIVER;
static NavState      prev_reported       = NAV_PAUSED;
static bool          lidar_fusion_on     = true;
static unsigned long state_enter_ms      = 0;
static unsigned long last_cmd_sent_ms    = 0;
static unsigned long last_turn_ms        = 0;

static int8_t        strafe_dir          = 0;    // +1 = right (+vy), -1 = left (-vy)
static int8_t        last_turn_dir       = 1;    // +1 = CCW left, -1 = CW right
static int8_t        last_steer_dir      = 0;    // +1 = right (+deg), -1 = left (-deg)
static uint8_t       consecutive_turns   = 0;
static uint8_t       consecutive_backups = 0;
static uint8_t       backup_phase        = 0;

static int           last_cmd_vx         = 0;
static int           last_cmd_vy         = 0;
static int           last_cmd_omega      = 0;
static float         last_cmd_rot_deg    = 0.0f;

// Static polar working buffers (72 sectors x 5 deg = 360 deg, origin = LiDAR center)
static float         fused_mm[LIDAR_NUM_SECTORS];
static float         inflated_mm[LIDAR_NUM_SECTORS];
static portMUX_TYPE  nav_sector_mux      = portMUX_INITIALIZER_UNLOCKED;
static float         diag_fused_mm[LIDAR_NUM_SECTORS];

static constexpr unsigned long STRAFE_MIN_HOLD_MS     = 180UL;
static constexpr unsigned long STRAFE_MAX_DURATION_MS = 1400UL;
static constexpr unsigned long CRUISE_CLEAR_RESET_MS  = 1200UL;
static constexpr unsigned long ROTATE_IDLE_GRACE_MS   = 450UL;

// ============================================================================
// HELPER FUNCTIONS
// ============================================================================

static void transitionTo(NavState next_state) {
    nav_state        = next_state;
    state_enter_ms   = millis();
    backup_phase     = 0;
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

static float minSectorRangeMm(const float sectors[LIDAR_NUM_SECTORS],
                              float deg_min, float deg_max) {
    float best = LIDAR_MAX_AVOID_MM;
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        float deg = lidarSectorToAngleDeg(i);
        if (deg >= deg_min && deg <= deg_max) {
            if (sectors[i] < best) {
                best = sectors[i];
            }
        }
    }
    return best;
}

static float minRearRangeMm(const float sectors[LIDAR_NUM_SECTORS]) {
    float best = LIDAR_MAX_AVOID_MM;
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        float deg = lidarSectorToAngleDeg(i);
        if (fabsf(deg) >= 145.0f) {
            if (sectors[i] < best) {
                best = sectors[i];
            }
        }
    }
    return best;
}

// Asymmetric Rectangular Swept Footprint (Collision Box) ahead of LiDAR center:
// Checks ALL forward sectors [-85, +85] deg in Cartesian coordinates (x=+Right, y=+Forward)
// so thin chair legs at 30-55 deg that would clip the front-left (-120mm) or front-right (+90mm)
// Mecanum wheel corners are guaranteed to trigger stop/avoidance in time.
static float computeRectangularFrontBoxMinYMm(const float sectors[LIDAR_NUM_SECTORS]) {
    float min_y = LIDAR_MAX_AVOID_MM;
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        float deg = lidarSectorToAngleDeg(i);
        if (deg < -85.0f || deg > 85.0f) {
            continue;
        }
        float d = sectors[i];
        if (d >= LIDAR_MAX_AVOID_MM) {
            continue;
        }
        float rad = deg * DEG_TO_RAD;
        float x   = d * sinf(rad);  // +Right, -Left relative to LiDAR center
        float y   = d * cosf(rad);  // +Forward relative to LiDAR center

        if (y > 0.0f && x >= -COLLISION_BOX_LEFT_MM && x <= COLLISION_BOX_RIGHT_MM) {
            if (y < min_y) {
                min_y = y;
            }
        }
    }
    return min_y;
}

static void fuseConeMin(float sectors[LIDAR_NUM_SECTORS],
                        float deg_min, float deg_max, float dist_mm) {
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        float deg = lidarSectorToAngleDeg(i);
        if (deg >= deg_min && deg <= deg_max) {
            if (dist_mm < sectors[i]) {
                sectors[i] = dist_mm;
            }
        }
    }
}

static int computeInflateSectors(float dist_mm, float extent_mm) {
    float ratio = extent_mm / fmaxf(dist_mm, extent_mm);
    if (ratio > 1.0f) ratio = 1.0f;
    float enlarge_deg = asinf(ratio) * RAD_TO_DEG;
    int k = static_cast<int>(ceilf(enlarge_deg / LIDAR_SECTOR_WIDTH_DEG));
    if (k < 1) k = 1;
    if (k > VFH_MAX_INFLATE_SECTORS) k = VFH_MAX_INFLATE_SECTORS;
    return k;
}

// ============================================================================
// TIER 2 & 3A: ASYMMETRIC OBSTACLE INFLATION + CONSERVATIVE MINIMUM FUSION
// ============================================================================
static void buildFusedAndInflatedHistogram(const PerceptionInput& input,
                                           bool& lidar_active_out,
                                           float& lidar_front_mm_out) {
    lidar_active_out   = lidar_fusion_on && input.lidar.is_valid;
    lidar_front_mm_out = LIDAR_MAX_AVOID_MM;

    // Step 1: Load LiDAR 72-sector polar scan (origin = LiDAR center)
    float lidar_base[LIDAR_NUM_SECTORS];
    if (lidar_active_out) {
        memcpy(lidar_base, input.lidar.sector_mm, sizeof(lidar_base));
        lidar_front_mm_out = minSectorRangeMm(lidar_base, -20.0f, 20.0f);
    } else {
        for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
            lidar_base[i] = LIDAR_MAX_AVOID_MM;
        }
    }

    // Step 2: Asymmetric LiDAR obstacle inflation:
    //   - Passing to the RIGHT (+off) of an obstacle puts our wider LEFT flank (120+45=165 mm)
    //     next to the obstacle -> inflate +off by INFLATE_LEFT_EXTENT_MM.
    //   - Passing to the LEFT  (-off) of an obstacle puts our narrower RIGHT flank (90+45=135 mm)
    //     next to the obstacle -> inflate -off by INFLATE_RIGHT_EXTENT_MM.
    memcpy(inflated_mm, lidar_base, sizeof(inflated_mm));
    if (lidar_active_out) {
        for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
            float d = lidar_base[i];
            if (d >= D_AVOID_MM) {
                continue;
            }
            int k_pos = computeInflateSectors(d, INFLATE_LEFT_EXTENT_MM);
            int k_neg = computeInflateSectors(d, INFLATE_RIGHT_EXTENT_MM);

            for (int off = -k_neg; off <= k_pos; off++) {
                int n = (i + off + LIDAR_NUM_SECTORS) % LIDAR_NUM_SECTORS;
                if (d < inflated_mm[n]) {
                    inflated_mm[n] = d;
                }
            }
        }
    }

    // Step 3: Build un-inflated fused_mm[] and fuse 3 fresh HC-SR04 sensors (2.5 cm height)
    // shifted from front-mount coordinates into the unified LiDAR-center frame!
    memcpy(fused_mm, lidar_base, sizeof(fused_mm));

    // Center HC-SR04 (0 deg, mounted +160 mm ahead of LiDAR center)
    if (input.us.fresh[US_CENTER_IDX]) {
        float d_bumper = input.us.dist_mm[US_CENTER_IDX];
        if (d_bumper >= US_FUSION_MIN_MM && d_bumper <= US_FUSION_MAX_MM) {
            float d_lidar_frame = d_bumper + US_CENTER_MOUNT_OFFSET_MM;
            fuseConeMin(fused_mm, US_CENTER_CONE_MIN_DEG, US_CENTER_CONE_MAX_DEG, d_lidar_frame);
            // Asymmetric frontal inflation for low obstacles detected only by center US
            fuseConeMin(inflated_mm, US_CENTER_CONE_MIN_DEG - 5.0f, US_CENTER_CONE_MAX_DEG + 10.0f, d_lidar_frame);
        }
    }

    // Left HC-SR04 (-60 deg, mounted ~110 mm radially from LiDAR center)
    if (input.us.fresh[US_LEFT_IDX]) {
        float d_mount = input.us.dist_mm[US_LEFT_IDX];
        if (d_mount >= US_FUSION_MIN_MM && d_mount <= US_FUSION_MAX_MM) {
            float d_lidar_frame = d_mount + US_SIDE_MOUNT_OFFSET_MM;
            fuseConeMin(fused_mm, US_LEFT_CONE_MIN_DEG, US_LEFT_CONE_MAX_DEG, d_lidar_frame);
            fuseConeMin(inflated_mm, -75.0f, -45.0f, d_lidar_frame);
        }
    }

    // Right HC-SR04 (+60 deg, mounted ~110 mm radially from LiDAR center)
    if (input.us.fresh[US_RIGHT_IDX]) {
        float d_mount = input.us.dist_mm[US_RIGHT_IDX];
        if (d_mount >= US_FUSION_MIN_MM && d_mount <= US_FUSION_MAX_MM) {
            float d_lidar_frame = d_mount + US_SIDE_MOUNT_OFFSET_MM;
            fuseConeMin(fused_mm, US_RIGHT_CONE_MIN_DEG, US_RIGHT_CONE_MAX_DEG, d_lidar_frame);
            fuseConeMin(inflated_mm, 45.0f, 75.0f, d_lidar_frame);
        }
    }

    // Publish copy for optional telemetry radar printout
    portENTER_CRITICAL(&nav_sector_mux);
    memcpy(diag_fused_mm, fused_mm, sizeof(diag_fused_mm));
    portEXIT_CRITICAL(&nav_sector_mux);
}

// ============================================================================
// TIER 3B: VFH-LITE GAP FINDER (FORWARD 240 DEG ARC & FULL 360 DEG ESCAPE)
// ============================================================================

struct GapResult {
    bool  found;
    float target_deg;
    int   width_sectors;
};

static GapResult findBestForwardGap(float clearance_threshold_mm) {
    GapResult best = {false, 0.0f, 0};
    float best_cost = 1e9f;

    int sec_min = lidarAngleToSector(-VFH_FORWARD_FOV_HALF_DEG);
    int sec_max = lidarAngleToSector(VFH_FORWARD_FOV_HALF_DEG);
    if (sec_min < 0) sec_min = 0;
    if (sec_max >= LIDAR_NUM_SECTORS) sec_max = LIDAR_NUM_SECTORS - 1;

    int i = sec_min;
    while (i <= sec_max) {
        if (inflated_mm[i] < clearance_threshold_mm) {
            i++;
            continue;
        }

        int g_start = i;
        while (i <= sec_max && inflated_mm[i] >= clearance_threshold_mm) {
            i++;
        }
        int g_end   = i - 1;
        int g_width = g_end - g_start + 1;

        if (g_width < VFH_MIN_GAP_SECTORS) {
            continue;
        }

        float start_deg = lidarSectorToAngleDeg(g_start);
        float end_deg   = lidarSectorToAngleDeg(g_end);
        float cand_deg  = 0.5f * (start_deg + end_deg);

        // Classic VFH+ wide-valley clamping: hug 0 deg safely inside wide valleys
        if ((end_deg - start_deg) > (2.0f * VFH_VALLEY_EDGE_MARGIN_DEG)) {
            float lo = start_deg + VFH_VALLEY_EDGE_MARGIN_DEG;
            float hi = end_deg   - VFH_VALLEY_EDGE_MARGIN_DEG;
            if (0.0f < lo)      cand_deg = lo;
            else if (0.0f > hi) cand_deg = hi;
            else                cand_deg = 0.0f;
        }

        // Cost = angular deviation from straight ahead (0 deg), with mild hysteresis
        float cost = fabsf(cand_deg);
        if ((last_steer_dir > 0 && cand_deg > 0.0f) ||
            (last_steer_dir < 0 && cand_deg < 0.0f)) {
            cost -= 6.0f;
        }

        if (cost < best_cost) {
            best_cost          = cost;
            best.found         = true;
            best.target_deg    = cand_deg;
            best.width_sectors = g_width;
        }
    }

    return best;
}

// Search full 360-degree ring (handles wrap-around across -180/+180 deg) when
// stopped in danger zone to choose the cleanest IMU rotation heading.
static GapResult findBest360Gap(float clearance_threshold_mm) {
    GapResult best = {false, 0.0f, 0};
    float best_score = -1e9f;

    int start_offset = -1;
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        if (inflated_mm[i] < clearance_threshold_mm) {
            start_offset = i;
            break;
        }
    }
    if (start_offset < 0) {
        best.found         = true;
        best.target_deg    = 0.0f;
        best.width_sectors = LIDAR_NUM_SECTORS;
        return best;
    }

    int k = 0;
    while (k < LIDAR_NUM_SECTORS) {
        int idx = (start_offset + k) % LIDAR_NUM_SECTORS;
        if (inflated_mm[idx] < clearance_threshold_mm) {
            k++;
            continue;
        }

        int run_start = k;
        while (k < LIDAR_NUM_SECTORS &&
               inflated_mm[(start_offset + k) % LIDAR_NUM_SECTORS] >= clearance_threshold_mm) {
            k++;
        }
        int run_len = k - run_start;
        if (run_len < VFH_MIN_GAP_SECTORS) {
            continue;
        }

        int mid_k   = run_start + (run_len / 2);
        int mid_idx = (start_offset + mid_k) % LIDAR_NUM_SECTORS;
        float mid_deg = lidarSectorToAngleDeg(mid_idx);

        float width_deg = static_cast<float>(run_len) * LIDAR_SECTOR_WIDTH_DEG;
        float score     = width_deg * 1.4f - fabsf(mid_deg) * 0.8f;

        unsigned long now_ms = millis();
        if (now_ms - last_turn_ms <= NAV_TURN_MEMORY_MS) {
            if ((last_turn_dir > 0 && mid_deg < 0.0f) ||
                (last_turn_dir < 0 && mid_deg > 0.0f)) {
                score += 20.0f;
            }
        }

        if (score > best_score) {
            best_score         = score;
            best.found         = true;
            best.target_deg    = mid_deg;
            best.width_sectors = run_len;
        }
    }

    return best;
}

static int computeCruiseSpeedMm(float front_mm) {
    if (front_mm >= D_AVOID_MM) {
        return NAV_CRUISE_PWM;
    }
    if (front_mm <= D_STOP_MM) {
        return NAV_SLOW_PWM;
    }
    float ratio = (front_mm - D_STOP_MM) / (D_AVOID_MM - D_STOP_MM);
    int pwm = NAV_SLOW_PWM + static_cast<int>(ratio * (NAV_CRUISE_PWM - NAV_SLOW_PWM) + 0.5f);
    return constrain(pwm, NAV_SLOW_PWM, NAV_CRUISE_PWM);
}

// Compute smooth continuous AvoidanceCmd in the avoidance zone
static AvoidanceCmd computeVfhAvoidanceCmd(float front_mm, float left_mm, float right_mm) {
    AvoidanceCmd cmd = {0.0f, 0.0f, 0.0f, AVOID_CLEAR, 0.0f, true, true};

    if (front_mm < D_EMERGENCY_MM) {
        cmd.state     = AVOID_EMERGENCY;
        cmd.gap_found = false;
        return cmd;
    }

    if (front_mm < D_STOP_MM) {
        cmd.state     = AVOID_DANGER_STOP;
        cmd.gap_found = false;
        return cmd;
    }

    // Check if forward rectangular path & center inflated sector are completely clear
    bool center_clear = (front_mm >= D_AVOID_MM) &&
                        (inflated_mm[LIDAR_CENTER_SECTOR_IDX] >= D_AVOID_MM);
    if (center_clear) {
        cmd.state        = AVOID_CLEAR;
        cmd.vx           = static_cast<float>(NAV_CRUISE_PWM);
        cmd.vy           = 0.0f;
        cmd.wz           = 0.0f;
        cmd.target_deg   = 0.0f;
        cmd.hold_heading = true;
        return cmd;
    }

    // In avoidance zone [D_STOP_MM, D_AVOID_MM]: run VFH-lite gap finder
    GapResult gap = findBestForwardGap(D_AVOID_MM);
    if (!gap.found) {
        // Narrow corridor fallback: relax threshold above D_STOP_MM
        gap = findBestForwardGap(D_STOP_MM + 120.0f);
    }

    if (!gap.found || fabsf(gap.target_deg) > VFH_ROTATE_INPLACE_DEG) {
        cmd.state      = AVOID_DANGER_STOP;
        cmd.gap_found  = gap.found;
        cmd.target_deg = gap.target_deg;
        return cmd;
    }

    cmd.state      = AVOID_STEERING;
    cmd.gap_found  = true;
    cmd.target_deg = gap.target_deg;

    if (gap.target_deg > VFH_STRAIGHT_DEADBAND_DEG) {
        last_steer_dir = 1;
    } else if (gap.target_deg < -VFH_STRAIGHT_DEADBAND_DEG) {
        last_steer_dir = -1;
    }

    float abs_deg = fabsf(gap.target_deg);
    int base_vx   = computeCruiseSpeedMm(front_mm);

    if (abs_deg <= VFH_STRAIGHT_DEADBAND_DEG) {
        cmd.vx           = static_cast<float>(base_vx);
        cmd.vy           = 0.0f;
        cmd.wz           = 0.0f;
        cmd.hold_heading = true;
        return cmd;
    }

    // Continuous Mecanum steering + lateral strafe toward free gap center:
    //   gap.target_deg > 0 (Right) -> vy > 0 (strafe right), wz < 0 (rotate CW right)
    //   gap.target_deg < 0 (Left)  -> vy < 0 (strafe left),  wz > 0 (rotate CCW left)
    float rad = gap.target_deg * DEG_TO_RAD;
    float vx_scaled = static_cast<float>(base_vx) * fmaxf(0.40f, cosf(rad));
    // Slow down more decisively when an obstacle is within ~40 cm of the front bumper
    if (front_mm < (LIDAR_TO_FRONT_MM + 400.0f)) {
        vx_scaled *= 0.80f;
    }
    cmd.vx = fmaxf(static_cast<float>(NAV_SLOW_PWM) * 0.72f, vx_scaled);

    // Guard lateral strafe against asymmetric side clearances
    float desired_vy = sinf(rad) * static_cast<float>(VFH_STRAFE_MAX_PWM);
    if (desired_vy > 0.0f && right_mm < D_SIDE_RIGHT_SAFE_MM) {
        desired_vy = 0.0f;
    } else if (desired_vy < 0.0f && left_mm < D_SIDE_LEFT_SAFE_MM) {
        desired_vy = 0.0f;
    }
    cmd.vy = constrain(desired_vy, -static_cast<float>(VFH_STRAFE_MAX_PWM),
                                    static_cast<float>(VFH_STRAFE_MAX_PWM));

    float raw_wz = -gap.target_deg * VFH_STEER_OMEGA_KP;
    if (abs_deg > 9.0f) {
        float mag = constrain(fabsf(raw_wz),
                              static_cast<float>(VFH_STEER_MIN_OMEGA_PWM),
                              static_cast<float>(VFH_STEER_MAX_OMEGA_PWM));
        cmd.wz = (raw_wz >= 0.0f) ? mag : -mag;
    } else {
        cmd.wz = 0.0f;
    }
    cmd.hold_heading = (fabsf(cmd.wz) < 1.0f);
    return cmd;
}

// ============================================================================
// PUBLIC API
// ============================================================================

void initNavigation() {
    nav_state           = NAV_WAIT_DRIVER;
    prev_reported       = NAV_PAUSED;
    lidar_fusion_on     = true;
    state_enter_ms      = millis();
    last_cmd_sent_ms    = 0;
    last_turn_ms        = 0;
    strafe_dir          = 0;
    last_turn_dir       = 1;
    last_steer_dir      = 0;
    consecutive_turns   = 0;
    consecutive_backups = 0;
    backup_phase        = 0;
    last_cmd_vx         = 0;
    last_cmd_vy         = 0;
    last_cmd_omega      = 0;
    last_cmd_rot_deg    = 0.0f;

    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        fused_mm[i]      = LIDAR_MAX_AVOID_MM;
        inflated_mm[i]   = LIDAR_MAX_AVOID_MM;
        diag_fused_mm[i] = LIDAR_MAX_AVOID_MM;
    }
}

void setNavigationPaused(bool paused) {
    if (paused) {
        transitionTo(NAV_PAUSED);
    } else if (nav_state == NAV_PAUSED) {
        resetUltrasonicFilter();
        consecutive_turns   = 0;
        consecutive_backups = 0;
        transitionTo(NAV_CRUISE_FORWARD);
    }
}

bool isNavigationPaused() {
    return (nav_state == NAV_PAUSED);
}

void setLidarFusionEnabled(bool enabled) {
    lidar_fusion_on = enabled;
}

bool isLidarFusionEnabled() {
    return lidar_fusion_on;
}

void getLastFusedSectorsMm(float out_mm[LIDAR_NUM_SECTORS]) {
    portENTER_CRITICAL(&nav_sector_mux);
    memcpy(out_mm, diag_fused_mm, sizeof(diag_fused_mm));
    portEXIT_CRITICAL(&nav_sector_mux);
}

NavDebugSnapshot updateNavigation(const PerceptionInput& input) {
    bool  lidar_used     = false;
    float lidar_front_mm = LIDAR_MAX_AVOID_MM;
    buildFusedAndInflatedHistogram(input, lidar_used, lidar_front_mm);

    // Combine narrow frontal cone [-25, +25] deg with full asymmetric rectangular
    // swept collision box [-160mm left, +130mm right] across [-85, +85] deg!
    float front_cone_mm = minSectorRangeMm(fused_mm, -25.0f, 25.0f);
    float box_front_mm  = computeRectangularFrontBoxMinYMm(fused_mm);
    float front_mm      = fminf(front_cone_mm, box_front_mm);

    float left_mm       = minSectorRangeMm(fused_mm, -95.0f, -25.0f);
    float right_mm      = minSectorRangeMm(fused_mm,  25.0f,  95.0f);
    float rear_mm       = minRearRangeMm(fused_mm);

    // Body-edge clearances (useful for symmetric comparisons & intuitive telemetry)
    float left_edge_mm  = fmaxf(0.0f, left_mm  - LIDAR_TO_LEFT_MM);
    float right_edge_mm = fmaxf(0.0f, right_mm - LIDAR_TO_RIGHT_MM);
    float front_edge_mm = fmaxf(0.0f, front_mm - LIDAR_TO_FRONT_MM);
    float rear_edge_mm  = fmaxf(0.0f, rear_mm  - LIDAR_TO_REAR_MM);

    bool us_emerg = input.us.emergency_close;

    AvoidanceCmd cmd = computeVfhAvoidanceCmd(front_mm, left_mm, right_mm);
    if (us_emerg) {
        cmd.state = AVOID_EMERGENCY;
    }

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
            if (now_ms - last_cmd_sent_ms >= 250UL) {
                sendHeartbeatCmd();
                last_cmd_sent_ms = now_ms;
            }
            if (drv.driver_ready || elapsed_ms >= NAV_DRIVER_WAIT_TIMEOUT_MS) {
                sendZeroYawCmd();
                resetUltrasonicFilter();
                transitionTo(NAV_CRUISE_FORWARD);
            }
            break;

        case NAV_CRUISE_FORWARD:
        case NAV_AVOID_SMOOTH: {
            bool front_emerg = us_emerg || (front_mm < D_EMERGENCY_MM);
            bool left_crit   = (left_mm  < D_SIDE_LEFT_CRIT_MM);
            bool right_crit  = (right_mm < D_SIDE_RIGHT_CRIT_MM);
            bool left_close  = (left_mm  < D_SIDE_LEFT_SAFE_MM);
            bool right_close = (right_mm < D_SIDE_RIGHT_SAFE_MM);

            if (front_emerg || (left_crit && right_crit)) {
                transitionTo(NAV_EMERGENCY_BACKUP);
                break;
            }

            if (cmd.state == AVOID_DANGER_STOP || front_mm < D_STOP_MM) {
                transitionTo(NAV_DECIDE_TURN);
                break;
            }

            // Smooth VFH-lite avoidance when obstacle is in [D_STOP_MM, D_AVOID_MM]
            if (cmd.state == AVOID_STEERING) {
                if (nav_state != NAV_AVOID_SMOOTH) {
                    nav_state      = NAV_AVOID_SMOOTH;
                    state_enter_ms = now_ms;
                }
                issueVelocity(
                    static_cast<int>(lroundf(cmd.vx)),
                    static_cast<int>(lroundf(cmd.vy)),
                    static_cast<int>(lroundf(cmd.wz)),
                    cmd.hold_heading
                );
                break;
            }

            // Forward clear: check asymmetric side walls for gentle Mecanum strafe nudge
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

            // Both sides close in narrow corridor -> center by true body-edge clearance
            if (left_close && right_close) {
                float diff_cm = (right_edge_mm - left_edge_mm) * 0.1f;
                int vy_center = 0;
                if (fabsf(diff_cm) > 3.0f) {
                    vy_center = constrain(static_cast<int>(diff_cm * 3.0f), -48, 48);
                }
                issueVelocity(NAV_SLOW_PWM, vy_center, 0, true);
                break;
            }

            if (nav_state != NAV_CRUISE_FORWARD) {
                nav_state      = NAV_CRUISE_FORWARD;
                state_enter_ms = now_ms;
            }
            issueVelocity(NAV_CRUISE_PWM, 0, 0, true);

            if (elapsed_ms >= CRUISE_CLEAR_RESET_MS) {
                consecutive_turns   = 0;
                consecutive_backups = 0;
                last_steer_dir      = 0;
            }
            break;
        }

        case NAV_SIDE_STRAFE_NUDGE: {
            if (us_emerg || front_mm < D_EMERGENCY_MM) {
                transitionTo(NAV_EMERGENCY_BACKUP);
                break;
            }
            if (front_mm < D_STOP_MM) {
                transitionTo(NAV_DECIDE_TURN);
                break;
            }

            float escaping_edge_mm = (strafe_dir > 0) ? left_edge_mm  : right_edge_mm;
            float target_edge_mm   = (strafe_dir > 0) ? right_edge_mm : left_edge_mm;

            if (target_edge_mm < SIDE_BODY_CRITICAL_MM) {
                transitionTo(NAV_CRUISE_FORWARD);
                break;
            }

            if (elapsed_ms >= STRAFE_MIN_HOLD_MS &&
                escaping_edge_mm >= (SIDE_BODY_SAFE_MM + CLEAR_HYSTERESIS_MM)) {
                transitionTo(NAV_CRUISE_FORWARD);
                break;
            }

            if (elapsed_ms >= STRAFE_MAX_DURATION_MS) {
                transitionTo(NAV_DECIDE_TURN);
                break;
            }

            if (escaping_edge_mm < SIDE_BODY_CRITICAL_MM) {
                issueVelocity(0, strafe_dir * NAV_STRAFE_PWM, 0, true);
            } else {
                int diag_vy = static_cast<int>(strafe_dir * NAV_STRAFE_PWM * 0.85f);
                issueVelocity(NAV_SLOW_PWM, diag_vy, 0, true);
            }
            break;
        }

        case NAV_DECIDE_TURN: {
            if (elapsed_ms < NAV_SETTLE_PAUSE_MS) {
                break;
            }

            if (!us_emerg && front_mm >= (D_STOP_MM + CLEAR_HYSTERESIS_MM) &&
                cmd.state != AVOID_DANGER_STOP) {
                consecutive_turns = 0;
                transitionTo(NAV_CRUISE_FORWARD);
                break;
            }

            if ((us_emerg || front_mm < D_EMERGENCY_MM) && consecutive_backups < 2) {
                consecutive_backups++;
                transitionTo(NAV_EMERGENCY_BACKUP);
                break;
            }
            consecutive_backups = 0;

            GapResult gap360 = findBest360Gap(D_STOP_MM + 140.0f);

            bool boxed_in = !gap360.found ||
                            ((left_mm < D_SIDE_LEFT_SAFE_MM) && (right_mm < D_SIDE_RIGHT_SAFE_MM) &&
                             fabsf(gap360.target_deg) > 135.0f);

            if (boxed_in || (consecutive_turns >= NAV_MAX_CONSECUTIVE_TURNS)) {
                transitionTo(NAV_DEADEND_ESCAPE);
                break;
            }

            float turn_deg = 0.0f;
            if (lidar_used && gap360.found && fabsf(gap360.target_deg) >= 25.0f) {
                turn_deg = -gap360.target_deg;
                if (fabsf(turn_deg) < 35.0f) {
                    turn_deg = (turn_deg >= 0.0f) ? 35.0f : -35.0f;
                }
                turn_deg = constrain(turn_deg, -170.0f, 170.0f);
            } else {
                int8_t dir = (left_edge_mm >= right_edge_mm) ? 1 : -1;
                if ((now_ms - last_turn_ms <= NAV_TURN_MEMORY_MS) &&
                    (fabsf(left_edge_mm - right_edge_mm) < 100.0f)) {
                    dir = last_turn_dir;
                }
                float open_mm = (dir > 0) ? left_edge_mm : right_edge_mm;
                float mag = (open_mm >= 450.0f && front_edge_mm >= 140.0f)
                                ? NAV_TURN_SMALL_DEG
                                : NAV_TURN_MEDIUM_DEG;
                turn_deg = static_cast<float>(dir) * mag;
            }

            last_turn_dir = (turn_deg >= 0.0f) ? 1 : -1;
            last_turn_ms  = now_ms;
            consecutive_turns++;

            transitionTo(NAV_ROTATING);
            last_cmd_rot_deg = turn_deg;
            sendRotateCmd(turn_deg, NAV_ROTATE_PWM);
            last_cmd_sent_ms = now_ms;
            break;
        }

        case NAV_ROTATING: {
            bool done = consumeRotateDone();

            if (!done && drv.link_alive &&
                elapsed_ms >= ROTATE_IDLE_GRACE_MS &&
                drv.driver_mode == DRIVER_MODE_IDLE) {
                done = true;
            }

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

            resetUltrasonicFilter();
            transitionTo(NAV_DECIDE_TURN);
            break;
        }

        case NAV_EMERGENCY_BACKUP: {
            if (backup_phase == 0) {
                if (elapsed_ms >= 100UL) {
                    if (lidar_used && rear_mm < D_REAR_SAFE_MM) {
                        transitionTo(NAV_DECIDE_TURN);
                        break;
                    }
                    backup_phase   = 1;
                    state_enter_ms = now_ms;
                    issueVelocity(-NAV_REVERSE_PWM, 0, 0, true);
                }
            } else {
                if ((lidar_used && rear_mm < D_REAR_SAFE_MM) ||
                    (elapsed_ms >= NAV_EMERGENCY_BACKUP_MS)) {
                    transitionTo(NAV_DECIDE_TURN);
                } else {
                    issueVelocity(-NAV_REVERSE_PWM, 0, 0, true);
                }
            }
            break;
        }

        case NAV_DEADEND_ESCAPE: {
            if (backup_phase == 0) {
                if (elapsed_ms >= 120UL) {
                    if (lidar_used && rear_mm < D_REAR_SAFE_MM) {
                        backup_phase   = 2;
                        state_enter_ms = now_ms;
                    } else {
                        backup_phase   = 1;
                        state_enter_ms = now_ms;
                        issueVelocity(-NAV_REVERSE_PWM, 0, 0, true);
                    }
                }
            } else if (backup_phase == 1) {
                if ((lidar_used && rear_mm < D_REAR_SAFE_MM) ||
                    (elapsed_ms >= NAV_DEADEND_BACKUP_MS)) {
                    sendStopCmd();
                    backup_phase   = 2;
                    state_enter_ms = now_ms;
                } else {
                    issueVelocity(-NAV_REVERSE_PWM, 0, 0, true);
                }
            } else {
                if (elapsed_ms >= NAV_SETTLE_PAUSE_MS) {
                    GapResult gap360 = findBest360Gap(D_STOP_MM + 120.0f);
                    float turn_deg;
                    if (lidar_used && gap360.found && fabsf(gap360.target_deg) >= 60.0f) {
                        turn_deg = -gap360.target_deg;
                    } else {
                        int8_t dir = (left_edge_mm >= right_edge_mm) ? 1 : -1;
                        turn_deg   = static_cast<float>(dir) * NAV_TURN_UTURN_DEG;
                    }

                    last_turn_dir     = (turn_deg >= 0.0f) ? 1 : -1;
                    last_turn_ms      = now_ms;
                    consecutive_turns = 0;

                    transitionTo(NAV_ROTATING);
                    last_cmd_rot_deg = turn_deg;
                    sendRotateCmd(turn_deg, NAV_ROTATE_PWM);
                    last_cmd_sent_ms = now_ms;
                }
            }
            break;
        }
    }

    // Report true clearance from each chassis edge (cm) for intuitive bench/floor reading
    NavDebugSnapshot snap;
    snap.state             = nav_state;
    snap.avoid_state       = cmd.state;
    snap.eff_left_cm       = left_edge_mm  * 0.1f;
    snap.eff_center_cm     = front_edge_mm * 0.1f;
    snap.eff_right_cm      = right_edge_mm * 0.1f;
    snap.eff_rear_cm       = rear_edge_mm  * 0.1f;
    snap.us_left_cm        = input.us.left_cm;
    snap.us_center_cm      = input.us.center_cm;
    snap.us_right_cm       = input.us.right_cm;
    snap.lidar_front_cm    = fmaxf(0.0f, lidar_front_mm - LIDAR_TO_FRONT_MM) * 0.1f;
    snap.target_gap_deg    = cmd.target_deg;
    snap.cmd_vx            = last_cmd_vx;
    snap.cmd_vy            = last_cmd_vy;
    snap.cmd_omega         = last_cmd_omega;
    snap.cmd_rot_deg       = last_cmd_rot_deg;
    snap.consecutive_turns = consecutive_turns;
    snap.lidar_used        = lidar_used;
    snap.us_emergency      = us_emerg;
    snap.state_changed     = (nav_state != prev_reported);
    prev_reported          = nav_state;
    return snap;
}

const char* navStateToString(NavState state) {
    switch (state) {
        case NAV_PAUSED:            return "PAUSED";
        case NAV_WAIT_DRIVER:       return "WAIT_DRV";
        case NAV_CRUISE_FORWARD:    return "CRUISE";
        case NAV_AVOID_SMOOTH:      return "VFH_AVOID";
        case NAV_SIDE_STRAFE_NUDGE: return "STRAFE";
        case NAV_DECIDE_TURN:       return "DECIDE";
        case NAV_ROTATING:          return "ROTATING";
        case NAV_EMERGENCY_BACKUP:  return "EMERG_BKP";
        case NAV_DEADEND_ESCAPE:    return "DEADEND";
        default:                    return "UNKNOWN";
    }
}
