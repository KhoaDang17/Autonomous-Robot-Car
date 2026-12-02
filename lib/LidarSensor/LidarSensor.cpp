#include "LidarSensor.h"
#include <math.h>
#include <string.h>

// ============================================================================
// SLAMTEC RPLIDAR C1 PROTOCOL CONSTANTS (Protocol Rev 2.8 / Datasheet Rev 1.2)
// ============================================================================
static constexpr uint8_t CMD_SYNC_BYTE      = 0xA5;
static constexpr uint8_t CMD_STOP           = 0x25;
static constexpr uint8_t CMD_RESET          = 0x40;
static constexpr uint8_t CMD_SCAN           = 0x20;
static constexpr uint8_t CMD_GET_HEALTH     = 0x52;

static constexpr uint8_t HEALTH_DESC[7]     = {0xA5, 0x5A, 0x03, 0x00, 0x00, 0x00, 0x06};
static constexpr uint8_t SCAN_DESC[7]       = {0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81};

static constexpr unsigned long SPINUP_FIRST_PKT_TIMEOUT_MS = 3500UL;
static constexpr unsigned long RETRY_BACKOFF_MS            = 500UL;
static constexpr size_t        UART_READ_CHUNK_SIZE        = 128;

// ============================================================================
// INTERNAL PROTOCOL FSM & DOUBLE-BUFFER STORAGE (STATIC, ZERO HEAP ALLOC)
// ============================================================================
enum InternalFsmState : uint8_t {
    FSM_STOP_SEND = 0,
    FSM_STOP_WAIT,
    FSM_HEALTH_SEND,
    FSM_HEALTH_WAIT_DESC,
    FSM_HEALTH_WAIT_BODY,
    FSM_RESET_SEND,
    FSM_RESET_WAIT,
    FSM_SCAN_SEND,
    FSM_SCAN_WAIT_DESC,
    FSM_STREAMING,
    FSM_BACKOFF_WAIT,
    FSM_STOPPED
};

static InternalFsmState fsm_state            = FSM_STOP_SEND;
static unsigned long    fsm_ts_ms            = 0;
static bool             reset_attempted      = false;
static bool             stop_requested       = false;
static bool             start_requested      = false;

// Descriptor / health parsing state
static uint8_t          desc_match_idx       = 0;
static uint8_t          health_body[3]       = {0, 0, 0};
static uint8_t          health_body_idx      = 0;

// 5-byte SCAN measurement packet sliding buffer (for byte-by-byte resync)
static uint8_t          pkt_buf[5]           = {0, 0, 0, 0, 0};
static uint8_t          pkt_len              = 0;
static bool             first_packet_seen    = false;
static unsigned long    last_valid_pkt_ms    = 0;

// Working (back) sector buffer: tracks 2 smallest distances per sector to
// filter isolated single-point dust/specular noise while preserving thin chair legs
// via cross-sector neighbor agreement and 2-revolution temporal persistence.
static float            work_min1_mm[LIDAR_NUM_SECTORS];
static float            work_min2_mm[LIDAR_NUM_SECTORS];
static uint8_t          work_hits[LIDAR_NUM_SECTORS];
static float            prev_min1_mm[LIDAR_NUM_SECTORS];
static uint8_t          prev_hits[LIDAR_NUM_SECTORS];
static bool             has_prev_scan        = false;
static uint16_t         work_valid_points    = 0;
static uint16_t         work_raw_points      = 0;
static bool             work_scan_active     = false;
static unsigned long    work_scan_start_ms   = 0;

// Published (front) snapshot protected by lightweight FreeRTOS spinlock
static LidarPolarScan   published_scan;
static LidarDiagnostics diag;
static portMUX_TYPE     lidar_mux            = portMUX_INITIALIZER_UNLOCKED;

static void sendCommand(uint8_t cmd) {
    uint8_t frame[2] = {CMD_SYNC_BYTE, cmd};
    Serial0.write(frame, sizeof(frame));
    Serial0.flush();
}

static void drainRxBuffer() {
    uint8_t tmp[64];
    while (Serial0.available() > 0) {
        size_t avail = static_cast<size_t>(Serial0.available());
        size_t n = (avail < sizeof(tmp)) ? avail : sizeof(tmp);
        Serial0.readBytes(tmp, n);
    }
}

static void resetWorkBuffer(unsigned long now_ms) {
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        work_min1_mm[i] = LIDAR_MAX_AVOID_MM;
        work_min2_mm[i] = LIDAR_MAX_AVOID_MM;
        work_hits[i]    = 0;
    }
    work_valid_points  = 0;
    work_raw_points    = 0;
    work_scan_start_ms = now_ms;
}

static void clearPublishedScan() {
    portENTER_CRITICAL(&lidar_mux);
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        published_scan.sector_mm[i] = LIDAR_MAX_AVOID_MM;
    }
    published_scan.valid_points = 0;
    published_scan.raw_points   = 0;
    published_scan.scan_hz      = 0.0f;
    published_scan.last_scan_ms = 0;
    published_scan.is_valid     = false;
    portEXIT_CRITICAL(&lidar_mux);
}

static void setDriverState(LidarDriverState st) {
    portENTER_CRITICAL(&lidar_mux);
    diag.state = st;
    portEXIT_CRITICAL(&lidar_mux);
}

static void commitCompletedScan(unsigned long now_ms) {
    if (!work_scan_active || work_raw_points < LIDAR_MIN_POINTS_PER_SCAN) {
        return;
    }

    float hz = 0.0f;
    unsigned long dt_ms = now_ms - work_scan_start_ms;
    if (dt_ms >= 40UL && dt_ms <= 500UL) {
        hz = 1000.0f / static_cast<float>(dt_ms);
    }

    // Build next front buffer on stack (72 floats = 288 bytes) to keep critical section minimal
    float next_sectors[LIDAR_NUM_SECTORS];
    for (int i = 0; i < LIDAR_NUM_SECTORS; i++) {
        if (work_hits[i] >= 2) {
            // Multiple hits in sector: pick 2nd smallest distance to reject single-point dust spikes
            next_sectors[i] = work_min2_mm[i];
        } else if (work_hits[i] == 1) {
            // Thin obstacle (e.g., 2-3 cm chair leg at 0.7-1.2 m) can yield only 1 ray per sector.
            // Confirm it is real (not transient dust) via either:
            //   (a) Cross-sector neighbor agreement (leg straddles a 5-deg boundary), OR
            //   (b) Temporal persistence in the previous 360-deg revolution (+/-1 sector).
            float d = work_min1_mm[i];
            int left_i  = (i + LIDAR_NUM_SECTORS - 1) % LIDAR_NUM_SECTORS;
            int right_i = (i + 1) % LIDAR_NUM_SECTORS;

            bool cross_confirmed =
                (work_hits[left_i]  >= 1 && fabsf(work_min1_mm[left_i]  - d) <= LIDAR_THIN_OBJ_TOL_MM) ||
                (work_hits[right_i] >= 1 && fabsf(work_min1_mm[right_i] - d) <= LIDAR_THIN_OBJ_TOL_MM);

            bool temporal_confirmed = false;
            if (has_prev_scan) {
                temporal_confirmed =
                    (prev_hits[i]       >= 1 && fabsf(prev_min1_mm[i]       - d) <= LIDAR_THIN_OBJ_TOL_MM) ||
                    (prev_hits[left_i]  >= 1 && fabsf(prev_min1_mm[left_i]  - d) <= LIDAR_THIN_OBJ_TOL_MM) ||
                    (prev_hits[right_i] >= 1 && fabsf(prev_min1_mm[right_i] - d) <= LIDAR_THIN_OBJ_TOL_MM);
            }

            next_sectors[i] = (cross_confirmed || temporal_confirmed) ? d : LIDAR_MAX_AVOID_MM;
        } else {
            next_sectors[i] = LIDAR_MAX_AVOID_MM;
        }
    }

    // Save current raw min1/hits for temporal persistence check on the next revolution
    memcpy(prev_min1_mm, work_min1_mm, sizeof(prev_min1_mm));
    memcpy(prev_hits,    work_hits,    sizeof(prev_hits));
    has_prev_scan = true;

    portENTER_CRITICAL(&lidar_mux);
    memcpy(published_scan.sector_mm, next_sectors, sizeof(next_sectors));
    published_scan.valid_points = work_valid_points;
    published_scan.raw_points   = work_raw_points;
    if (hz > 0.0f) {
        published_scan.scan_hz = hz;
        diag.scan_hz           = hz;
    }
    published_scan.last_scan_ms = now_ms;
    published_scan.is_valid     = true;

    diag.scan_count++;
    diag.last_valid_points = work_valid_points;
    diag.state             = LIDAR_STATE_STREAMING;
    portEXIT_CRITICAL(&lidar_mux);
}

static void processValidMeasurement(const uint8_t p[5], unsigned long now_ms) {
    bool start_flag = (p[0] & 0x01) != 0;

    if (start_flag) {
        commitCompletedScan(now_ms);
        resetWorkBuffer(now_ms);
        work_scan_active = true;
    } else if (!work_scan_active) {
        // Wait for the first S==1 boundary so we don't publish a half-revolution scan
        return;
    }

    work_raw_points++;

    uint8_t  quality  = static_cast<uint8_t>(p[0] >> 2);
    uint16_t angle_q6 = (static_cast<uint16_t>(p[2]) << 7) | static_cast<uint16_t>(p[1] >> 1);
    uint16_t dist_q2  = (static_cast<uint16_t>(p[4]) << 8) | static_cast<uint16_t>(p[3]);

    // Filter invalid zero-distance readings, low reflection quality, blind zone (< 50 mm),
    // and far points beyond obstacle-avoidance horizon (> 4000 mm).
    if (dist_q2 == 0 || quality < LIDAR_MIN_QUALITY) {
        return;
    }

    float dist_mm = static_cast<float>(dist_q2) * 0.25f;
    if (dist_mm < LIDAR_MIN_VALID_MM || dist_mm > LIDAR_MAX_AVOID_MM) {
        return;
    }

    // RPLiDAR C1 uses a left-hand clockwise coordinate system: 0 deg = arrow, 90 = Right, 270 = Left.
    // Apply mount offset and normalize into robot frame [-180, +180): 0 = Front, -Left, +Right.
    float deg = static_cast<float>(angle_q6) * (1.0f / 64.0f) + LIDAR_MOUNT_ANGLE_OFFSET_DEG;
    while (deg >= 360.0f) deg -= 360.0f;
    while (deg < 0.0f)    deg += 360.0f;
    if (deg >= 180.0f) {
        deg -= 360.0f;
    }

    int sec = lidarAngleToSector(deg);
    if (dist_mm < work_min1_mm[sec]) {
        work_min2_mm[sec] = work_min1_mm[sec];
        work_min1_mm[sec] = dist_mm;
    } else if (dist_mm < work_min2_mm[sec]) {
        work_min2_mm[sec] = dist_mm;
    }

    if (work_hits[sec] < 255) {
        work_hits[sec]++;
    }
    work_valid_points++;
}

// Match an incoming byte against an expected 7-byte RPLiDAR response descriptor.
static bool feedDescriptorMatcher(uint8_t byte_in, const uint8_t expected[7]) {
    if (byte_in == expected[desc_match_idx]) {
        desc_match_idx++;
        if (desc_match_idx >= 7) {
            desc_match_idx = 0;
            return true;
        }
    } else {
        // Handle overlapping 0xA5 start flag cleanly
        desc_match_idx = (byte_in == expected[0]) ? 1 : 0;
    }
    return false;
}

static void triggerRecovery(unsigned long now_ms) {
    portENTER_CRITICAL(&lidar_mux);
    diag.recovery_count++;
    published_scan.is_valid = false;
    portEXIT_CRITICAL(&lidar_mux);

    reset_attempted  = false;
    work_scan_active = false;
    has_prev_scan    = false;
    pkt_len          = 0;
    fsm_state        = FSM_BACKOFF_WAIT;
    fsm_ts_ms        = now_ms;
    setDriverState(LIDAR_STATE_ERROR);
}

void initLidarSensor() {
    clearPublishedScan();
    portENTER_CRITICAL(&lidar_mux);
    memset(&diag, 0, sizeof(diag));
    diag.state = LIDAR_STATE_INIT;
    portEXIT_CRITICAL(&lidar_mux);

    // Must call setRxBufferSize(4096) BEFORE begin() for 460800 bps (~25 KB/s) stream
    Serial0.end();
    Serial0.setRxBufferSize(LIDAR_UART_RX_BUF_SIZE);
    Serial0.begin(LIDAR_UART_BAUD, SERIAL_8N1, LIDAR_UART_RX_PIN, LIDAR_UART_TX_PIN);
    Serial0.setTimeout(0);
    delay(20);
    drainRxBuffer();

    resetWorkBuffer(millis());
    has_prev_scan     = false;
    work_scan_active  = false;
    first_packet_seen = false;
    reset_attempted   = false;
    stop_requested    = false;
    start_requested   = false;
    pkt_len           = 0;
    desc_match_idx    = 0;
    fsm_state         = FSM_STOP_SEND;
    fsm_ts_ms         = millis();
}

void stopLidarSensor() {
    portENTER_CRITICAL(&lidar_mux);
    stop_requested  = true;
    start_requested = false;
    portEXIT_CRITICAL(&lidar_mux);
}

void startLidarSensor() {
    portENTER_CRITICAL(&lidar_mux);
    start_requested = true;
    stop_requested  = false;
    portEXIT_CRITICAL(&lidar_mux);
}

bool pollLidarSensor() {
    unsigned long now_ms = millis();

    // Handle external stop/start requests safely inside the lidarTask context
    bool req_stop  = false;
    bool req_start = false;
    portENTER_CRITICAL(&lidar_mux);
    if (stop_requested) {
        req_stop       = true;
        stop_requested = false;
    }
    if (start_requested) {
        req_start       = true;
        start_requested = false;
    }
    portEXIT_CRITICAL(&lidar_mux);

    if (req_stop) {
        sendCommand(CMD_STOP);
        clearPublishedScan();
        fsm_state = FSM_STOPPED;
        setDriverState(LIDAR_STATE_STOPPED);
        return false;
    }
    if (req_start && fsm_state == FSM_STOPPED) {
        reset_attempted = false;
        fsm_state       = FSM_STOP_SEND;
        fsm_ts_ms       = now_ms;
    }

    switch (fsm_state) {
        case FSM_STOPPED:
            drainRxBuffer();
            return false;

        case FSM_STOP_SEND:
            setDriverState(LIDAR_STATE_INIT);
            sendCommand(CMD_STOP);
            fsm_ts_ms = now_ms;
            fsm_state = FSM_STOP_WAIT;
            return false;

        case FSM_STOP_WAIT:
            drainRxBuffer();
            if (now_ms - fsm_ts_ms >= LIDAR_STOP_WAIT_MS) {
                fsm_state = FSM_HEALTH_SEND;
            }
            return false;

        case FSM_HEALTH_SEND:
            setDriverState(LIDAR_STATE_HEALTH_CHECK);
            drainRxBuffer();
            desc_match_idx  = 0;
            health_body_idx = 0;
            sendCommand(CMD_GET_HEALTH);
            fsm_ts_ms = now_ms;
            fsm_state = FSM_HEALTH_WAIT_DESC;
            return false;

        case FSM_HEALTH_WAIT_DESC: {
            bool got_bytes = false;
            while (Serial0.available() > 0) {
                got_bytes = true;
                uint8_t b = static_cast<uint8_t>(Serial0.read());
                if (feedDescriptorMatcher(b, HEALTH_DESC)) {
                    health_body_idx = 0;
                    fsm_ts_ms       = now_ms;
                    fsm_state       = FSM_HEALTH_WAIT_BODY;
                    return true;
                }
            }
            if (now_ms - fsm_ts_ms >= LIDAR_DESC_TIMEOUT_MS) {
                if (!reset_attempted) {
                    reset_attempted = true;
                    fsm_state       = FSM_RESET_SEND;
                } else {
                    triggerRecovery(now_ms);
                }
            }
            return got_bytes;
        }

        case FSM_HEALTH_WAIT_BODY: {
            bool got_bytes = false;
            while (Serial0.available() > 0 && health_body_idx < 3) {
                got_bytes = true;
                health_body[health_body_idx++] = static_cast<uint8_t>(Serial0.read());
            }
            if (health_body_idx >= 3) {
                uint8_t  status = health_body[0];
                uint16_t err    = static_cast<uint16_t>(health_body[1]) |
                                  (static_cast<uint16_t>(health_body[2]) << 8);
                portENTER_CRITICAL(&lidar_mux);
                diag.health_status     = status;
                diag.health_error_code = err;
                portEXIT_CRITICAL(&lidar_mux);

                if (status == 2) {
                    // Protection Stop detected -> issue RESET (A5 40) + wait 600 ms
                    if (!reset_attempted) {
                        reset_attempted = true;
                        fsm_state       = FSM_RESET_SEND;
                    } else {
                        triggerRecovery(now_ms);
                    }
                } else {
                    // Good (0) or Warning (1) -> proceed to SCAN (A5 20)
                    fsm_state = FSM_SCAN_SEND;
                }
                return true;
            }
            if (now_ms - fsm_ts_ms >= LIDAR_DESC_TIMEOUT_MS) {
                triggerRecovery(now_ms);
            }
            return got_bytes;
        }

        case FSM_RESET_SEND:
            setDriverState(LIDAR_STATE_RESETTING);
            sendCommand(CMD_RESET);
            fsm_ts_ms = now_ms;
            fsm_state = FSM_RESET_WAIT;
            return false;

        case FSM_RESET_WAIT:
            drainRxBuffer();
            if (now_ms - fsm_ts_ms >= LIDAR_RESET_WAIT_MS) {
                fsm_state = FSM_HEALTH_SEND;
            }
            return false;

        case FSM_SCAN_SEND:
            setDriverState(LIDAR_STATE_STARTING_SCAN);
            drainRxBuffer();
            desc_match_idx = 0;
            sendCommand(CMD_SCAN);
            fsm_ts_ms = now_ms;
            fsm_state = FSM_SCAN_WAIT_DESC;
            return false;

        case FSM_SCAN_WAIT_DESC: {
            bool got_bytes = false;
            while (Serial0.available() > 0) {
                got_bytes = true;
                uint8_t b = static_cast<uint8_t>(Serial0.read());
                if (feedDescriptorMatcher(b, SCAN_DESC)) {
                    pkt_len           = 0;
                    first_packet_seen = false;
                    work_scan_active  = false;
                    last_valid_pkt_ms = now_ms;
                    resetWorkBuffer(now_ms);
                    fsm_ts_ms = now_ms;
                    fsm_state = FSM_STREAMING;
                    setDriverState(LIDAR_STATE_SPINNING_UP);
                    return true;
                }
            }
            if (now_ms - fsm_ts_ms >= LIDAR_DESC_TIMEOUT_MS) {
                triggerRecovery(now_ms);
            }
            return got_bytes;
        }

        case FSM_STREAMING: {
            int avail = Serial0.available();
            if (avail > 0) {
                uint8_t chunk[UART_READ_CHUNK_SIZE];
                size_t to_read = (static_cast<size_t>(avail) < sizeof(chunk))
                                     ? static_cast<size_t>(avail)
                                     : sizeof(chunk);
                size_t got = Serial0.readBytes(chunk, to_read);

                for (size_t i = 0; i < got; i++) {
                    pkt_buf[pkt_len++] = chunk[i];
                    if (pkt_len < 5) {
                        continue;
                    }

                    // Validate check bits: S == !invS (bits 0,1 of byte 0) and C == 1 (bit 0 of byte 1)
                    bool s_bit    = (pkt_buf[0] & 0x01) != 0;
                    bool inv_s    = (pkt_buf[0] & 0x02) != 0;
                    bool c_bit    = (pkt_buf[1] & 0x01) != 0;

                    if ((s_bit != inv_s) && c_bit) {
                        pkt_len           = 0;
                        first_packet_seen = true;
                        last_valid_pkt_ms = now_ms;
                        processValidMeasurement(pkt_buf, now_ms);
                    } else {
                        // Byte-by-byte resync: shift sliding window left by 1 byte
                        pkt_buf[0] = pkt_buf[1];
                        pkt_buf[1] = pkt_buf[2];
                        pkt_buf[2] = pkt_buf[3];
                        pkt_buf[3] = pkt_buf[4];
                        pkt_len    = 4;

                        portENTER_CRITICAL(&lidar_mux);
                        diag.resync_count++;
                        portEXIT_CRITICAL(&lidar_mux);
                    }
                }
                return true;
            }

            // Stream watchdog: allow extra time during initial motor spin-up,
            // then enforce strict LIDAR_WATCHDOG_TIMEOUT_MS (1000 ms) once streaming.
            unsigned long timeout_ms = first_packet_seen
                                           ? LIDAR_WATCHDOG_TIMEOUT_MS
                                           : SPINUP_FIRST_PKT_TIMEOUT_MS;
            if (now_ms - last_valid_pkt_ms > timeout_ms) {
                triggerRecovery(now_ms);
            }
            return false;
        }

        case FSM_BACKOFF_WAIT:
            drainRxBuffer();
            if (now_ms - fsm_ts_ms >= RETRY_BACKOFF_MS) {
                reset_attempted = false;
                fsm_state       = FSM_STOP_SEND;
            }
            return false;
    }

    return false;
}

void getLidarScanSnapshot(LidarPolarScan& out) {
    unsigned long now_ms = millis();
    portENTER_CRITICAL(&lidar_mux);
    memcpy(&out, &published_scan, sizeof(LidarPolarScan));
    portEXIT_CRITICAL(&lidar_mux);

    if (out.is_valid && (now_ms - out.last_scan_ms > LIDAR_SCAN_FRESH_MAX_AGE_MS)) {
        out.is_valid = false;
    }
}

LidarDiagnostics getLidarDiagnostics() {
    LidarDiagnostics out;
    portENTER_CRITICAL(&lidar_mux);
    memcpy(&out, &diag, sizeof(LidarDiagnostics));
    portEXIT_CRITICAL(&lidar_mux);
    return out;
}

const char* lidarStateToString(LidarDriverState state) {
    switch (state) {
        case LIDAR_STATE_INIT:          return "INIT";
        case LIDAR_STATE_HEALTH_CHECK:  return "HEALTH";
        case LIDAR_STATE_RESETTING:     return "RESET";
        case LIDAR_STATE_STARTING_SCAN: return "START_SCAN";
        case LIDAR_STATE_SPINNING_UP:   return "SPINUP";
        case LIDAR_STATE_STREAMING:     return "OK";
        case LIDAR_STATE_STOPPED:       return "STOPPED";
        case LIDAR_STATE_ERROR:         return "RECOVER";
        default:                        return "UNKNOWN";
    }
}
