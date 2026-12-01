#ifndef LIDAR_SENSOR_H
#define LIDAR_SENSOR_H

#include <Arduino.h>
#include "ESP32PinConfig.h"
#include "RobotProtocol.h"

// Driver state machine status for diagnostics & telemetry
enum LidarDriverState : uint8_t {
    LIDAR_STATE_INIT = 0,
    LIDAR_STATE_HEALTH_CHECK,
    LIDAR_STATE_RESETTING,
    LIDAR_STATE_STARTING_SCAN,
    LIDAR_STATE_SPINNING_UP,
    LIDAR_STATE_STREAMING,
    LIDAR_STATE_STOPPED,
    LIDAR_STATE_ERROR
};

// Double-buffered 360-degree polar sector scan (static memory, zero heap allocation).
// Sector index i in [0, LIDAR_NUM_SECTORS - 1]:
//   center angle = (i - LIDAR_CENTER_SECTOR_IDX) * LIDAR_SECTOR_WIDTH_DEG
//   i = 0  -> -180 deg (rear)
//   i = 18 ->  -90 deg (left)
//   i = 24 ->  -60 deg (front-left)
//   i = 36 ->    0 deg (dead ahead)
//   i = 48 ->  +60 deg (front-right)
//   i = 54 ->  +90 deg (right)
//   i = 71 -> +175 deg (rear-right)
struct LidarPolarScan {
    float         sector_mm[LIDAR_NUM_SECTORS];  // 2nd-smallest valid distance (mm), or LIDAR_MAX_AVOID_MM
    uint16_t      valid_points;                  // Filtered valid points accumulated in last 360 deg scan
    uint16_t      raw_points;                    // Total valid-checksum packets in last 360 deg scan
    float         scan_hz;                       // Measured revolution rate (typically ~10.0 Hz)
    unsigned long last_scan_ms;                  // millis() when this scan finished
    bool          is_valid;                      // True if scan is populated and fresher than LIDAR_SCAN_FRESH_MAX_AGE_MS
};

struct LidarDiagnostics {
    LidarDriverState state;
    uint8_t          health_status;     // 0=Good, 1=Warning, 2=Protection Stop
    uint16_t         health_error_code;
    uint32_t         scan_count;
    uint32_t         resync_count;
    uint32_t         recovery_count;
    float            scan_hz;
    uint16_t         last_valid_points;
};

// Convert robot-relative angle [-180, +180) deg (0=front, -Left, +Right) to sector index [0..71].
inline int lidarAngleToSector(float angle_deg) {
    float shifted = angle_deg + 180.0f + (LIDAR_SECTOR_WIDTH_DEG * 0.5f);
    while (shifted < 0.0f)    shifted += 360.0f;
    while (shifted >= 360.0f) shifted -= 360.0f;
    int idx = static_cast<int>(shifted / LIDAR_SECTOR_WIDTH_DEG);
    if (idx < 0 || idx >= LIDAR_NUM_SECTORS) {
        idx = 0;
    }
    return idx;
}

// Convert sector index [0..71] to its center angle in [-180, +175] deg.
inline float lidarSectorToAngleDeg(int sector_idx) {
    return static_cast<float>(sector_idx - LIDAR_CENTER_SECTOR_IDX) * LIDAR_SECTOR_WIDTH_DEG;
}

// Initialize UART0 (Serial0: RX=GPIO17, TX=GPIO16 @ 460800 bps, 4096-byte RX buffer)
// and prime the RPLiDAR C1 startup handshake state machine.
void initLidarSensor();

// Non-blocking driver step: call continuously from the highest-priority FreeRTOS lidarTask.
// Returns true if bytes were actively processed (caller can yield lightly or continue).
bool pollLidarSensor();

// Request RPLiDAR C1 to stop scanning & spin down motor (sends STOP 0xA5 0x25).
void stopLidarSensor();

// Restart scanning sequence if previously stopped.
void startLidarSensor();

// Thread-safe copy of the latest published 72-sector polar scan snapshot.
void getLidarScanSnapshot(LidarPolarScan& out);

// Thread-safe copy of driver diagnostics for telemetry logging.
LidarDiagnostics getLidarDiagnostics();

// Human-readable name for LidarDriverState.
const char* lidarStateToString(LidarDriverState state);

#endif // LIDAR_SENSOR_H
