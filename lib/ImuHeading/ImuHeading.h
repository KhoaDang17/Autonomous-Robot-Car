#ifndef IMU_HEADING_H
#define IMU_HEADING_H

#include <Arduino.h>

/**
 * Snapshot of fused 9-DOF heading state (ICM20600 Gyro Z + AK09918 Magnetometer).
 * Sign convention: +yaw_deg and +gyro_z_dps are Counter-Clockwise (turning left).
 */
struct ImuState {
    float yaw_deg;        // Fused heading in (-180, +180] degrees
    float gyro_z_dps;     // Bias-corrected & deadbanded Z angular rate (deg/s)
    float mag_yaw_deg;    // Calibrated 2D compass heading in (-180, +180] degrees
    float mag_field_ut;   // Horizontal magnetic field magnitude B_xy (uT)
    float mag_raw_x_ut;   // Latest uncalibrated magnetometer X reading (uT)
    float mag_raw_y_ut;   // Latest uncalibrated magnetometer Y reading (uT)
    bool  mag_clean;      // True if AK09918 reading passed the anomaly gate
    bool  imu_ready;      // True if ICM20600 was detected and bias-calibrated
};

/** Wrap any angle (degrees) into the canonical (-180.0, +180.0] range. */
float wrapAngle180(float angle_deg);

/**
 * Initialize Wire (A4/A5), configure ICM20600 (±500 dps, 41 Hz DLPF) and
 * AK09918 (100 Hz continuous mode), and measure stationary Gyro Z bias.
 * Returns false cleanly if the IMU is not detected on the I2C bus.
 */
bool initImuHeading();

/** Read calibrated Gyro Z angular rate in deg/s (+CCW / -CW). */
float readCalibratedGyroZ();

/** Read raw AK09918 magnetic field vector in uT (1 LSB = 0.15 uT). */
bool readRawMagUt(float& mx_ut, float& my_ut, float& mz_ut);

/**
 * Advance the Complementary Filter by dt_sec seconds using Gyro Z integration
 * and AK09918 drift correction (gated by the magnetic anomaly check).
 */
ImuState updateImuHeading(float dt_sec);

/** Reset the current fused yaw angle (degrees, wrapped to (-180, +180]). */
void resetImuYaw(float new_yaw_deg = 0.0f);

/** Return the most recently computed IMU state without triggering I2C reads. */
ImuState getImuState();

#endif // IMU_HEADING_H
