#include "ImuHeading.h"
#include "ArduinoPinConfig.h"

#include <Wire.h>
#include <math.h>
#include "ICM20600.h"
#include "AK09918.h"

// Sensitivity for ICM20600 RANGE_500_DPS (32768 / 500.0 = 65.536 LSB per deg/s)
static constexpr float ICM_500DPS_SENSITIVITY = 65.536f;
// Sensitivity for AK09918 (0.15 uT per raw LSB)
static constexpr float AK_UT_PER_LSB = 0.15f;

static ICM20600 icm_addr_high(true);   // 0x69 (default on Grove IMU 9DOF)
static ICM20600 icm_addr_low(false);   // 0x68 fallback
static ICM20600* icm_dev = nullptr;
static AK09918 ak09918;

static float gyro_z_bias_dps = 0.0f;
static bool  ak_ready        = false;
static ImuState state = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, false};

static bool probeI2cDevice(uint8_t addr) {
    Wire.beginTransmission(addr);
    return (Wire.endTransmission() == 0);
}

static bool computeCalibratedMag(float raw_x, float raw_y,
                                 float& mag_yaw_deg, float& field_ut) {
    float mx = (raw_x - MAG_OFFSET_X_UT) * (MAG_REF_FIELD_UT / MAG_RADIUS_X_UT);
    float my = (raw_y - MAG_OFFSET_Y_UT) * (MAG_REF_FIELD_UT / MAG_RADIUS_Y_UT);

    field_ut = sqrtf(mx * mx + my * my);
    mag_yaw_deg = wrapAngle180(atan2f(my, mx) * RAD_TO_DEG * IMU_MAG_YAW_SIGN);

    float deviation = fabsf(field_ut - MAG_REF_FIELD_UT);
    return (deviation <= (MAG_ANOMALY_RATIO * MAG_REF_FIELD_UT));
}

float wrapAngle180(float angle_deg) {
    while (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    }
    while (angle_deg <= -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

bool initImuHeading() {
    Wire.begin();
    Wire.setClock(400000UL);

    state = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, false};
    icm_dev = nullptr;
    ak_ready = false;

    if (probeI2cDevice(ICM20600_I2C_ADDR2)) {
        icm_dev = &icm_addr_high;
    } else if (probeI2cDevice(ICM20600_I2C_ADDR1)) {
        icm_dev = &icm_addr_low;
    } else {
        return false;
    }

    icm_dev->initialize();
    // Low-noise mode enables the hardware DLPF (41 Hz) to attenuate motor/roller vibration
    icm_dev->setPowerMode(ICM_6AXIS_LOW_NOISE);
    icm_dev->setGyroScaleRange(RANGE_500_DPS);
    icm_dev->setGyroOutputDataRate(GYRO_RATE_1K_BW_41);
    delay(50);

    // Measure stationary Gyro Z bias
    float sum = 0.0f;
    for (int i = 0; i < IMU_GYRO_CALIB_SAMPLES; i++) {
        float raw_dps = (static_cast<float>(icm_dev->getRawGyroscopeZ()) / ICM_500DPS_SENSITIVITY)
                        * IMU_GYRO_Z_SIGN;
        sum += raw_dps;
        delay(5);
    }
    gyro_z_bias_dps = sum / static_cast<float>(IMU_GYRO_CALIB_SAMPLES);
    state.imu_ready = true;

    // Initialize AK09918 magnetometer if present
    if (IMU_USE_MAGNETOMETER && probeI2cDevice(AK09918_I2C_ADDR)) {
        if (ak09918.initialize(AK09918_CONTINUOUS_100HZ) == AK09918_ERR_OK) {
            ak_ready = true;
            delay(20);
            float mx = 0.0f, my = 0.0f, mz = 0.0f;
            if (readRawMagUt(mx, my, mz)) {
                state.mag_raw_x_ut = mx;
                state.mag_raw_y_ut = my;
                state.mag_clean = computeCalibratedMag(mx, my, state.mag_yaw_deg, state.mag_field_ut);
                if (MAG_CALIBRATED && state.mag_clean) {
                    state.yaw_deg = state.mag_yaw_deg;
                }
            }
        }
    }

    return true;
}

float readCalibratedGyroZ() {
    if (!state.imu_ready || icm_dev == nullptr) {
        return 0.0f;
    }

    float raw_dps = (static_cast<float>(icm_dev->getRawGyroscopeZ()) / ICM_500DPS_SENSITIVITY)
                    * IMU_GYRO_Z_SIGN;
    float gz = raw_dps - gyro_z_bias_dps;

    if (fabsf(gz) < IMU_GYRO_DEADBAND_DPS) {
        gz = 0.0f;
    }
    return gz;
}

bool readRawMagUt(float& mx_ut, float& my_ut, float& mz_ut) {
    if (!ak_ready) {
        return false;
    }

    if (ak09918.isDataReady() != AK09918_ERR_OK) {
        return false;
    }

    int32_t rx = 0, ry = 0, rz = 0;
    AK09918_err_type_t err = ak09918.getRawData(&rx, &ry, &rz);
    if (err != AK09918_ERR_OK) {
        return false;
    }

    mx_ut = static_cast<float>(rx) * AK_UT_PER_LSB;
    my_ut = static_cast<float>(ry) * AK_UT_PER_LSB;
    mz_ut = static_cast<float>(rz) * AK_UT_PER_LSB;
    return true;
}

ImuState updateImuHeading(float dt_sec) {
    if (!state.imu_ready) {
        return state;
    }

    float gz = readCalibratedGyroZ();
    state.gyro_z_dps = gz;

    float yaw_gyro = wrapAngle180(state.yaw_deg + gz * dt_sec);
    float alpha = 1.0f;

    float mx = 0.0f, my = 0.0f, mz = 0.0f;
    if (IMU_USE_MAGNETOMETER && readRawMagUt(mx, my, mz)) {
        state.mag_raw_x_ut = mx;
        state.mag_raw_y_ut = my;
        state.mag_clean = computeCalibratedMag(mx, my, state.mag_yaw_deg, state.mag_field_ut);

        if (MAG_CALIBRATED && state.mag_clean) {
            alpha = IMU_COMP_ALPHA;
        }
    }

    if (alpha < 1.0f) {
        float mag_err = wrapAngle180(state.mag_yaw_deg - yaw_gyro);
        state.yaw_deg = wrapAngle180(yaw_gyro + (1.0f - alpha) * mag_err);
    } else {
        state.yaw_deg = yaw_gyro;
    }

    return state;
}

void resetImuYaw(float new_yaw_deg) {
    state.yaw_deg = wrapAngle180(new_yaw_deg);
}

ImuState getImuState() {
    return state;
}
