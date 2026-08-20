#include "Mpu6050Hw.h"

namespace {
constexpr uint32_t POLL_INTERVAL_MS = 10;     // 100 Hz
constexpr uint32_t CAL_DURATION_MS  = 1500;
constexpr float    GYRO_LSB_PER_DPS = 131.0f; // +/-250 dps full scale
constexpr float    ACCEL_LSB_PER_G  = 16384.0f;

// Below this the reading is almost certainly noise, not rotation. Integrating
// it would turn sensor hash into a slow phantom turn.
constexpr float YAW_RATE_DEADBAND_DPS = 0.6f;
}

bool Mpu6050Hw::begin() {
    mpu_.initialize();
    ok_ = mpu_.testConnection();
    if (!ok_) return false;

    mpu_.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
    mpu_.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);

    calibrating_  = true;
    cal_start_ms_ = millis();
    cal_samples_  = 0;
    cal_sum_      = 0.0f;
    return true;
}

void Mpu6050Hw::calibrateStep(float rate_dps) {
    cal_sum_ += rate_dps;
    cal_samples_++;
    if (millis() - cal_start_ms_ >= CAL_DURATION_MS) {
        // KEEP THE CART STILL DURING THIS. Any motion in the first 1.5s after
        // boot gets baked in as bias and the heading will creep forever after.
        bias_dps_ = cal_samples_ ? (cal_sum_ / cal_samples_) : 0.0f;
        calibrating_ = false;
        sample_.yaw_deg = 0.0f;
    }
}

void Mpu6050Hw::poll() {
    if (!ok_) { sample_.valid = false; return; }

    const uint32_t now = millis();
    if (now - last_poll_ms_ < POLL_INTERVAL_MS) return;
    const float dt_s = (last_poll_ms_ == 0) ? 0.0f : (now - last_poll_ms_) / 1000.0f;
    last_poll_ms_ = now;

    int16_t ax, ay, az, gx, gy, gz;
    mpu_.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    const float rate_dps = gz / GYRO_LSB_PER_DPS;

    if (calibrating_) {
        calibrateStep(rate_dps);
        sample_.valid = false;          // no heading until the bias is known
        sample_.ts_ms = now;
        return;
    }

    float corrected = rate_dps - bias_dps_;
    if (fabsf(corrected) < YAW_RATE_DEADBAND_DPS) corrected = 0.0f;

    sample_.yaw_rate_dps = corrected;
    sample_.yaw_deg += corrected * dt_s;
    while (sample_.yaw_deg >= 180.0f) sample_.yaw_deg -= 360.0f;
    while (sample_.yaw_deg < -180.0f) sample_.yaw_deg += 360.0f;

    sample_.accel_x_g = ax / ACCEL_LSB_PER_G;
    sample_.valid = true;
    sample_.ts_ms = now;
}

void Mpu6050Hw::zeroHeading() {
    sample_.yaw_deg = 0.0f;
}
