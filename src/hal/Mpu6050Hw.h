#pragma once
#include <Arduino.h>
#include <MPU6050.h>
#include "IImu.h"

// MPU6050 over I2C, used for one thing: yaw. We integrate the Z gyro rate and
// subtract a bias measured at startup.
//
// This drifts -- a few degrees per minute is normal for this part. That is fine
// for what it is used for (short-horizon heading correction during a turn,
// keeping odometry honest over a metre or two) and useless for anything longer.
// There is no magnetometer in the BOM, so there is nothing to correct the drift
// against; do not build absolute heading behaviour on top of this.
class Mpu6050Hw : public IImu {
public:
    bool begin() override;
    void poll() override;
    ImuSample read() const override { return sample_; }
    void zeroHeading() override;

    bool calibrating() const { return calibrating_; }

private:
    void calibrateStep(float rate_dps);

    MPU6050 mpu_;
    ImuSample sample_;
    bool     ok_          = false;
    bool     calibrating_ = true;
    uint32_t cal_start_ms_ = 0;
    uint32_t cal_samples_  = 0;
    float    cal_sum_      = 0.0f;
    float    bias_dps_     = 0.0f;
    uint32_t last_poll_ms_ = 0;
};
