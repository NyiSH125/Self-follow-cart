#include "Odometry.h"
#include "config.h"
#include <cmath>

namespace { constexpr float PI_F = 3.14159265358979f; }

void Odometry::reset() { *this = Odometry{}; }

void Odometry::update(const SensorSnapshot& s) {
    if (!seeded_) {
        seeded_ = true;
        last_left_  = s.enc_left_ticks;
        last_right_ = s.enc_right_ticks;
        last_ms_    = s.now_ms;
        return;
    }

    const uint32_t dt_ms = s.now_ms - last_ms_;
    if (dt_ms == 0) return;
    const float dt_s = dt_ms / 1000.0f;

    const int32_t dl = s.enc_left_ticks  - last_left_;
    const int32_t dr = s.enc_right_ticks - last_right_;
    last_left_  = s.enc_left_ticks;
    last_right_ = s.enc_right_ticks;
    last_ms_    = s.now_ms;

    left_tps_  = dl / dt_s;
    right_tps_ = dr / dt_s;

    const float m_per_tick =
        (PI_F * cfg::WHEEL_DIAMETER_M) / cfg::ENCODER_TICKS_PER_REV;
    const float dist_l = dl * m_per_tick;
    const float dist_r = dr * m_per_tick;
    const float dist   = 0.5f * (dist_l + dist_r);

    if (s.imu.valid && isFresh(s.imu.ts_ms, s.now_ms, cfg::IMU_STALE_MS)) {
        pose_.heading_rad = s.imu.yaw_deg * (PI_F / 180.0f);
    } else {
        pose_.heading_rad += (dist_r - dist_l) / cfg::WHEEL_BASE_M;
    }

    while (pose_.heading_rad >  PI_F) pose_.heading_rad -= 2.0f * PI_F;
    while (pose_.heading_rad < -PI_F) pose_.heading_rad += 2.0f * PI_F;

    pose_.x_m += dist * std::cos(pose_.heading_rad);
    pose_.y_m += dist * std::sin(pose_.heading_rad);
}

bool Odometry::stalled(const DriveCommand& commanded) const {
    if (!seeded_) return false;
    const bool commanding = std::fabs(commanded.linear)  > cfg::MIN_MOVE_EFFORT * 0.5f
                         || std::fabs(commanded.angular) > cfg::MIN_MOVE_EFFORT * 0.5f;
    if (!commanding) return false;
    return std::fabs(left_tps_) < 2.0f && std::fabs(right_tps_) < 2.0f;
}
