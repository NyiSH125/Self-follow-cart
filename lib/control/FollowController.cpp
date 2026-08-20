#include "FollowController.h"
#include "config.h"
#include <cmath>

namespace {
float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
}

void FollowController::reset() {
    integral_ = 0.0f;
    last_error_ = 0.0f;
    seeded_ = false;
}

DriveCommand FollowController::update(const UwbFix& fix, float dt_s) {
    DriveCommand cmd;

    if (!fix.haveRange() || dt_s <= 0.0f) {
        reset();
        return cmd;                     // caller handles "no fix"; we just idle
    }

    // Positive error = user is further away than we want = drive forward.
    float error = fix.rangeM() - cfg::FOLLOW_DISTANCE_M;

    // Deadband stops the cart hunting back and forth around the setpoint, which
    // matters a lot here because UWB range noise is on the order of the
    // corrections we would otherwise make.
    if (std::fabs(error) < cfg::FOLLOW_DEADBAND_M) {
        error = 0.0f;
        integral_ *= 0.9f;              // bleed off, don't slam to zero
    } else {
        integral_ = clampf(integral_ + error * dt_s,
                           -cfg::DIST_I_LIMIT, cfg::DIST_I_LIMIT);
    }

    const float derivative = seeded_ ? (error - last_error_) / dt_s : 0.0f;
    last_error_ = error;
    seeded_ = true;

    float linear = cfg::DIST_KP * error
                 + cfg::DIST_KI * integral_
                 + cfg::DIST_KD * derivative;

    // Too close: back off, and never at speed.
    if (fix.rangeM() < cfg::FOLLOW_MIN_RANGE_M) {
        linear = -cfg::MIN_MOVE_EFFORT;
        integral_ = 0.0f;
    }

    cmd.linear = clampf(linear, -cfg::MAX_LINEAR_EFFORT, cfg::MAX_LINEAR_EFFORT);

    // --- Bearing ---
    if (fix.haveBearing()) {
        const float b = fix.bearingRad();
        if (std::fabs(b) > cfg::BEARING_DEADBAND_RAD) {
            cmd.angular = clampf(cfg::BEARING_KP * b,
                                 -cfg::MAX_ANGULAR_EFFORT, cfg::MAX_ANGULAR_EFFORT);
        }
    }

    // Turning while barely moving forward is fine; driving forward at speed
    // while turning hard is not, on a caster-wheeled cart.
    if (std::fabs(cmd.angular) > 0.25f) {
        cmd.linear *= 0.5f;
    }

    return cmd;
}
