#pragma once
#include <cstdint>
#include "SensorSnapshot.h"

// Dead-reckoned pose from encoders, with IMU yaw preferred for heading when
// it is available -- wheel-derived heading on a caster cart drifts badly the
// moment a wheel slips, which on a smooth tabletop is constantly.
//
// NOTE: distances here depend on WHEEL_DIAMETER_M and ENCODER_TICKS_PER_REV,
// which are placeholders until the drivetrain is final. Pose is currently used
// only for diagnostics; nothing safety-critical reads it.
// See docs/HARDWARE_UNKNOWNS.md #2.
class Odometry {
public:
    struct Pose {
        float x_m = 0.0f;
        float y_m = 0.0f;
        float heading_rad = 0.0f;
    };

    void reset();
    void update(const SensorSnapshot& s);

    Pose  pose() const { return pose_; }
    float leftSpeedTps()  const { return left_tps_; }
    float rightSpeedTps() const { return right_tps_; }

    // Commanded to move but neither wheel turning => something is jammed, or
    // the hardware cutoff switch is open. Worth surfacing either way.
    bool stalled(const DriveCommand& commanded) const;

private:
    Pose     pose_;
    bool     seeded_    = false;
    int32_t  last_left_  = 0;
    int32_t  last_right_ = 0;
    uint32_t last_ms_    = 0;
    float    left_tps_   = 0.0f;
    float    right_tps_  = 0.0f;
};
