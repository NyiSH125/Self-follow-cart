#pragma once
#include <cstdint>

struct ImuSample {
    float    yaw_rate_dps = 0.0f;   // gyro Z, bias-corrected
    float    yaw_deg      = 0.0f;   // integrated heading, wraps [-180, 180)
    float    accel_x_g    = 0.0f;   // forward -- used for stall/collision hints
    bool     valid        = false;
    uint32_t ts_ms        = 0;
};

class IImu {
public:
    virtual ~IImu() = default;
    virtual bool begin() = 0;
    virtual void poll() = 0;
    virtual ImuSample read() const = 0;
    virtual void zeroHeading() = 0;
};
