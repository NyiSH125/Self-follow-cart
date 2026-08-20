#pragma once
#include <cstdint>

// One reading from a distance sensor. `valid` is false for out-of-range,
// timeouts, or a sensor that never came up -- callers must never look at
// `meters` without checking it.
struct RangeSample {
    float    meters = 0.0f;
    bool     valid  = false;
    uint32_t ts_ms  = 0;
};

class IRangeSensor {
public:
    virtual ~IRangeSensor() = default;
    virtual bool begin() = 0;

    // Non-blocking. Call every tick; it advances any internal measurement
    // state machine (the HC-SR04 in particular cannot be read synchronously
    // without stalling the control loop for up to 23ms).
    virtual void poll() = 0;

    virtual RangeSample read() const = 0;
};
