#pragma once
#include <cstdint>
#include "IRangeSensor.h"
#include "IUwbLocalizer.h"
#include "IImu.h"

// Everything the control logic is allowed to know about the world, captured
// once per tick. Control code takes this by const reference and nothing else --
// no globals, no driver pointers -- which is what makes it testable.
struct SensorSnapshot {
    uint32_t now_ms = 0;

    RangeSample tof_left;
    RangeSample tof_right;
    RangeSample sonar;

    UwbSample uwb;
    ImuSample imu;

    int32_t enc_left_ticks  = 0;
    int32_t enc_right_ticks = 0;

    bool estop_engaged = false;

    // True if the previous tick blew its deadline. SafetyGate treats this as a
    // fault: if we are not running on schedule, our sensor data is not what we
    // think it is.
    bool loop_overrun = false;
};

// Freshness helper. A sample that never arrived (ts_ms == 0) is stale by
// definition, which also gives us correct behaviour on the very first tick.
inline bool isFresh(uint32_t sample_ts, uint32_t now_ms, uint32_t budget_ms) {
    if (sample_ts == 0) return false;
    if (now_ms < sample_ts) return true;        // clock went backwards; be lenient
    return (now_ms - sample_ts) <= budget_ms;
}

// A motor command in normalized effort space, before SafetyGate sees it.
struct DriveCommand {
    float linear  = 0.0f;   // [-1, 1], + = forward
    float angular = 0.0f;   // [-1, 1], + = turn left (CCW)

    static DriveCommand halt() { return DriveCommand{0.0f, 0.0f}; }
};
