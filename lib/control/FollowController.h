#pragma once
#include <cstdint>
#include "SensorSnapshot.h"
#include "UwbFix.h"

// Closed-loop distance hold + bearing hold. Produces a DriveCommand; knows
// nothing about states, obstacles or safety -- those wrap around it.
class FollowController {
public:
    void reset();

    // dt_s is passed in rather than derived so tests can step time exactly.
    DriveCommand update(const UwbFix& fix, float dt_s);

    float lastError() const { return last_error_; }

private:
    float integral_   = 0.0f;
    float last_error_ = 0.0f;
    bool  seeded_     = false;
};
