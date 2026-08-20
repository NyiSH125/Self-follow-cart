#pragma once
#include "SensorSnapshot.h"

struct WheelEfforts {
    float left  = 0.0f;
    float right = 0.0f;
};

// (linear, angular) -> per-wheel effort, plus the two things that always bite
// on cheap TT motors: a deadzone below which they stall and hum, and the need
// to scale (not clip) when the mix overflows, so turns keep their shape.
class DiffDriveMixer {
public:
    static WheelEfforts mix(const DriveCommand& cmd);
};
