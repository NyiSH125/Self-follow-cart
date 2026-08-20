#include "DiffDriveMixer.h"
#include "config.h"
#include <cmath>

WheelEfforts DiffDriveMixer::mix(const DriveCommand& cmd) {
    WheelEfforts w;
    // + angular = turn left = left wheel slower.
    w.left  = cmd.linear - cmd.angular;
    w.right = cmd.linear + cmd.angular;

    // Scale rather than clip: clipping a saturated turn silently converts it
    // into a straight line, which is exactly the wrong failure during avoidance.
    const float peak = std::fmax(std::fabs(w.left), std::fabs(w.right));
    if (peak > 1.0f) {
        w.left  /= peak;
        w.right /= peak;
    }

    // Deadzone: anything below MIN_MOVE_EFFORT produces no motion, just current
    // draw and noise. Snap it to zero, and lift genuine-but-small commands up
    // to the threshold so slow corrections still actually happen.
    auto deadzone = [](float v) -> float {
        const float mag = std::fabs(v);
        if (mag < 0.02f) return 0.0f;
        if (mag < cfg::MIN_MOVE_EFFORT) return (v > 0 ? 1.0f : -1.0f) * cfg::MIN_MOVE_EFFORT;
        return v;
    };
    w.left  = deadzone(w.left);
    w.right = deadzone(w.right);
    return w;
}
