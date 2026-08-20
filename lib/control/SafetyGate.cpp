#include "SafetyGate.h"
#include "config.h"
#include <cmath>

namespace {
// Ramp `from` toward `to` by at most `step`.
float slew(float from, float to, float step, bool& limited) {
    const float delta = to - from;
    if (std::fabs(delta) <= step) return to;
    limited = true;
    return from + (delta > 0 ? step : -step);
}
}

void SafetyGate::reset() {
    last_ = DriveCommand::halt();
}

SafetyGate::Result SafetyGate::apply(const DriveCommand& desired,
                                     const SensorSnapshot& s,
                                     const ObstacleArbiter::Assessment& obs) {
    Result out;
    DriveCommand want = desired;

    // --- Hard cuts. These zero the output outright, with no ramp: when we stop
    // for a safety reason we stop on this tick, not over the next 300ms. ---
    if (s.estop_engaged) {
        out.reasons |= Estop;
        last_ = DriveCommand::halt();
        out.cmd = last_;
        return out;
    }
    if (s.loop_overrun) {
        out.reasons |= LoopOverrun;
        last_ = DriveCommand::halt();
        out.cmd = last_;
        return out;
    }

    // --- Forward-motion veto.
    //
    // Note this is keyed on the state of the WORLD, not on what was requested.
    // Checking `desired.linear > 0` instead would leave a hole: when the state
    // machine reacts to an obstacle by commanding zero, the slew limiter below
    // would still emit a decaying positive tail for ~0.3s, driving the cart
    // several centimetres further into the thing it just detected.
    //
    // Reverse is deliberately still allowed -- backing away from an obstacle in
    // front is the one motion that always improves the situation.
    const bool veto_forward =
        !obs.any_sensor_ok || obs.level == ObstacleArbiter::Level::Blocked;

    if (veto_forward) {
        out.reasons |= obs.any_sensor_ok ? ObstacleStop : Blind;
        if (want.linear > 0.0f) want.linear = 0.0f;
        if (last_.linear > 0.0f) last_.linear = 0.0f;   // kill the ramp tail too
    } else if (obs.level == ObstacleArbiter::Level::Caution && want.linear > 0.0f) {
        // Scale forward speed down linearly across the caution band.
        const float span = cfg::OBSTACLE_CAUTION_M - cfg::OBSTACLE_STOP_M;
        float frac = span > 0.0f ? (obs.nearest_m - cfg::OBSTACLE_STOP_M) / span : 0.0f;
        frac = frac < 0.0f ? 0.0f : (frac > 1.0f ? 1.0f : frac);
        want.linear *= frac;
        out.reasons |= CautionScaled;
    }

    // --- Slew limit. Protects the gearboxes and the single 18650 from current
    // spikes, and keeps the cart from lurching. It only ever moves the output
    // toward the target, so it can delay motion but never create it. ---
    bool limited = false;
    want.linear  = slew(last_.linear,  want.linear,  cfg::EFFORT_SLEW_PER_TICK, limited);
    want.angular = slew(last_.angular, want.angular, cfg::EFFORT_SLEW_PER_TICK, limited);
    if (limited) out.reasons |= SlewLimited;

    last_ = want;
    out.cmd = want;
    return out;
}
