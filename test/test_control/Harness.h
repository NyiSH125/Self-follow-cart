#pragma once
#include <cstdint>
#include "SensorSnapshot.h"
#include "CartController.h"
#include "config.h"

// Simulation harness for the control logic. No Arduino, no hardware, no real
// time -- the clock is just a number we increment, so a 3-second timeout test
// runs instantly and deterministically.

class Sim {
public:
    SensorSnapshot snap;
    CartController ctrl;
    CartController::Output last;

    Sim() {
        snap.now_ms = 1000;   // start away from 0 so ts==0 still means "never"
        clearPath();
        setTag(1.5f, 1.5f);
    }

    // --- world setup -------------------------------------------------------

    void clearPath() { setRanges(1.0f, 1.0f, 1.5f); }

    void setRanges(float tof_l, float tof_r, float sonar_m) {
        snap.tof_left  = { tof_l,   true, snap.now_ms };
        snap.tof_right = { tof_r,   true, snap.now_ms };
        snap.sonar     = { sonar_m, true, snap.now_ms };
    }

    // Blind: every range sensor invalid.
    void blind() {
        snap.tof_left  = { 0.0f, false, snap.now_ms };
        snap.tof_right = { 0.0f, false, snap.now_ms };
        snap.sonar     = { 0.0f, false, snap.now_ms };
    }

    // Place the tag by the two anchor ranges directly.
    void setTag(float range_a, float range_b) {
        snap.uwb = { range_a, range_b, true, true, snap.now_ms };
    }

    // Place the tag at a distance dead ahead (equal ranges => bearing 0).
    void setTagAhead(float range_m) { setTag(range_m, range_m); }

    void tagSilent() { snap.uwb.valid_a = snap.uwb.valid_b = false; }

    void setEstop(bool on) { snap.estop_engaged = on; }

    // --- running -----------------------------------------------------------

    // Advance one control tick. Sensor timestamps are refreshed for whichever
    // sensors are currently "reporting", so stale-data tests work by simply
    // not calling the setter.
    CartController::Output step(uint32_t dt_ms = cfg::CONTROL_PERIOD_MS) {
        snap.now_ms += dt_ms;
        refreshFresh();
        last = ctrl.tick(snap);
        return last;
    }

    CartController::Output run(int ticks, uint32_t dt_ms = cfg::CONTROL_PERIOD_MS) {
        for (int i = 0; i < ticks; ++i) step(dt_ms);
        return last;
    }

    // Advance time WITHOUT refreshing any sensor timestamps -- simulates the
    // sensors going quiet while the loop keeps running.
    CartController::Output runSilent(int ticks, uint32_t dt_ms = cfg::CONTROL_PERIOD_MS) {
        for (int i = 0; i < ticks; ++i) {
            snap.now_ms += dt_ms;
            last = ctrl.tick(snap);
        }
        return last;
    }

    CartController::State state() const { return last.state; }
    float linear()  const { return last.cmd.linear; }
    float angular() const { return last.cmd.angular; }

private:
    void refreshFresh() {
        if (snap.tof_left.valid)  snap.tof_left.ts_ms  = snap.now_ms;
        if (snap.tof_right.valid) snap.tof_right.ts_ms = snap.now_ms;
        if (snap.sonar.valid)     snap.sonar.ts_ms     = snap.now_ms;
        if (snap.uwb.anyValid())  snap.uwb.ts_ms       = snap.now_ms;
        if (snap.imu.valid)       snap.imu.ts_ms       = snap.now_ms;
    }
};

// Drive the sim from IDLE into steady-state FOLLOWING at the given range.
inline void bringUpFollowing(Sim& sim, float range_m = 1.5f) {
    sim.clearPath();
    sim.setTagAhead(range_m);
    sim.ctrl.requestFollow();
    sim.run(20);
}
