#pragma once
#include <cstdint>
#include "SensorSnapshot.h"
#include "UwbFix.h"
#include "FollowController.h"
#include "ObstacleArbiter.h"
#include "SafetyGate.h"
#include "DiffDriveMixer.h"
#include "Odometry.h"

// Top-level control logic. Platform-free: give it a SensorSnapshot, get back
// wheel efforts. main.cpp does nothing but fill the snapshot in and push the
// result to the motor driver, so everything below can be tested on a laptop.
//
//   BOOT -> IDLE -> ACQUIRING -> FOLLOWING <-> OBSTACLE_AVOID
//                       ^            |
//                       |            v
//                       +------- TAG_LOST -> IDLE
//
//   STOPPED is reachable from every state and leaves only by an explicit
//   operator clear. MANUAL is a test mode, entered from IDLE only.
class CartController {
public:
    enum class State : uint8_t {
        Boot, Idle, Acquiring, Following, ObstacleAvoid, TagLost, Stopped, Manual
    };

    struct Output {
        DriveCommand cmd;            // post-gate
        WheelEfforts wheels;
        State        state = State::Boot;
        uint16_t     gate_reasons = 0;
        bool         stall_suspected = false;
    };

    // --- Operator intent, set from the serial console ---
    void requestFollow();            // IDLE -> ACQUIRING
    void requestIdle();              // anything (except STOPPED) -> IDLE
    void requestManual(const DriveCommand& c);  // IDLE/MANUAL, one tick of drive
    void requestManualExit();

    Output tick(const SensorSnapshot& s);

    State state() const { return state_; }
    static const char* stateName(State s);

    const UwbFix&   fix()      const { return fix_; }
    const Odometry& odometry() const { return odo_; }
    uint32_t avoidAttempts()   const { return avoid_attempts_; }

private:
    enum class AvoidPhase : uint8_t { Hold, Nudge };

    void enter(State s, uint32_t now_ms);
    DriveCommand runAvoid(const SensorSnapshot& s,
                          const ObstacleArbiter::Assessment& obs);

    State    state_          = State::Boot;
    uint32_t state_since_ms_ = 0;
    uint32_t last_tick_ms_   = 0;

    bool     want_follow_    = false;
    DriveCommand manual_cmd_;

    AvoidPhase avoid_phase_    = AvoidPhase::Hold;
    uint32_t   avoid_phase_ms_ = 0;
    uint32_t   avoid_attempts_ = 0;
    ObstacleArbiter::Turn avoid_dir_ = ObstacleArbiter::Turn::None;

    UwbFix           fix_;
    FollowController follow_;
    SafetyGate       gate_;
    Odometry         odo_;
};
