#include "CartController.h"
#include "config.h"

const char* CartController::stateName(State s) {
    switch (s) {
        case State::Boot:          return "BOOT";
        case State::Idle:          return "IDLE";
        case State::Acquiring:     return "ACQUIRING";
        case State::Following:     return "FOLLOWING";
        case State::ObstacleAvoid: return "OBSTACLE_AVOID";
        case State::TagLost:       return "TAG_LOST";
        case State::Stopped:       return "STOPPED";
        case State::Manual:        return "MANUAL";
    }
    return "?";
}

void CartController::enter(State s, uint32_t now_ms) {
    if (state_ == s) return;
    state_ = s;
    state_since_ms_ = now_ms;

    switch (s) {
        case State::Acquiring:
            fix_.reset();
            follow_.reset();
            break;
        case State::Following:
            follow_.reset();          // a stale integrator would cause a lurch
            avoid_attempts_ = 0;
            break;
        case State::ObstacleAvoid:
            avoid_phase_ = AvoidPhase::Hold;
            avoid_phase_ms_ = now_ms;
            break;
        case State::Idle:
            // Note: entering IDLE does NOT clear want_follow_. Every path that
            // means "give up" clears it explicitly; clearing it here would also
            // swallow a follow request made before the first tick, when the
            // controller still passes through BOOT -> IDLE.
            follow_.reset();
            manual_cmd_ = DriveCommand::halt();
            break;
        case State::Stopped:
            // STOPPED does clear it, deliberately: releasing the E-stop must
            // never hand control back to a follow request from before the stop.
            follow_.reset();
            want_follow_ = false;
            manual_cmd_ = DriveCommand::halt();
            break;
        default:
            break;
    }
}

void CartController::requestFollow()     { want_follow_ = true; }
void CartController::requestIdle()       { want_follow_ = false; manual_cmd_ = DriveCommand::halt(); }
void CartController::requestManualExit() { manual_cmd_ = DriveCommand::halt(); }

void CartController::requestManual(const DriveCommand& c) {
    // Manual drive is a bench-test affordance, not a driving mode. It is only
    // honoured from IDLE/MANUAL so it can never fight the follow loop, and it
    // still passes through SafetyGate like everything else.
    if (state_ == State::Idle || state_ == State::Manual) {
        manual_cmd_ = c;
    }
}

DriveCommand CartController::runAvoid(const SensorSnapshot& s,
                                      const ObstacleArbiter::Assessment& obs) {
    DriveCommand cmd;
    const uint32_t in_phase = s.now_ms - avoid_phase_ms_;

    if (avoid_phase_ == AvoidPhase::Hold) {
        // Sit still. ToF and sonar readings taken while moving are unreliable,
        // so we let them settle before committing to a direction.
        if (in_phase >= cfg::AVOID_HOLD_MS) {
            // Pick the escape direction once, at the end of the hold, and stick
            // with it. Re-deciding every tick makes the cart oscillate in place.
            avoid_dir_ = obs.escape;
            if (avoid_dir_ == ObstacleArbiter::Turn::None) {
                // No opinion from the sensors -- alternate by attempt count so a
                // repeated failure sweeps both ways instead of retrying the
                // identical manoeuvre.
                avoid_dir_ = (avoid_attempts_ % 2 == 0)
                           ? ObstacleArbiter::Turn::Left
                           : ObstacleArbiter::Turn::Right;
            }
            avoid_phase_ = AvoidPhase::Nudge;
            avoid_phase_ms_ = s.now_ms;
        }
        return cmd;   // zero
    }

    // Nudge: rotate in place toward the freer side. AVOID_NUDGE_LINEAR is 0 by
    // default -- turning without translating cannot close distance on anything.
    cmd.linear  = cfg::AVOID_NUDGE_LINEAR;
    cmd.angular = (avoid_dir_ == ObstacleArbiter::Turn::Left)
                ? cfg::AVOID_NUDGE_ANGULAR : -cfg::AVOID_NUDGE_ANGULAR;

    if (in_phase >= cfg::AVOID_NUDGE_MS) {
        avoid_attempts_++;
        avoid_phase_ = AvoidPhase::Hold;
        avoid_phase_ms_ = s.now_ms;
    }
    return cmd;
}

CartController::Output CartController::tick(const SensorSnapshot& s) {
    Output out;

    const float dt_s = (last_tick_ms_ == 0 || s.now_ms <= last_tick_ms_)
                     ? (cfg::CONTROL_PERIOD_MS / 1000.0f)
                     : (s.now_ms - last_tick_ms_) / 1000.0f;
    last_tick_ms_ = s.now_ms;

    odo_.update(s);
    fix_.update(s.uwb, s.now_ms);
    const ObstacleArbiter::Assessment obs = ObstacleArbiter::assess(s);

    // --- E-stop is evaluated before anything else can express an opinion.
    // Nothing below this point can talk us out of STOPPED. ---
    if (s.estop_engaged) {
        enter(State::Stopped, s.now_ms);
    } else if (state_ == State::Stopped) {
        // The E-stop input has cleared, which (because IEstop latches) can only
        // have happened through deliberate operator action. Come back up in
        // IDLE -- never straight back into FOLLOWING.
        enter(State::Idle, s.now_ms);
    } else if (state_ == State::Boot) {
        enter(State::Idle, s.now_ms);
    }

    DriveCommand desired;

    switch (state_) {
        case State::Stopped:
            desired = DriveCommand::halt();
            break;

        case State::Idle:
            if (want_follow_) {
                enter(State::Acquiring, s.now_ms);
            } else if (manual_cmd_.linear != 0.0f || manual_cmd_.angular != 0.0f) {
                enter(State::Manual, s.now_ms);
                desired = manual_cmd_;
            }
            break;

        case State::Manual:
            desired = manual_cmd_;
            if (want_follow_) {
                enter(State::Acquiring, s.now_ms);
                desired = DriveCommand::halt();
            } else if (desired.linear == 0.0f && desired.angular == 0.0f) {
                enter(State::Idle, s.now_ms);
            }
            break;

        case State::Acquiring:
            // Stand still until we have a fix we actually believe. Moving on a
            // single lucky reading is how you end up following a reflection.
            if (!want_follow_) {
                enter(State::Idle, s.now_ms);
            } else if (fix_.goodFixStreak() >= cfg::TAG_ACQUIRE_HITS) {
                enter(State::Following, s.now_ms);
            }
            break;

        case State::Following: {
            if (!want_follow_) { enter(State::Idle, s.now_ms); break; }

            const bool fix_stale =
                !isFresh(fix_.lastFixMs(), s.now_ms, cfg::TAG_LOST_MS);
            if (fix_stale || !fix_.haveRange()) {
                enter(State::TagLost, s.now_ms);
                break;
            }
            if (obs.level == ObstacleArbiter::Level::Blocked) {
                enter(State::ObstacleAvoid, s.now_ms);
                break;
            }
            desired = follow_.update(fix_, dt_s);
            break;
        }

        case State::ObstacleAvoid: {
            if (!want_follow_) { enter(State::Idle, s.now_ms); break; }

            if (!isFresh(fix_.lastFixMs(), s.now_ms, cfg::TAG_LOST_MS)) {
                enter(State::TagLost, s.now_ms);
                break;
            }
            if (avoid_attempts_ >= cfg::AVOID_MAX_ATTEMPTS) {
                // Four manoeuvres and still blocked. Stop asking -- a cart that
                // keeps trying is a cart grinding against a chair leg.
                want_follow_ = false;
                enter(State::Idle, s.now_ms);
                break;
            }
            if (obs.level == ObstacleArbiter::Level::Clear &&
                avoid_phase_ == AvoidPhase::Hold) {
                enter(State::Following, s.now_ms);
                break;
            }
            desired = runAvoid(s, obs);
            break;
        }

        case State::TagLost: {
            // Controlled stop, then wait. If the tag comes back with a credible
            // streak we resume; otherwise give up rather than sit there powered
            // and hopeful.
            desired = DriveCommand::halt();
            if (!want_follow_) { enter(State::Idle, s.now_ms); break; }

            if (fix_.haveRange() &&
                isFresh(fix_.lastFixMs(), s.now_ms, cfg::UWB_STALE_MS) &&
                fix_.goodFixStreak() >= cfg::TAG_ACQUIRE_HITS) {
                enter(State::Following, s.now_ms);
            } else if (s.now_ms - state_since_ms_ >= cfg::TAG_REACQUIRE_MS) {
                want_follow_ = false;
                enter(State::Idle, s.now_ms);
            }
            break;
        }

        case State::Boot:
            break;
    }

    const SafetyGate::Result gated = gate_.apply(desired, s, obs);

    out.cmd             = gated.cmd;
    out.gate_reasons    = gated.reasons;
    out.wheels          = DiffDriveMixer::mix(gated.cmd);
    out.state           = state_;
    out.stall_suspected = odo_.stalled(gated.cmd);
    return out;
}
