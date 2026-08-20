#pragma once
#include "SensorSnapshot.h"
#include "ObstacleArbiter.h"

// The last thing between control logic and the motors. Its guarantee: the
// output never exceeds max(|requested|, |previous output|) and never flips a
// command's sign, so this stage can delay or suppress motion but never create
// or redirect it. A bug anywhere upstream -- state machine, PID, mixer --
// cannot produce motion this stage would have blocked.
//
// The "previous output" term is the slew limiter's ramp: while decelerating,
// output legitimately lags behind a smaller request. Safety stops bypass the
// ramp entirely, so that lag never applies to them.
//
// Every trip reason is reported so the serial console can tell you why the
// cart is refusing to move, which is otherwise a miserable thing to debug.
class SafetyGate {
public:
    enum Reason : uint16_t {
        None          = 0,
        Estop         = 1 << 0,
        LoopOverrun   = 1 << 1,
        ObstacleStop  = 1 << 2,
        Blind         = 1 << 3,
        SlewLimited   = 1 << 4,
        CautionScaled = 1 << 5,
    };

    struct Result {
        DriveCommand cmd;
        uint16_t     reasons = None;
        bool blocked() const {
            return (reasons & (Estop | LoopOverrun | ObstacleStop | Blind)) != 0;
        }
    };

    void reset();

    Result apply(const DriveCommand& desired,
                 const SensorSnapshot& s,
                 const ObstacleArbiter::Assessment& obs);

private:
    DriveCommand last_;
};
