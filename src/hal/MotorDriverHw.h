#pragma once
#include <Arduino.h>
#include "IMotorDriver.h"

// One implementation covering the three common small-cart driver boards, since
// the board is not chosen yet. Pick the wiring style at construction; nothing
// above this file changes when you swap boards.
//
//   PwmEnable  : L298N / L293D  -- IN1, IN2 (direction) + ENA (PWM)
//   PwmPwm     : Cytron MDD3A, MX1508, DRV8833 -- PWM on whichever pin leads
//   DirPwmStby : TB6612FNG -- AIN1, AIN2 + PWMA, plus a shared STBY line
//
// See docs/HARDWARE_UNKNOWNS.md #3.
class MotorDriverHw : public IMotorDriver {
public:
    enum class Style { PwmEnable, PwmPwm, DirPwmStby };

    struct Wiring {
        int a   = -1;   // IN1 / AIN1 / PWM-forward
        int b   = -1;   // IN2 / AIN2 / PWM-reverse
        int pwm = -1;   // ENA / PWMA. Unused (-1) for PwmPwm.
        bool inverted = false;   // flip if a wheel runs backwards once wired
    };

    MotorDriverHw(Style style, Wiring left, Wiring right, int stby_pin = -1);

    void begin() override;
    void setEffort(float left, float right) override;
    void stop() override;
    void emergencyStop() override;

    // emergencyStop() latches the driver off. Coming back requires this, which
    // main.cpp calls only once the controller has left STOPPED -- so recovery
    // is always an explicit decision, never a side effect of the next command.
    void resumeAfterEmergency();

private:
    void applyOne(const Wiring& w, float effort, int ch_a, int ch_b, int ch_pwm);
    void writePwm(int channel, int pin, float duty);

    Style   style_;
    Wiring  left_, right_;
    int     stby_pin_;
    bool    enabled_ = false;
};
