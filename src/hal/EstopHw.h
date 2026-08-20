#pragma once
#include <Arduino.h>
#include "IEstop.h"

// Software E-stop: a momentary button to GND, plus a software engage() path so
// the serial console, a watchdog, or any fault handler can trip it.
//
// It LATCHES. Releasing the button does not release the stop -- that takes an
// explicit clear() (serial "resume", or a long-press). A cart that restarts
// when you let go of the stop button is worse than no stop button.
//
// This is the second layer. The first is the panel-mount cutoff switch in the
// motor power path, which is not visible to firmware at all and keeps working
// if the ESP32 has crashed or is running garbage.
class EstopHw : public IEstop {
public:
    explicit EstopHw(int pin, uint32_t debounce_ms = 30,
                     uint32_t long_press_ms = 1500);

    void begin() override;
    void poll() override;
    bool engaged() const override;
    void engage() override;
    void clear() override;

    // What tripped it -- shown in the serial status line.
    const char* source() const { return source_; }

private:
    int      pin_;
    uint32_t debounce_ms_;
    uint32_t long_press_ms_;

    bool     engaged_        = false;
    const char* source_      = "none";
    bool     stable_pressed_ = false;
    bool     last_raw_       = false;
    uint32_t last_change_ms_ = 0;
    uint32_t pressed_since_  = 0;
    bool     long_press_used_ = false;
};
