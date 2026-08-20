#include "EstopHw.h"

EstopHw::EstopHw(int pin, uint32_t debounce_ms, uint32_t long_press_ms)
    : pin_(pin), debounce_ms_(debounce_ms), long_press_ms_(long_press_ms) {}

void EstopHw::begin() {
    pinMode(pin_, INPUT_PULLUP);
    last_raw_ = stable_pressed_ = (digitalRead(pin_) == LOW);
    last_change_ms_ = millis();

    // If the button is already held at boot, come up stopped. Booting into a
    // ready-to-drive state with the stop pressed would be a nasty surprise.
    if (stable_pressed_) {
        engaged_ = true;
        source_  = "button-at-boot";
    }
}

void EstopHw::poll() {
    const uint32_t now = millis();
    const bool raw = (digitalRead(pin_) == LOW);   // active low

    if (raw != last_raw_) {
        last_raw_ = raw;
        last_change_ms_ = now;
        return;
    }
    if (now - last_change_ms_ < debounce_ms_) return;

    if (raw != stable_pressed_) {
        stable_pressed_ = raw;
        if (stable_pressed_) {
            pressed_since_ = now;
            long_press_used_ = false;
            if (!engaged_) {
                engaged_ = true;
                source_  = "button";
            }
        }
        return;
    }

    // Held down while already stopped: a long press is the physical way to
    // clear the latch, so you can reset the cart without a laptop.
    if (stable_pressed_ && engaged_ && !long_press_used_ &&
        (now - pressed_since_) >= long_press_ms_) {
        long_press_used_ = true;
        engaged_ = false;
        source_  = "cleared-by-long-press";
    }
}

bool EstopHw::engaged() const { return engaged_; }

void EstopHw::engage() {
    if (!engaged_) {
        engaged_ = true;
        source_  = "software";
    }
}

void EstopHw::clear() {
    engaged_ = false;
    source_  = "cleared";
}
