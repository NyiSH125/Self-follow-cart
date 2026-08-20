#pragma once
#include <Arduino.h>
#include "IRangeSensor.h"

// Non-blocking HC-SR04.
//
// The usual pulseIn() approach blocks for up to ~23ms waiting for the echo --
// more than a whole control tick at 50 Hz, during which the cart is driving
// with stale sensor data and no ability to react. So instead: fire the trigger,
// timestamp the echo edges in an ISR, and collect the result on a later tick.
//
// WIRING: the echo pin outputs 5V. Feed it through a divider (1k / 2k) or a
// level shifter before the ESP32, which is not 5V tolerant.
class HcSr04Hw : public IRangeSensor {
public:
    HcSr04Hw(int trig_pin, int echo_pin, uint32_t interval_ms = 60);

    bool begin() override;
    void poll() override;
    RangeSample read() const override { return sample_; }

private:
    void handleEcho();
    static void IRAM_ATTR trampoline();

    int      trig_pin_, echo_pin_;
    uint32_t interval_ms_;
    uint32_t last_trigger_ms_ = 0;
    bool     awaiting_echo_   = false;
    RangeSample sample_;

    volatile uint32_t rise_us_  = 0;
    volatile uint32_t width_us_ = 0;
    volatile bool     have_echo_ = false;

    static HcSr04Hw* instance_;
};
