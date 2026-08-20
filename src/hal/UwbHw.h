#pragma once
#include <Arduino.h>
#include "IUwbLocalizer.h"

// ===========================================================================
// UWB -- NOT IMPLEMENTED AGAINST REAL SILICON YET, ON PURPOSE.
//
// The module is not chosen (docs/HARDWARE_UNKNOWNS.md #1), and the DW3000 API
// differs enough between vendors that writing to the wrong one would be worse
// than writing nothing. The available options split roughly three ways:
//
//   * Makerfabs / Ai-Thinker "ESP32 UWB" boards: the DW3000 is wired to an
//     onboard ESP32, so each anchor is its own MCU and the cart's ESP32 talks
//     to them over UART/ESP-NOW rather than SPI. That changes the transport,
//     not this interface.
//   * Qorvo DWM3000EVB shields: raw SPI to the DW3000, driven by Qorvo's
//     driver. Fits the SPI pins in pins.h directly.
//   * A PDoA/AoA-capable board: gives real bearing, at which point UwbFix
//     should use setBearingDirect() and the two-anchor geometry is unused.
//
// Whichever lands, only this file changes. Everything above it consumes
// UwbSample, and UwbFix owns the range-to-bearing maths.
// ===========================================================================

// Placeholder: reports nothing, always. The cart therefore never leaves
// ACQUIRING when this is installed -- which is the correct behaviour for a
// robot with no way to find its user, and is exactly what you want on the
// bench while the rest of the firmware is brought up.
class UwbStub : public IUwbLocalizer {
public:
    bool begin() override { return false; }
    void poll() override {}
    UwbSample read() const override { return UwbSample{}; }
};

// Bench-test double: ranges are injected over the serial console with
// `uwb <range_a> <range_b>`. Lets the full follow loop, including obstacle
// reaction and tag-loss handling, be driven on a desk with no UWB hardware
// present at all.
class UwbSerialInjected : public IUwbLocalizer {
public:
    bool begin() override { return true; }

    void poll() override {
        // Injected ranges go stale like real ones would, so a console that
        // stops sending reproduces a genuine tag loss rather than freezing the
        // last value forever.
        if (sample_.anyValid() && (millis() - sample_.ts_ms) > hold_ms_) {
            sample_.valid_a = sample_.valid_b = false;
        }
    }

    UwbSample read() const override { return sample_; }

    void inject(float range_a, float range_b) {
        sample_.range_a_m = range_a;
        sample_.range_b_m = range_b;
        sample_.valid_a = sample_.valid_b = true;
        sample_.ts_ms = millis();
    }

    void drop() { sample_.valid_a = sample_.valid_b = false; }

private:
    UwbSample sample_;
    uint32_t  hold_ms_ = 750;
};
