#include "HcSr04Hw.h"
#include "config.h"

HcSr04Hw* HcSr04Hw::instance_ = nullptr;

namespace {
// 343 m/s at 20C, halved for the round trip => metres per microsecond.
constexpr float US_TO_M = 343.0f / 2.0f / 1e6f;
constexpr uint32_t ECHO_TIMEOUT_US = 25000;   // ~4m, past anything we care about
}

HcSr04Hw::HcSr04Hw(int trig_pin, int echo_pin, uint32_t interval_ms)
    : trig_pin_(trig_pin), echo_pin_(echo_pin), interval_ms_(interval_ms) {}

void IRAM_ATTR HcSr04Hw::trampoline() {
    if (instance_) instance_->handleEcho();
}

bool HcSr04Hw::begin() {
    pinMode(trig_pin_, OUTPUT);
    digitalWrite(trig_pin_, LOW);
    pinMode(echo_pin_, INPUT);

    instance_ = this;
    attachInterrupt(digitalPinToInterrupt(echo_pin_), trampoline, CHANGE);
    return true;
}

void IRAM_ATTR HcSr04Hw::handleEcho() {
    const uint32_t now = micros();
    if (digitalRead(echo_pin_)) {
        rise_us_ = now;
    } else if (rise_us_ != 0) {
        width_us_ = now - rise_us_;
        rise_us_  = 0;
        have_echo_ = true;
    }
}

void HcSr04Hw::poll() {
    const uint32_t now_ms = millis();

    if (have_echo_) {
        have_echo_ = false;
        awaiting_echo_ = false;

        const uint32_t w = width_us_;
        const float meters = w * US_TO_M;
        sample_.meters = meters;
        sample_.valid  = (w > 0 && w < ECHO_TIMEOUT_US)
                      && meters >= cfg::SONAR_MIN_VALID_M
                      && meters <= cfg::SONAR_MAX_VALID_M;
        sample_.ts_ms  = now_ms;
    }

    // An echo that never arrived means no return at all -- an open room, or a
    // surface angled away from us. Either way we know nothing, so the sample
    // becomes invalid rather than silently keeping the last good reading.
    if (awaiting_echo_ && (now_ms - last_trigger_ms_) > (ECHO_TIMEOUT_US / 1000 + 5)) {
        awaiting_echo_ = false;
        sample_.valid  = false;
        sample_.ts_ms  = now_ms;
    }

    if (!awaiting_echo_ && (now_ms - last_trigger_ms_) >= interval_ms_) {
        // 10us trigger pulse. This is the only blocking part, and it is short
        // enough not to matter.
        digitalWrite(trig_pin_, HIGH);
        delayMicroseconds(10);
        digitalWrite(trig_pin_, LOW);
        last_trigger_ms_ = now_ms;
        awaiting_echo_ = true;
    }
}
