#pragma once
#include <Arduino.h>
#include "IEncoder.h"

// Quadrature decoding in software, x2 (both edges of channel A). Full x4 would
// double resolution but also double ISR load; at TT-motor speeds the extra
// resolution buys nothing, and cheap encoders bounce enough that fewer edges is
// actually more accurate.
//
// Instances register themselves in a small static table so the ISR trampoline
// can find them -- attachInterrupt cannot take a capturing lambda.
class EncoderHw : public IEncoder {
public:
    EncoderHw(int pin_a, int pin_b, bool inverted = false);

    void begin() override;
    int32_t ticks() const override;
    void reset() override;

    static constexpr int kMaxInstances = 4;

private:
    void handleEdge();
    static void IRAM_ATTR trampoline0();
    static void IRAM_ATTR trampoline1();

    int  pin_a_, pin_b_;
    bool inverted_;
    int  slot_ = -1;
    volatile int32_t ticks_ = 0;

    static EncoderHw* instances_[kMaxInstances];
    static int instance_count_;
};
