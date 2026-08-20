#include "EncoderHw.h"

EncoderHw* EncoderHw::instances_[EncoderHw::kMaxInstances] = {nullptr};
int EncoderHw::instance_count_ = 0;

EncoderHw::EncoderHw(int pin_a, int pin_b, bool inverted)
    : pin_a_(pin_a), pin_b_(pin_b), inverted_(inverted) {}

void IRAM_ATTR EncoderHw::trampoline0() {
    if (instances_[0]) instances_[0]->handleEdge();
}
void IRAM_ATTR EncoderHw::trampoline1() {
    if (instances_[1]) instances_[1]->handleEdge();
}

void EncoderHw::begin() {
    // GPIO 34-39 are input-only with no internal pullups. If your encoder
    // module lacks its own pullups, either add 10k externally or move these to
    // a pin below 34.
    pinMode(pin_a_, INPUT_PULLUP);
    pinMode(pin_b_, INPUT_PULLUP);

    if (instance_count_ >= kMaxInstances) return;
    slot_ = instance_count_++;
    instances_[slot_] = this;

    switch (slot_) {
        case 0: attachInterrupt(digitalPinToInterrupt(pin_a_), trampoline0, CHANGE); break;
        case 1: attachInterrupt(digitalPinToInterrupt(pin_a_), trampoline1, CHANGE); break;
        default: break;   // add a trampoline if you ever add a third encoder
    }
}

void IRAM_ATTR EncoderHw::handleEdge() {
    // On an A edge, B tells us the direction: if A and B differ, we are turning
    // one way; if they match, the other.
    const bool a = digitalRead(pin_a_);
    const bool b = digitalRead(pin_b_);
    const int step = (a == b) ? 1 : -1;
    ticks_ += inverted_ ? -step : step;
}

int32_t EncoderHw::ticks() const {
    // 32-bit reads are atomic on the ESP32, so no critical section is needed.
    return ticks_;
}

void EncoderHw::reset() {
    ticks_ = 0;
}
