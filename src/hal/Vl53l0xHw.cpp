#include "Vl53l0xHw.h"
#include "config.h"

namespace {
constexpr uint32_t POLL_INTERVAL_MS = 33;   // ~30 Hz, matches default timing budget
constexpr uint16_t OUT_OF_RANGE_MM  = 8190; // what the chip reports on no return
}

Vl53l0xPair::Vl53l0xPair(int xshut_left, int xshut_right,
                         uint8_t addr_left, uint8_t addr_right)
    : xshut_left_(xshut_left), xshut_right_(xshut_right),
      addr_left_(addr_left), addr_right_(addr_right) {}

bool Vl53l0xPair::bringUp(Adafruit_VL53L0X& dev, int xshut_pin, uint8_t addr) {
    pinMode(xshut_pin, INPUT);     // release reset (breakout pulls it high)
    delay(10);                     // datasheet boot time is ~1.2ms; be generous
    if (!dev.begin(addr)) return false;
    dev.startRangeContinuous(POLL_INTERVAL_MS);
    return true;
}

bool Vl53l0xPair::begin() {
    // Both into reset first, so neither answers at 0x29 while we work.
    pinMode(xshut_left_,  OUTPUT); digitalWrite(xshut_left_,  LOW);
    pinMode(xshut_right_, OUTPUT); digitalWrite(xshut_right_, LOW);
    delay(20);

    left_ok_  = bringUp(dev_left_,  xshut_left_,  addr_left_);
    right_ok_ = bringUp(dev_right_, xshut_right_, addr_right_);
    return left_ok_ && right_ok_;
}

void Vl53l0xPair::readOne(Adafruit_VL53L0X& dev, bool ok, RangeSample& out) {
    if (!ok) { out.valid = false; return; }
    if (!dev.isRangeComplete()) return;      // keep the previous sample and its
                                             // timestamp, so staleness is honest

    const uint16_t mm = dev.readRangeResult();
    const float meters = mm / 1000.0f;

    // The chip signals "nothing there" with a huge value rather than an error.
    // Treating that as a real 8-metre reading would make the cart think a wall
    // is far away when in fact it saw nothing at all.
    const bool plausible = mm > 0 && mm < OUT_OF_RANGE_MM
                        && meters <= cfg::TOF_MAX_VALID_M;

    out.meters = meters;
    out.valid  = plausible;
    out.ts_ms  = millis();
}

void Vl53l0xPair::poll() {
    const uint32_t now = millis();
    if (now - last_poll_ms_ < POLL_INTERVAL_MS) return;
    last_poll_ms_ = now;

    readOne(dev_left_,  left_ok_,  left_sample_);
    readOne(dev_right_, right_ok_, right_sample_);
}
