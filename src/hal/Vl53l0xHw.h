#pragma once
#include <Arduino.h>
#include <Adafruit_VL53L0X.h>
#include "IRangeSensor.h"

// Every VL53L0X powers up at I2C address 0x29, so two of them on one bus
// collide. The fix, and the reason there is no multiplexer in the BOM:
//
//   1. hold both in reset via XSHUT (drive LOW)
//   2. release one, reassign it to a new address
//   3. release the second, which is now alone at 0x29
//
// The address change is volatile -- it is lost on power cycle, so this dance
// has to happen on every boot, in this order, before anything else touches
// the bus.
//
// XSHUT is not 5V tolerant and the pin is internally pulled up on most
// breakouts; drive it LOW to reset and set the pin to INPUT (not HIGH) to
// release, or you risk back-driving the sensor.
class Vl53l0xPair {
public:
    Vl53l0xPair(int xshut_left, int xshut_right,
                uint8_t addr_left = 0x30, uint8_t addr_right = 0x31);

    // Returns true only if BOTH came up. A single working sensor is still
    // usable -- check leftOk()/rightOk() -- but the caller should know.
    bool begin();

    void poll();

    RangeSample left()  const { return left_sample_; }
    RangeSample right() const { return right_sample_; }
    bool leftOk()  const { return left_ok_; }
    bool rightOk() const { return right_ok_; }

private:
    bool bringUp(Adafruit_VL53L0X& dev, int xshut_pin, uint8_t addr);
    void readOne(Adafruit_VL53L0X& dev, bool ok, RangeSample& out);

    Adafruit_VL53L0X dev_left_, dev_right_;
    int     xshut_left_, xshut_right_;
    uint8_t addr_left_,  addr_right_;
    bool    left_ok_ = false, right_ok_ = false;
    RangeSample left_sample_, right_sample_;
    uint32_t last_poll_ms_ = 0;
};

// Thin IRangeSensor view onto one half of the pair, so the rest of the system
// sees two independent sensors and never learns they share a bus.
class Vl53l0xChannel : public IRangeSensor {
public:
    enum class Which { Left, Right };
    Vl53l0xChannel(Vl53l0xPair& pair, Which which) : pair_(pair), which_(which) {}

    bool begin() override { return true; }   // the pair owns bring-up
    void poll() override  { }                // the pair owns polling
    RangeSample read() const override {
        return which_ == Which::Left ? pair_.left() : pair_.right();
    }

private:
    Vl53l0xPair& pair_;
    Which which_;
};
