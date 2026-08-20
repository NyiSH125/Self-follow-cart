#pragma once
#include <Arduino.h>
#include "CartController.h"
#include "hal/EstopHw.h"
#include "hal/UwbHw.h"

// USB serial command interface. Two jobs:
//   * drive the motors before anything else is wired, so the drivetrain can be
//     verified in isolation (stage a of the build order)
//   * inject fake UWB ranges, so the whole follow loop can be exercised on a
//     desk with no UWB hardware
//
// Parsing is deliberately dumb -- line-based, space-separated, no state. The
// console must never be able to wedge the control loop.
class SerialConsole {
public:
    SerialConsole(CartController& ctrl, EstopHw& estop, UwbSerialInjected& uwb)
        : ctrl_(ctrl), estop_(estop), uwb_(uwb) {}

    void begin();

    // Call every loop iteration. Reads at most one line per call.
    void poll();

    // Snapshot of the last tick, for `status`.
    void observe(const SensorSnapshot& s, const CartController::Output& o) {
        last_snap_ = s;
        last_out_  = o;
    }

    bool telemetryOn() const { return telemetry_; }
    void printTelemetry();

private:
    void handleLine(char* line);
    void printHelp();
    void printStatus();
    void printSensors();

    CartController&    ctrl_;
    EstopHw&           estop_;
    UwbSerialInjected& uwb_;

    char     buf_[64];
    uint8_t  len_ = 0;
    bool     telemetry_ = false;
    uint32_t last_telemetry_ms_ = 0;

    SensorSnapshot           last_snap_;
    CartController::Output   last_out_;
};
