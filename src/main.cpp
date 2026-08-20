#include <Arduino.h>
#include <Wire.h>

#include "pins.h"
#include "config.h"
#include "CartController.h"
#include "SerialConsole.h"

#include "hal/MotorDriverHw.h"
#include "hal/EncoderHw.h"
#include "hal/EstopHw.h"
#include "hal/Vl53l0xHw.h"
#include "hal/HcSr04Hw.h"
#include "hal/Mpu6050Hw.h"
#include "hal/UwbHw.h"

// ---------------------------------------------------------------------------
// Composition root. This file wires concrete drivers to the control logic and
// runs the scheduler. It contains no decisions about how the cart behaves --
// that all lives in lib/control, where it can be tested without hardware.
// ---------------------------------------------------------------------------

// Change this one line when the motor driver board is chosen.
static MotorDriverHw motors(
    MotorDriverHw::Style::PwmEnable,
    { pins::MOTOR_L_A, pins::MOTOR_L_B, pins::MOTOR_L_PWM, false },
    { pins::MOTOR_R_A, pins::MOTOR_R_B, pins::MOTOR_R_PWM, false },
    pins::MOTOR_STBY);

static EncoderHw enc_left (pins::ENC_L_A, pins::ENC_L_B, false);
static EncoderHw enc_right(pins::ENC_R_A, pins::ENC_R_B, true);   // mirrored side

static EstopHw     estop(pins::ESTOP_BUTTON);
static Vl53l0xPair tof(pins::TOF_L_XSHUT, pins::TOF_R_XSHUT);
static HcSr04Hw    sonar(pins::SONAR_TRIG, pins::SONAR_ECHO);
static Mpu6050Hw   imu;

// Swap for a real DW3000 driver once the module is chosen. Until then the
// injected double lets the entire follow loop be exercised over USB.
static UwbSerialInjected uwb;

static CartController controller;
static SerialConsole  console(controller, estop, uwb);

static uint32_t next_tick_ms = 0;
static bool     overrun_flag = false;
static bool     motors_latched_off = false;

static void buildSnapshot(SensorSnapshot& s) {
    s.now_ms = millis();

    s.tof_left  = tof.left();
    s.tof_right = tof.right();
    s.sonar     = sonar.read();
    s.uwb       = uwb.read();
    s.imu       = imu.read();

    s.enc_left_ticks  = enc_left.ticks();
    s.enc_right_ticks = enc_right.ticks();

    s.estop_engaged = estop.engaged();
    s.loop_overrun  = overrun_flag;
}

void setup() {
    Serial.begin(115200);
    delay(200);

    // E-stop first, before anything can move. If the button is already held we
    // come up latched, and the motor driver stays in standby.
    estop.begin();
    motors.begin();
    if (estop.engaged()) {
        motors.emergencyStop();
        motors_latched_off = true;
    }

    enc_left.begin();
    enc_right.begin();

    Wire.begin(pins::I2C_SDA, pins::I2C_SCL);
    Wire.setClock(400000);

    // The VL53L0X pair must be brought up before anything else uses the bus --
    // both ship at address 0x29 and collide until they are reassigned.
    if (!tof.begin()) {
        Serial.printf("WARN: ToF bring-up incomplete (left=%s right=%s)\n",
                      tof.leftOk() ? "ok" : "FAIL", tof.rightOk() ? "ok" : "FAIL");
    }
    if (!imu.begin())   Serial.println(F("WARN: MPU6050 not responding"));
    if (!sonar.begin()) Serial.println(F("WARN: HC-SR04 init failed"));
    if (!uwb.begin())   Serial.println(F("WARN: UWB unavailable -- follow will not engage"));

    Serial.println(F("hold still ~1.5s: calibrating gyro bias"));

    console.begin();
    next_tick_ms = millis();
}

void loop() {
    // Sensors are polled as fast as the loop runs; each driver rate-limits
    // itself internally. Nothing here blocks for more than a few microseconds.
    tof.poll();
    sonar.poll();
    imu.poll();
    uwb.poll();
    estop.poll();
    console.poll();

    const uint32_t now = millis();
    if (static_cast<int32_t>(now - next_tick_ms) < 0) return;

    // Overrun: we missed the deadline by more than the allowance, so the sensor
    // data feeding this tick is older than the control logic assumes. Flag it;
    // SafetyGate turns the flag into a stop.
    overrun_flag = (now - next_tick_ms) > (cfg::LOOP_OVERRUN_MS - cfg::CONTROL_PERIOD_MS);

    // Schedule from the previous deadline, not from now, so the loop does not
    // drift. If we have fallen far behind, resynchronise rather than trying to
    // catch up with a burst of back-to-back ticks.
    next_tick_ms += cfg::CONTROL_PERIOD_MS;
    if (static_cast<int32_t>(now - next_tick_ms) > 0) next_tick_ms = now + cfg::CONTROL_PERIOD_MS;

    SensorSnapshot snap;
    buildSnapshot(snap);

    const CartController::Output out = controller.tick(snap);
    console.observe(snap, out);

    // The motor driver has its own latch, independent of the controller state
    // machine: even if the controller had a bug that commanded motion while
    // stopped, the driver is in standby and physically cannot deliver it.
    if (out.state == CartController::State::Stopped) {
        if (!motors_latched_off) {
            motors.emergencyStop();
            motors_latched_off = true;
        }
    } else {
        if (motors_latched_off) {
            motors.resumeAfterEmergency();
            motors_latched_off = false;
        }
        motors.setEffort(out.wheels.left, out.wheels.right);
    }
}
