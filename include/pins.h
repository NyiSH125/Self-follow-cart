#pragma once
// ---------------------------------------------------------------------------
// Pin map -- ESP32 DevKitC (30-pin). ASSUMED, not yet wired. Change freely;
// nothing outside src/hal/ reads this file.
//
// Avoided on purpose:
//   GPIO 6-11  : connected to onboard SPI flash, unusable
//   GPIO 34-39 : input-only, no pullups (fine for inputs, never for outputs)
//   GPIO 0,2,12,15 : strapping pins, affect boot -- kept off anything that is
//                    driven low/high at reset by an external part
// ---------------------------------------------------------------------------

namespace pins {

// --- Motors (generic 2-pin-per-motor + optional standby; see IMotorDriver) ---
constexpr int MOTOR_L_A   = 25;   // IN1 / PWM-A
constexpr int MOTOR_L_B   = 26;   // IN2 / PWM-B
constexpr int MOTOR_L_PWM = 27;   // ENA -- unused on PWM/PWM drivers (set -1)
constexpr int MOTOR_R_A   = 32;
constexpr int MOTOR_R_B   = 33;
constexpr int MOTOR_R_PWM = 14;
constexpr int MOTOR_STBY  = 13;   // TB6612 STBY / driver enable. -1 if absent.

// --- Quadrature encoders (both channels must be interrupt-capable) ---
constexpr int ENC_L_A = 34;       // input-only pins are fine here
constexpr int ENC_L_B = 35;
constexpr int ENC_R_A = 36;
constexpr int ENC_R_B = 39;

// --- I2C bus: MPU6050 + both VL53L0X ---
constexpr int I2C_SDA = 21;
constexpr int I2C_SCL = 22;

// VL53L0X share one fixed address (0x29) out of the box. We hold each one in
// reset via XSHUT and bring them up one at a time, reassigning addresses.
// This is why no I2C multiplexer is in the BOM.
constexpr int TOF_L_XSHUT = 16;
constexpr int TOF_R_XSHUT = 17;

// --- HC-SR04 ---
constexpr int SONAR_TRIG = 18;
constexpr int SONAR_ECHO = 19;    // NOTE: 5V echo -- level shift or divide to 3V3

// --- UWB (DW3000-class, SPI). Part not finalized; see docs/HARDWARE_UNKNOWNS.md
constexpr int UWB_SCK  = 5;
constexpr int UWB_MISO = 4;
constexpr int UWB_MOSI = 23;
constexpr int UWB_CS_A = 15;      // anchor A (left)
constexpr int UWB_CS_B = 2;       // anchor B (right)
constexpr int UWB_IRQ  = 12;
constexpr int UWB_RST  = 3;

// --- Safety ---
constexpr int ESTOP_BUTTON = 0;   // momentary to GND, INPUT_PULLUP, active LOW.
                                  // Software layer only. The panel cutoff switch
                                  // is in the motor power path and has no pin.
constexpr int STATUS_LED = 2;

} // namespace pins
