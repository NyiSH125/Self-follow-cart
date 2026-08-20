#include "MotorDriverHw.h"

namespace {
constexpr int   PWM_FREQ_HZ  = 20000;   // above hearing; TT motors whine at 1kHz
constexpr int   PWM_RES_BITS = 10;
constexpr int   PWM_MAX      = (1 << PWM_RES_BITS) - 1;

// LEDC channel assignments. Six reserved so every wiring style fits.
constexpr int CH_L_A = 0, CH_L_B = 1, CH_L_PWM = 2;
constexpr int CH_R_A = 3, CH_R_B = 4, CH_R_PWM = 5;

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
} // namespace

MotorDriverHw::MotorDriverHw(Style style, Wiring left, Wiring right, int stby_pin)
    : style_(style), left_(left), right_(right), stby_pin_(stby_pin) {}

void MotorDriverHw::writePwm(int channel, int pin, float duty) {
    const uint32_t v = static_cast<uint32_t>(clampf(duty, 0.0f, 1.0f) * PWM_MAX);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)channel;
    ledcWrite(pin, v);
#else
    (void)pin;
    ledcWrite(channel, v);
#endif
}

void MotorDriverHw::begin() {
    auto attach = [](int pin, int channel) {
        if (pin < 0) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
        (void)channel;
        ledcAttach(pin, PWM_FREQ_HZ, PWM_RES_BITS);
#else
        ledcSetup(channel, PWM_FREQ_HZ, PWM_RES_BITS);
        ledcAttachPin(pin, channel);
#endif
    };

    if (style_ == Style::PwmPwm) {
        attach(left_.a,  CH_L_A);  attach(left_.b,  CH_L_B);
        attach(right_.a, CH_R_A);  attach(right_.b, CH_R_B);
    } else {
        pinMode(left_.a,  OUTPUT);  pinMode(left_.b,  OUTPUT);
        pinMode(right_.a, OUTPUT);  pinMode(right_.b, OUTPUT);
        attach(left_.pwm,  CH_L_PWM);
        attach(right_.pwm, CH_R_PWM);
    }

    if (stby_pin_ >= 0) {
        pinMode(stby_pin_, OUTPUT);
        digitalWrite(stby_pin_, LOW);     // start disabled -- motors off at boot
    }

    stop();
    if (stby_pin_ >= 0) digitalWrite(stby_pin_, HIGH);
    enabled_ = true;
}

void MotorDriverHw::applyOne(const Wiring& w, float effort,
                             int ch_a, int ch_b, int ch_pwm) {
    if (w.inverted) effort = -effort;
    effort = clampf(effort, -1.0f, 1.0f);

    const float mag = fabsf(effort);
    const bool  fwd = effort > 0.0f;

    switch (style_) {
        case Style::PwmPwm:
            // Direction is expressed by which pin carries the duty cycle; the
            // other must be held at 0 or the bridge shoots through.
            writePwm(ch_a, w.a, fwd ? mag : 0.0f);
            writePwm(ch_b, w.b, fwd ? 0.0f : mag);
            break;

        case Style::PwmEnable:
        case Style::DirPwmStby:
            if (mag < 0.001f) {
                digitalWrite(w.a, LOW);
                digitalWrite(w.b, LOW);       // both low = coast
            } else {
                digitalWrite(w.a, fwd ? HIGH : LOW);
                digitalWrite(w.b, fwd ? LOW  : HIGH);
            }
            writePwm(ch_pwm, w.pwm, mag);
            break;
    }
}

void MotorDriverHw::setEffort(float left, float right) {
    if (!enabled_) return;
    applyOne(left_,  left,  CH_L_A, CH_L_B, CH_L_PWM);
    applyOne(right_, right, CH_R_A, CH_R_B, CH_R_PWM);
}

void MotorDriverHw::stop() {
    applyOne(left_,  0.0f, CH_L_A, CH_L_B, CH_L_PWM);
    applyOne(right_, 0.0f, CH_R_A, CH_R_B, CH_R_PWM);
}

void MotorDriverHw::emergencyStop() {
    // Deliberately does not go through applyOne: fewer branches, no float maths,
    // safe to call from anywhere including a fault path with a corrupt state.
    enabled_ = false;
    if (stby_pin_ >= 0) digitalWrite(stby_pin_, LOW);

    if (style_ == Style::PwmPwm) {
        writePwm(CH_L_A, left_.a,  0.0f);
        writePwm(CH_L_B, left_.b,  0.0f);
        writePwm(CH_R_A, right_.a, 0.0f);
        writePwm(CH_R_B, right_.b, 0.0f);
    } else {
        writePwm(CH_L_PWM, left_.pwm,  0.0f);
        writePwm(CH_R_PWM, right_.pwm, 0.0f);
        digitalWrite(left_.a,  LOW);  digitalWrite(left_.b,  LOW);
        digitalWrite(right_.a, LOW);  digitalWrite(right_.b, LOW);
    }
}

void MotorDriverHw::resumeAfterEmergency() {
    stop();                                        // zero before re-enabling
    if (stby_pin_ >= 0) digitalWrite(stby_pin_, HIGH);
    enabled_ = true;
}
