#pragma once

// Deliberately generic: takes normalized effort in [-1, 1], positive = forward.
// The concrete driver owns the pin protocol, so switching between L298N
// (IN1/IN2 + ENA), Cytron/MX1508 (PWM/PWM) or TB6612 (AIN1/AIN2 + PWM + STBY)
// touches exactly one file. See docs/HARDWARE_UNKNOWNS.md #3.
class IMotorDriver {
public:
    virtual ~IMotorDriver() = default;

    virtual void begin() = 0;

    // Both wheels in one call -- prevents a half-applied command if something
    // preempts us between the two writes.
    virtual void setEffort(float left, float right) = 0;

    // Coast. Used for normal stops.
    virtual void stop() = 0;

    // Cut drive at the lowest level available (STBY pin, or all-low H-bridge).
    // Must be safe to call from anywhere, including an ISR-adjacent context.
    virtual void emergencyStop() = 0;
};
