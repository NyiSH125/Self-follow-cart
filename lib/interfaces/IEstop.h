#pragma once

// The software half of the E-stop. The hardware cutoff switch in the motor
// power path is NOT represented here and cannot be -- that is the point of it.
class IEstop {
public:
    virtual ~IEstop() = default;
    virtual void begin() = 0;
    virtual void poll() = 0;

    // Latched. Once true it stays true until clear() is called explicitly.
    virtual bool engaged() const = 0;

    virtual void engage() = 0;   // callable from serial, or any fault path
    virtual void clear()  = 0;   // deliberate operator action only
};
