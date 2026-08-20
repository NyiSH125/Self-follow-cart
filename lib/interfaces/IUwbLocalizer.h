#pragma once
#include <cstdint>

// Raw two-anchor ranging. Bearing is NOT computed here -- that is control
// logic (UwbFix in lib/control) so it can be tested and swapped for a real
// AoA/PDoA reading later without touching the driver.
struct UwbSample {
    float    range_a_m = 0.0f;   // anchor A (left)
    float    range_b_m = 0.0f;   // anchor B (right)
    bool     valid_a   = false;
    bool     valid_b   = false;
    uint32_t ts_ms     = 0;

    bool anyValid()  const { return valid_a || valid_b; }
    bool bothValid() const { return valid_a && valid_b; }
};

class IUwbLocalizer {
public:
    virtual ~IUwbLocalizer() = default;
    virtual bool begin() = 0;
    virtual void poll() = 0;
    virtual UwbSample read() const = 0;
};
