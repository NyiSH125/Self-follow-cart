#pragma once
#include <cstdint>

// Every module that needs time takes one of these instead of calling millis().
// Tests drive it manually, so timing behaviour is deterministic and instant.
class IClock {
public:
    virtual ~IClock() = default;
    virtual uint32_t millis() const = 0;
};
