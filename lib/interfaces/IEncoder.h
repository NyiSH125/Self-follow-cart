#pragma once
#include <cstdint>

class IEncoder {
public:
    virtual ~IEncoder() = default;
    virtual void begin() = 0;
    virtual int32_t ticks() const = 0;   // signed, cumulative
    virtual void reset() = 0;
};
