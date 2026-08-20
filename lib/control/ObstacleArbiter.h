#pragma once
#include <cstdint>
#include "SensorSnapshot.h"

// Fuses 2x VL53L0X + 1x HC-SR04 into a coarse verdict about what is in front.
//
// Coverage reality check: the ToFs see a ~25-degree cone each and the sonar a
// ~15-degree cone, all pointing forward. There is no side or rear awareness at
// all, and dark/angled/soft surfaces are invisible to the ToFs. Every decision
// here is therefore conservative -- a disagreement between sensors resolves
// toward "blocked", never toward "clear".
class ObstacleArbiter {
public:
    enum class Level { Clear, Caution, Blocked };
    enum class Turn  { None, Left, Right };

    struct Assessment {
        Level level        = Level::Clear;
        bool  left_hazard  = false;
        bool  right_hazard = false;
        bool  any_sensor_ok = false;   // false => we are effectively blind
        float nearest_m    = 0.0f;     // only meaningful if any_sensor_ok
        Turn  escape       = Turn::None;  // which way looks freer
    };

    static Assessment assess(const SensorSnapshot& s);
};
