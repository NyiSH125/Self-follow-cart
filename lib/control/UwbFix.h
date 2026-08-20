#pragma once
#include <cstdint>
#include "SensorSnapshot.h"

// Turns raw two-anchor ranges into the (range, bearing) the follow controller
// wants, with filtering and a confidence signal.
//
// BEARING METHOD -- read this before trusting the output.
// With anchors separated by a baseline B and a tag far away relative to B, the
// range difference d = r_a - r_b relates to bearing by sin(theta) ~= d / B.
// At B = 16cm and typical DW3000 ranging noise of +/- 5-10cm, a full 90-degree
// swing is only ~16cm of range difference -- i.e. the noise is a large fraction
// of the whole signal. Consequences, which the design accounts for:
//   * bearing is heavily EMA-filtered and therefore laggy
//   * we expose coarse LEFT / CENTRE / RIGHT alongside the angle, and the
//     control loop is built to work off the coarse value
//   * bearing confidence drops when |d| approaches or exceeds B (geometrically
//     impossible => bad ranging)
// If you switch to a PDoA/AoA module, replace only setBearingDirect() usage;
// nothing downstream changes.
class UwbFix {
public:
    enum class Side { Left, Centre, Right, Unknown };

    void update(const UwbSample& s, uint32_t now_ms);
    void reset();

    bool  haveRange()   const { return have_range_; }
    bool  haveBearing() const { return have_bearing_; }
    float rangeM()      const { return range_m_; }
    float bearingRad()  const { return bearing_rad_; }   // + = tag is to the left
    Side  side()        const;
    uint32_t lastFixMs() const { return last_fix_ms_; }

    // Consecutive good fixes -- ACQUIRING uses this to avoid latching onto a
    // single lucky reading.
    uint32_t goodFixStreak() const { return good_streak_; }

    // Escape hatch for an AoA-capable module: feed bearing straight in.
    void setBearingDirect(float rad, uint32_t now_ms);

private:
    bool     have_range_   = false;
    bool     have_bearing_ = false;
    bool     bearing_is_direct_ = false;
    float    range_m_      = 0.0f;
    float    bearing_rad_  = 0.0f;
    uint32_t last_fix_ms_  = 0;
    uint32_t good_streak_  = 0;
};
