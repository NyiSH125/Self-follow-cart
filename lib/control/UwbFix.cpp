#include "UwbFix.h"
#include "config.h"
#include <cmath>

namespace {
float ema(float prev, float next, float alpha, bool seeded) {
    return seeded ? (prev + alpha * (next - prev)) : next;
}
}

void UwbFix::reset() {
    *this = UwbFix{};
}

void UwbFix::setBearingDirect(float rad, uint32_t now_ms) {
    bearing_rad_ = rad;
    have_bearing_ = true;
    bearing_is_direct_ = true;
    last_fix_ms_ = now_ms;
}

void UwbFix::update(const UwbSample& s, uint32_t now_ms) {
    if (!s.anyValid()) {
        good_streak_ = 0;
        return;
    }

    // --- Range: mean of whichever anchors reported ---
    float raw_range;
    if (s.bothValid())      raw_range = 0.5f * (s.range_a_m + s.range_b_m);
    else if (s.valid_a)     raw_range = s.range_a_m;
    else                    raw_range = s.range_b_m;

    if (raw_range < 0.0f || raw_range > cfg::FOLLOW_MAX_RANGE_M) {
        good_streak_ = 0;
        return;                       // implausible; drop the whole sample
    }

    range_m_ = ema(range_m_, raw_range, cfg::UWB_RANGE_EMA_ALPHA, have_range_);
    have_range_  = true;
    last_fix_ms_ = now_ms;
    if (good_streak_ < 0xFFFFFFFFu) good_streak_++;

    // --- Bearing: needs both anchors, unless an AoA module is feeding us ---
    if (bearing_is_direct_) return;
    if (!s.bothValid()) { have_bearing_ = false; return; }

    const float d = s.range_a_m - s.range_b_m;

    // |d| > baseline is geometrically impossible for a real tag position. It
    // means one anchor got a multipath/NLOS reading, so the bearing is garbage
    // even though the range may still be usable.
    if (std::fabs(d) > cfg::UWB_BASELINE_M) {
        have_bearing_ = false;
        return;
    }

    float sin_theta = d / cfg::UWB_BASELINE_M;
    if (sin_theta >  1.0f) sin_theta =  1.0f;
    if (sin_theta < -1.0f) sin_theta = -1.0f;

    // Anchor A is on the left: a *shorter* range to A means the tag is left,
    // i.e. d < 0 => positive bearing. Hence the negation.
    const float raw_bearing = -std::asin(sin_theta);

    bearing_rad_ = ema(bearing_rad_, raw_bearing, cfg::UWB_BEARING_EMA_ALPHA, have_bearing_);
    have_bearing_ = true;
}

UwbFix::Side UwbFix::side() const {
    if (!have_bearing_) return Side::Unknown;
    if (bearing_rad_ >  cfg::BEARING_DEADBAND_RAD) return Side::Left;
    if (bearing_rad_ < -cfg::BEARING_DEADBAND_RAD) return Side::Right;
    return Side::Centre;
}
