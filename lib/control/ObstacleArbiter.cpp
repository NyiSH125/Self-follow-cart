#include "ObstacleArbiter.h"
#include "config.h"

namespace {

// Range gating per sensor type. A VL53L0X reading 1.8m indoors is almost
// certainly a timeout artefact, not an actual wall.
bool tofUsable(const RangeSample& r, uint32_t now) {
    return r.valid && isFresh(r.ts_ms, now, cfg::TOF_STALE_MS)
        && r.meters > 0.0f && r.meters <= cfg::TOF_MAX_VALID_M;
}

bool sonarUsable(const RangeSample& r, uint32_t now) {
    return r.valid && isFresh(r.ts_ms, now, cfg::SONAR_STALE_MS)
        && r.meters >= cfg::SONAR_MIN_VALID_M && r.meters <= cfg::SONAR_MAX_VALID_M;
}

} // namespace

ObstacleArbiter::Assessment ObstacleArbiter::assess(const SensorSnapshot& s) {
    Assessment a;

    const bool l_ok = tofUsable(s.tof_left,  s.now_ms);
    const bool r_ok = tofUsable(s.tof_right, s.now_ms);
    const bool u_ok = sonarUsable(s.sonar,   s.now_ms);

    a.any_sensor_ok = l_ok || r_ok || u_ok;
    if (!a.any_sensor_ok) {
        // Blind. Not "clear" -- the caller decides what to do, but we will not
        // tell it the path is free.
        a.level = Level::Blocked;
        return a;
    }

    float nearest = 1e6f;
    if (l_ok && s.tof_left.meters  < nearest) nearest = s.tof_left.meters;
    if (r_ok && s.tof_right.meters < nearest) nearest = s.tof_right.meters;
    if (u_ok && s.sonar.meters     < nearest) nearest = s.sonar.meters;
    a.nearest_m = nearest;

    // The sonar cone straddles both sides, so a close sonar return flags both.
    const bool sonar_close = u_ok && s.sonar.meters <= cfg::OBSTACLE_CAUTION_M;
    a.left_hazard  = (l_ok && s.tof_left.meters  <= cfg::OBSTACLE_CAUTION_M) || sonar_close;
    a.right_hazard = (r_ok && s.tof_right.meters <= cfg::OBSTACLE_CAUTION_M) || sonar_close;

    if (nearest <= cfg::OBSTACLE_STOP_M)         a.level = Level::Blocked;
    else if (nearest <= cfg::OBSTACLE_CAUTION_M) a.level = Level::Caution;
    else                                         a.level = Level::Clear;

    // Escape direction: turn toward the side with more room. Only claim one if
    // both ToFs are actually reporting -- guessing from a single sensor is how
    // you steer into the thing you cannot see.
    if (l_ok && r_ok) {
        if (s.tof_left.meters > s.tof_right.meters + 0.05f)      a.escape = Turn::Left;
        else if (s.tof_right.meters > s.tof_left.meters + 0.05f) a.escape = Turn::Right;
    }

    return a;
}
