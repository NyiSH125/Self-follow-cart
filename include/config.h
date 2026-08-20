#pragma once
#include <cstdint>
// ---------------------------------------------------------------------------
// Tunables. Everything the cart's behaviour depends on lives here so you can
// retune without hunting through logic. Units are SI unless noted.
//
// "effort" = normalized motor command in [-1, 1]. We are NOT using m/s yet
// because the gear ratio and wheel diameter are not finalized -- see
// docs/HARDWARE_UNKNOWNS.md #2 for what changes when they are.
// ---------------------------------------------------------------------------

namespace cfg {

// --- Loop timing ---
constexpr uint32_t CONTROL_PERIOD_MS = 20;   // 50 Hz control tick
constexpr uint32_t LOOP_OVERRUN_MS   = 60;   // tick took this long => SafetyGate trips

// --- Sensor staleness budgets (older than this => treated as invalid) ---
constexpr uint32_t TOF_STALE_MS   = 150;
constexpr uint32_t SONAR_STALE_MS = 300;
constexpr uint32_t UWB_STALE_MS   = 500;
constexpr uint32_t IMU_STALE_MS   = 100;

// --- Following ---
constexpr float FOLLOW_DISTANCE_M   = 0.80f;  // target standoff from the user
constexpr float FOLLOW_DEADBAND_M   = 0.10f;  // don't twitch inside +/- this
constexpr float FOLLOW_MAX_RANGE_M  = 4.00f;  // beyond this, assume bad fix
constexpr float FOLLOW_MIN_RANGE_M  = 0.25f;  // closer than this, back off

// Distance-hold PID (on range error, output = linear effort)
constexpr float DIST_KP = 1.20f;
constexpr float DIST_KI = 0.05f;
constexpr float DIST_KD = 0.15f;
constexpr float DIST_I_LIMIT = 0.30f;

// Bearing-hold P (on estimated bearing in radians, output = angular effort)
constexpr float BEARING_KP = 0.90f;
constexpr float BEARING_DEADBAND_RAD = 0.12f;

// --- Output limits ---
constexpr float MAX_LINEAR_EFFORT  = 0.55f;   // deliberately low for a tabletop
constexpr float MAX_ANGULAR_EFFORT = 0.45f;
constexpr float MIN_MOVE_EFFORT    = 0.18f;   // below this TT motors just buzz
constexpr float EFFORT_SLEW_PER_TICK = 0.06f; // ramp limit => ~0.33s to full

// --- Obstacles ---
constexpr float OBSTACLE_STOP_M    = 0.20f;   // hard stop
constexpr float OBSTACLE_CAUTION_M = 0.45f;   // slow down
constexpr float SONAR_MIN_VALID_M  = 0.03f;
constexpr float SONAR_MAX_VALID_M  = 2.00f;
constexpr float TOF_MAX_VALID_M    = 1.20f;   // VL53L0X long mode, indoors

// Stop-then-nudge timings
constexpr uint32_t AVOID_HOLD_MS  = 400;      // sit still, let readings settle
constexpr uint32_t AVOID_NUDGE_MS = 700;      // then steer away this long
constexpr float    AVOID_NUDGE_ANGULAR = 0.35f;
constexpr float    AVOID_NUDGE_LINEAR  = 0.0f; // rotate in place; safest
constexpr uint32_t AVOID_MAX_ATTEMPTS = 4;    // then give up -> IDLE

// --- UWB geometry ---
// Anchor separation on the cart. Bearing resolution scales with this; see
// docs/HARDWARE_UNKNOWNS.md #1.
constexpr float UWB_BASELINE_M = 0.16f;
constexpr float UWB_RANGE_EMA_ALPHA   = 0.35f;
constexpr float UWB_BEARING_EMA_ALPHA = 0.20f;  // bearing is much noisier
constexpr uint32_t TAG_LOST_MS   = 1000;      // no valid fix this long => TAG_LOST
constexpr uint32_t TAG_REACQUIRE_MS = 3000;   // stay in TAG_LOST this long => IDLE
constexpr uint32_t TAG_ACQUIRE_HITS = 5;      // consecutive good fixes to trust it

// --- Odometry (placeholders until the drivetrain is final) ---
constexpr float WHEEL_DIAMETER_M = 0.065f;
constexpr float WHEEL_BASE_M     = 0.145f;
constexpr float ENCODER_TICKS_PER_REV = 1320.0f; // TT motor, 11 CPR x 30:1 x4

} // namespace cfg
