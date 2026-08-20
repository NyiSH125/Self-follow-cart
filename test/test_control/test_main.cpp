#include <unity.h>
#include <cmath>
#include "Harness.h"
#include "DiffDriveMixer.h"
#include "ObstacleArbiter.h"
#include "UwbFix.h"
#include "SafetyGate.h"

using State = CartController::State;

void setUp(void) {}
void tearDown(void) {}

// ===========================================================================
// Safety -- these are the tests that matter most. If any of them ever fail,
// stop and fix it before flashing anything.
// ===========================================================================

static void test_estop_halts_from_following(void) {
    Sim sim;
    bringUpFollowing(sim, 2.0f);
    TEST_ASSERT_EQUAL(State::Following, sim.state());
    TEST_ASSERT_TRUE(sim.linear() > 0.0f);        // was actually driving

    sim.setEstop(true);
    sim.step();
    TEST_ASSERT_EQUAL(State::Stopped, sim.state());
    // No ramp-down: zero on the very first tick.
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.linear());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.angular());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.last.wheels.left);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.last.wheels.right);
}

static void test_estop_holds_while_engaged(void) {
    Sim sim;
    bringUpFollowing(sim, 2.0f);
    sim.setEstop(true);
    sim.run(100);
    TEST_ASSERT_EQUAL(State::Stopped, sim.state());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.linear());
}

static void test_estop_release_returns_to_idle_not_following(void) {
    Sim sim;
    bringUpFollowing(sim, 2.0f);
    sim.setEstop(true);
    sim.run(10);

    sim.setEstop(false);
    sim.run(10);
    // Must NOT resume on its own -- restarting requires a fresh follow request.
    TEST_ASSERT_EQUAL(State::Idle, sim.state());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.linear());

    sim.ctrl.requestFollow();
    sim.run(20);
    TEST_ASSERT_EQUAL(State::Following, sim.state());
}

static void test_estop_blocks_manual_drive(void) {
    Sim sim;
    sim.setEstop(true);
    sim.run(5);
    sim.ctrl.requestManual({0.5f, 0.0f});
    sim.run(20);
    TEST_ASSERT_EQUAL(State::Stopped, sim.state());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.linear());
}

static void test_loop_overrun_halts(void) {
    Sim sim;
    bringUpFollowing(sim, 2.0f);
    TEST_ASSERT_TRUE(sim.linear() > 0.0f);
    sim.snap.loop_overrun = true;
    sim.step();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.linear());
}

static void test_blind_sensors_block_forward_motion(void) {
    Sim sim;
    bringUpFollowing(sim, 2.0f);
    sim.blind();
    sim.run(30);
    // Two independent mechanisms stop us here: the arbiter reports Blocked (so
    // the state machine leaves FOLLOWING) and the gate refuses forward effort.
    // The test only asserts the outcome, so it stays valid if either changes.
    TEST_ASSERT_FALSE(sim.linear() > 0.0f);
}

// The gate is the backstop, so it is tested directly as well -- not only
// through the state machine, which could mask it by never asking to move.
static void test_gate_refuses_forward_when_blind(void) {
    SensorSnapshot s;
    s.now_ms = 5000;                          // no sensors reporting at all
    const auto obs = ObstacleArbiter::assess(s);

    SafetyGate gate;
    const auto r = gate.apply({0.5f, 0.0f}, s, obs);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.cmd.linear);
    TEST_ASSERT_TRUE((r.reasons & SafetyGate::Blind) != 0);
    TEST_ASSERT_TRUE(r.blocked());
}

static void test_gate_allows_rotation_when_blind(void) {
    SensorSnapshot s;
    s.now_ms = 5000;
    const auto obs = ObstacleArbiter::assess(s);

    SafetyGate gate;
    const auto r = gate.apply({0.0f, 0.4f}, s, obs);
    // Turning in place is how the cart recovers; only translation is barred.
    TEST_ASSERT_TRUE(r.cmd.angular > 0.0f);
}

static void test_gate_cuts_obstacle_stop_without_ramping(void) {
    SensorSnapshot s;
    s.now_ms = 5000;
    s.tof_left = s.tof_right = { 0.90f, true, 5000 };
    SafetyGate gate;

    // Build up real forward effort first, so there is something to ramp down.
    for (int i = 0; i < 30; ++i) {
        gate.apply({0.5f, 0.0f}, s, ObstacleArbiter::assess(s));
    }
    const auto moving = gate.apply({0.5f, 0.0f}, s, ObstacleArbiter::assess(s));
    TEST_ASSERT_TRUE(moving.cmd.linear > 0.2f);

    // Obstacle appears. The very next tick must be zero, not a slew step.
    s.tof_left = s.tof_right = { 0.12f, true, 5000 };
    const auto stopped = gate.apply({0.5f, 0.0f}, s, ObstacleArbiter::assess(s));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, stopped.cmd.linear);
    TEST_ASSERT_TRUE((stopped.reasons & SafetyGate::ObstacleStop) != 0);
}

static void test_gate_never_creates_motion(void) {
    // The gate's core invariant, swept across the whole input space in three
    // worlds: clear, caution, blocked. Output must always stay within
    // max(|request|, |previous output|) -- the second term being the slew
    // ramp -- and must never flip a sign.
    SensorSnapshot s;
    s.now_ms = 5000;
    for (int scenario = 0; scenario < 3; ++scenario) {
        SafetyGate gate;
        switch (scenario) {
            case 0: s.tof_left = s.tof_right = { 0.90f, true, 5000 }; break;
            case 1: s.tof_left = s.tof_right = { 0.30f, true, 5000 }; break;
            case 2: s.tof_left = s.tof_right = { 0.10f, true, 5000 }; break;
        }
        const auto obs = ObstacleArbiter::assess(s);
        DriveCommand prev;
        for (int i = -10; i <= 10; ++i) {
            const float v = i / 10.0f;
            for (int j = -10; j <= 10; ++j) {
                const float w = j / 10.0f;
                const auto r = gate.apply({v, w}, s, obs);

                const float lin_cap = std::fmax(std::fabs(v), std::fabs(prev.linear));
                const float ang_cap = std::fmax(std::fabs(w), std::fabs(prev.angular));
                TEST_ASSERT_TRUE(std::fabs(r.cmd.linear)  <= lin_cap + 1e-4f);
                TEST_ASSERT_TRUE(std::fabs(r.cmd.angular) <= ang_cap + 1e-4f);

                // Blocked ahead => never any forward output, ramp or otherwise.
                if (scenario == 2) TEST_ASSERT_TRUE(r.cmd.linear <= 0.0f);

                prev = r.cmd;
            }
        }
    }
}

// ===========================================================================
// Distance holding
// ===========================================================================

static void test_drives_forward_when_user_far(void) {
    Sim sim;
    bringUpFollowing(sim, 2.5f);
    TEST_ASSERT_EQUAL(State::Following, sim.state());
    TEST_ASSERT_TRUE(sim.linear() > 0.0f);
}

static void test_backs_off_when_user_too_close(void) {
    Sim sim;
    bringUpFollowing(sim, 1.5f);
    sim.setTagAhead(0.20f);          // inside FOLLOW_MIN_RANGE_M
    sim.run(40);
    TEST_ASSERT_TRUE(sim.linear() < 0.0f);
}

static void test_holds_still_inside_deadband(void) {
    Sim sim;
    bringUpFollowing(sim, cfg::FOLLOW_DISTANCE_M);
    sim.run(60);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, sim.linear());
}

static void test_effort_respects_limit(void) {
    Sim sim;
    bringUpFollowing(sim, 3.5f);     // huge error, PID will saturate
    sim.run(100);
    TEST_ASSERT_TRUE(sim.linear() <= cfg::MAX_LINEAR_EFFORT + 1e-4f);
}

static void test_output_is_slew_limited(void) {
    Sim sim;
    sim.clearPath();
    sim.setTagAhead(3.0f);
    sim.ctrl.requestFollow();
    sim.run(cfg::TAG_ACQUIRE_HITS + 1);   // just entered FOLLOWING
    const float first = sim.step().cmd.linear;
    // One tick can never jump more than the slew allowance.
    TEST_ASSERT_TRUE(std::fabs(first) <= cfg::EFFORT_SLEW_PER_TICK * 2.0f + 1e-4f);
}

// ===========================================================================
// Acquisition and tag loss
// ===========================================================================

static void test_does_not_move_until_fix_is_trusted(void) {
    Sim sim;
    sim.clearPath();
    sim.setTagAhead(2.5f);
    sim.ctrl.requestFollow();
    sim.step();
    TEST_ASSERT_EQUAL(State::Acquiring, sim.state());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.linear());
}

static void test_acquires_after_enough_good_fixes(void) {
    Sim sim;
    sim.clearPath();
    sim.setTagAhead(2.5f);
    sim.ctrl.requestFollow();
    sim.run(cfg::TAG_ACQUIRE_HITS + 2);
    TEST_ASSERT_EQUAL(State::Following, sim.state());
}

static void test_tag_loss_stops_the_cart(void) {
    Sim sim;
    bringUpFollowing(sim, 2.5f);
    sim.tagSilent();
    sim.runSilent(cfg::TAG_LOST_MS / cfg::CONTROL_PERIOD_MS + 5);
    TEST_ASSERT_EQUAL(State::TagLost, sim.state());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.linear());
}

static void test_tag_loss_gives_up_to_idle(void) {
    Sim sim;
    bringUpFollowing(sim, 2.5f);
    sim.tagSilent();
    sim.runSilent((cfg::TAG_LOST_MS + cfg::TAG_REACQUIRE_MS)
                  / cfg::CONTROL_PERIOD_MS + 10);
    TEST_ASSERT_EQUAL(State::Idle, sim.state());
}

static void test_tag_recovery_resumes_following(void) {
    Sim sim;
    bringUpFollowing(sim, 2.5f);
    sim.tagSilent();
    sim.runSilent(cfg::TAG_LOST_MS / cfg::CONTROL_PERIOD_MS + 3);
    TEST_ASSERT_EQUAL(State::TagLost, sim.state());

    sim.setTagAhead(2.0f);
    sim.run(cfg::TAG_ACQUIRE_HITS + 3);
    TEST_ASSERT_EQUAL(State::Following, sim.state());
}

// ===========================================================================
// Obstacles
// ===========================================================================

static void test_obstacle_enters_avoidance_and_stops_forward(void) {
    Sim sim;
    bringUpFollowing(sim, 2.5f);
    sim.setRanges(0.15f, 0.15f, 0.15f);      // wall, inside stop threshold
    sim.step();
    TEST_ASSERT_EQUAL(State::ObstacleAvoid, sim.state());
    sim.run(5);
    TEST_ASSERT_FALSE(sim.linear() > 0.0f);
}

static void test_avoidance_holds_before_nudging(void) {
    Sim sim;
    bringUpFollowing(sim, 2.5f);
    sim.setRanges(0.15f, 0.15f, 0.15f);
    sim.step();
    // Halfway through the hold phase: still motionless.
    sim.run((cfg::AVOID_HOLD_MS / cfg::CONTROL_PERIOD_MS) / 2);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.angular());
}

static void test_avoidance_nudges_toward_the_open_side(void) {
    Sim sim;
    bringUpFollowing(sim, 2.5f);
    // Blocked, but clearly more room on the left.
    sim.setRanges(0.60f, 0.15f, 0.90f);
    sim.step();
    TEST_ASSERT_EQUAL(State::ObstacleAvoid, sim.state());
    sim.run(cfg::AVOID_HOLD_MS / cfg::CONTROL_PERIOD_MS + 10);
    TEST_ASSERT_TRUE(sim.angular() > 0.0f);   // + = left
}

static void test_avoidance_resumes_following_when_clear(void) {
    Sim sim;
    bringUpFollowing(sim, 2.5f);
    sim.setRanges(0.15f, 0.15f, 0.15f);
    sim.run(5);
    TEST_ASSERT_EQUAL(State::ObstacleAvoid, sim.state());

    sim.clearPath();
    sim.run(5);
    TEST_ASSERT_EQUAL(State::Following, sim.state());
}

static void test_avoidance_gives_up_after_max_attempts(void) {
    Sim sim;
    bringUpFollowing(sim, 2.5f);
    sim.setRanges(0.15f, 0.15f, 0.15f);
    const uint32_t per_attempt = cfg::AVOID_HOLD_MS + cfg::AVOID_NUDGE_MS;
    sim.run((per_attempt * (cfg::AVOID_MAX_ATTEMPTS + 1))
            / cfg::CONTROL_PERIOD_MS + 20);
    TEST_ASSERT_EQUAL(State::Idle, sim.state());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.linear());
}

static void test_caution_zone_slows_but_does_not_stop(void) {
    Sim sim;
    bringUpFollowing(sim, 2.5f);
    const float full_speed = sim.linear();
    sim.setRanges(0.35f, 0.35f, 0.40f);      // between stop and caution
    sim.run(30);
    TEST_ASSERT_EQUAL(State::Following, sim.state());
    TEST_ASSERT_TRUE(sim.linear() > 0.0f);
    TEST_ASSERT_TRUE(sim.linear() < full_speed);
}

// ===========================================================================
// Component-level
// ===========================================================================

static void test_arbiter_treats_no_sensors_as_blocked(void) {
    SensorSnapshot s;
    s.now_ms = 5000;
    const auto a = ObstacleArbiter::assess(s);
    TEST_ASSERT_FALSE(a.any_sensor_ok);
    TEST_ASSERT_EQUAL(ObstacleArbiter::Level::Blocked, a.level);
}

static void test_arbiter_ignores_stale_readings(void) {
    SensorSnapshot s;
    s.now_ms = 10000;
    s.tof_left = { 0.10f, true, 10000 - cfg::TOF_STALE_MS - 50 };
    const auto a = ObstacleArbiter::assess(s);
    TEST_ASSERT_FALSE(a.any_sensor_ok);   // stale => not usable, not "clear"
}

static void test_arbiter_takes_the_nearest_reading(void) {
    SensorSnapshot s;
    s.now_ms = 10000;
    s.tof_left  = { 0.90f, true, 10000 };
    s.tof_right = { 0.18f, true, 10000 };
    s.sonar     = { 1.20f, true, 10000 };
    const auto a = ObstacleArbiter::assess(s);
    TEST_ASSERT_EQUAL(ObstacleArbiter::Level::Blocked, a.level);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.18f, a.nearest_m);
    TEST_ASSERT_TRUE(a.right_hazard);
    TEST_ASSERT_EQUAL(ObstacleArbiter::Turn::Left, a.escape);
}

static void test_mixer_scales_instead_of_clipping(void) {
    const auto w = DiffDriveMixer::mix({0.9f, 0.6f});
    TEST_ASSERT_TRUE(std::fabs(w.left)  <= 1.0f);
    TEST_ASSERT_TRUE(std::fabs(w.right) <= 1.0f);
    // The turn survives saturation: the wheels still differ.
    TEST_ASSERT_TRUE(w.right > w.left);
}

static void test_mixer_zeroes_negligible_commands(void) {
    const auto w = DiffDriveMixer::mix({0.005f, 0.0f});
    TEST_ASSERT_EQUAL_FLOAT(0.0f, w.left);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, w.right);
}

static void test_mixer_lifts_small_commands_over_the_deadzone(void) {
    const auto w = DiffDriveMixer::mix({0.08f, 0.0f});
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, cfg::MIN_MOVE_EFFORT, w.left);
}

static void test_uwb_bearing_sign(void) {
    UwbFix f;
    // Anchor A (left) closer => tag is to the left => positive bearing.
    for (int i = 0; i < 40; ++i) {
        f.update({1.00f, 1.06f, true, true, 1000u + i * 20u}, 1000u + i * 20u);
    }
    TEST_ASSERT_TRUE(f.haveBearing());
    TEST_ASSERT_TRUE(f.bearingRad() > 0.0f);
    TEST_ASSERT_EQUAL(UwbFix::Side::Left, f.side());
}

static void test_uwb_rejects_impossible_range_difference(void) {
    UwbFix f;
    // A difference larger than the anchor baseline cannot come from a real tag
    // position -- multipath. Range may survive, bearing must not.
    const float bad = cfg::UWB_BASELINE_M * 3.0f;
    f.update({1.0f, 1.0f + bad, true, true, 1000, }, 1000);
    TEST_ASSERT_TRUE(f.haveRange());
    TEST_ASSERT_FALSE(f.haveBearing());
}

static void test_uwb_rejects_out_of_range_readings(void) {
    UwbFix f;
    f.update({99.0f, 99.0f, true, true, 1000}, 1000);
    TEST_ASSERT_FALSE(f.haveRange());
    TEST_ASSERT_EQUAL_UINT32(0, f.goodFixStreak());
}

static void test_uwb_uses_single_anchor_for_range_only(void) {
    UwbFix f;
    f.update({1.2f, 0.0f, true, false, 1000}, 1000);
    TEST_ASSERT_TRUE(f.haveRange());
    TEST_ASSERT_FALSE(f.haveBearing());
    TEST_ASSERT_EQUAL(UwbFix::Side::Unknown, f.side());
}

// ===========================================================================

int main(int, char**) {
    UNITY_BEGIN();

    RUN_TEST(test_estop_halts_from_following);
    RUN_TEST(test_estop_holds_while_engaged);
    RUN_TEST(test_estop_release_returns_to_idle_not_following);
    RUN_TEST(test_estop_blocks_manual_drive);
    RUN_TEST(test_loop_overrun_halts);
    RUN_TEST(test_blind_sensors_block_forward_motion);
    RUN_TEST(test_gate_refuses_forward_when_blind);
    RUN_TEST(test_gate_allows_rotation_when_blind);
    RUN_TEST(test_gate_cuts_obstacle_stop_without_ramping);
    RUN_TEST(test_gate_never_creates_motion);

    RUN_TEST(test_drives_forward_when_user_far);
    RUN_TEST(test_backs_off_when_user_too_close);
    RUN_TEST(test_holds_still_inside_deadband);
    RUN_TEST(test_effort_respects_limit);
    RUN_TEST(test_output_is_slew_limited);

    RUN_TEST(test_does_not_move_until_fix_is_trusted);
    RUN_TEST(test_acquires_after_enough_good_fixes);
    RUN_TEST(test_tag_loss_stops_the_cart);
    RUN_TEST(test_tag_loss_gives_up_to_idle);
    RUN_TEST(test_tag_recovery_resumes_following);

    RUN_TEST(test_obstacle_enters_avoidance_and_stops_forward);
    RUN_TEST(test_avoidance_holds_before_nudging);
    RUN_TEST(test_avoidance_nudges_toward_the_open_side);
    RUN_TEST(test_avoidance_resumes_following_when_clear);
    RUN_TEST(test_avoidance_gives_up_after_max_attempts);
    RUN_TEST(test_caution_zone_slows_but_does_not_stop);

    RUN_TEST(test_arbiter_treats_no_sensors_as_blocked);
    RUN_TEST(test_arbiter_ignores_stale_readings);
    RUN_TEST(test_arbiter_takes_the_nearest_reading);
    RUN_TEST(test_mixer_scales_instead_of_clipping);
    RUN_TEST(test_mixer_zeroes_negligible_commands);
    RUN_TEST(test_mixer_lifts_small_commands_over_the_deadzone);

    RUN_TEST(test_uwb_bearing_sign);
    RUN_TEST(test_uwb_rejects_impossible_range_difference);
    RUN_TEST(test_uwb_rejects_out_of_range_readings);
    RUN_TEST(test_uwb_uses_single_anchor_for_range_only);

    return UNITY_END();
}
