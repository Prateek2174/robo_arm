// Gear math, limits, slew, backlash, homing, mode switching and both loops.
// Module: #8 #18   Milestone: M2
// HOST_TEST_LINKS: pi_controller trajectory

#include <math.h>
#include "unity.h"
#include "motion_control.h"

#define TWO_PI 6.28318531f
#define TOL    1e-4f

static motion_control_config_t cfg;
static motion_control_t mc;

// 9:1 arm joint, range +/-2 rad, no backlash unless a test sets it.
static motion_control_config_t arm_config(void)
{
    motion_control_config_t c = {
        .gear_ratio   = 9.0f,
        .gear_dir     = 1,
        .pos_min      = -2.0f,
        .pos_max      = 2.0f,
        .vel_max      = 3.0f,
        .accel_max    = 10.0f,
        .torque_max   = 5.0f,
        .backlash_rad = 0.0f,
        .inertia      = 0.01f,
        .vel_pi       = { .Kp = 0.5f, .Ki = 10.0f, .u_min = -5.0f, .u_max = 5.0f, .Ts = 200e-6f },
        .pos_kp       = 20.0f,
        .is_wheel     = false,
    };
    return c;
}

void setUp(void)
{
    cfg = arm_config();
    motion_control_init(&mc, &cfg);
}

void tearDown(void) {}

//========================================================
// slew
//========================================================

static void test_slew_moves_one_step_up_when_far(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.1f, motion_control_slew(0.0f, 5.0f, 0.1f));
}

static void test_slew_moves_one_step_down_when_far(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOL, -0.1f, motion_control_slew(0.0f, -5.0f, 0.1f));
}

static void test_slew_lands_on_target_when_close(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOL, 1.05f, motion_control_slew(1.0f, 1.05f, 0.1f));
}

//========================================================
// feedback_from_motor: theta_out = dir * (2*pi*turns + phi) / N
//========================================================

static void test_feedback_zero_is_zero(void)
{
    motion_control_feedback_t fb = motion_control_feedback_from_motor(&cfg, 0, 0.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, fb.theta);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, fb.omega);
}

static void test_feedback_one_motor_turn_is_one_ninth_output_turn(void)
{
    motion_control_feedback_t fb = motion_control_feedback_from_motor(&cfg, 1, 0.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, TWO_PI / 9.0f, fb.theta);
}

static void test_feedback_adds_turns_and_angle_in_turn(void)
{
    // 2 turns + half a turn = 2.5 motor turns
    motion_control_feedback_t fb = motion_control_feedback_from_motor(&cfg, 2, 3.14159265f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 2.5f * TWO_PI / 9.0f, fb.theta);
}

static void test_feedback_negative_turns(void)
{
    motion_control_feedback_t fb = motion_control_feedback_from_motor(&cfg, -1, 0.5f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, (-TWO_PI + 0.5f) / 9.0f, fb.theta);
}

static void test_feedback_omega_divided_by_ratio(void)
{
    motion_control_feedback_t fb = motion_control_feedback_from_motor(&cfg, 0, 0.0f, 9.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 1.0f, fb.omega);
}

static void test_feedback_reversed_dir_flips_whole_angle(void)
{
    // gear_dir must flip the turns AND the angle in turn together.
    cfg.gear_dir = -1;
    motion_control_feedback_t fb = motion_control_feedback_from_motor(&cfg, 1, 1.5707963f, 9.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, -(TWO_PI + 1.5707963f) / 9.0f, fb.theta);
    TEST_ASSERT_FLOAT_WITHIN(TOL, -1.0f, fb.omega);
}

//========================================================
// soft_limit_velocity: |omega| <= sqrt(2 * a_max * d) toward a limit
//========================================================

static void test_soft_limit_mid_range_passes_through(void)
{
    // d = 2, cap = sqrt(40) = 6.3, so 2.5 is untouched
    TEST_ASSERT_FLOAT_WITHIN(TOL, 2.5f, motion_control_soft_limit_velocity(&cfg, 0.0f, 2.5f));
}

static void test_soft_limit_caps_speed_toward_max(void)
{
    // d = 0.05, cap = sqrt(2 * 10 * 0.05) = 1.0
    TEST_ASSERT_FLOAT_WITHIN(TOL, 1.0f, motion_control_soft_limit_velocity(&cfg, 1.95f, 3.0f));
}

static void test_soft_limit_caps_speed_toward_min(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOL, -1.0f, motion_control_soft_limit_velocity(&cfg, -1.95f, -3.0f));
}

static void test_soft_limit_ignores_motion_away_from_limit(void)
{
    // Near pos_max but moving negative: no cap. This is what gear_dir can't decide.
    TEST_ASSERT_FLOAT_WITHIN(TOL, -3.0f, motion_control_soft_limit_velocity(&cfg, 1.95f, -3.0f));
}

static void test_soft_limit_past_limit_blocks_toward_allows_away(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, motion_control_soft_limit_velocity(&cfg, 2.1f, 1.0f));
    TEST_ASSERT_FLOAT_WITHIN(TOL, -1.0f, motion_control_soft_limit_velocity(&cfg, 2.1f, -1.0f));
}

//========================================================
// backlash_offset: slews toward +/- b/2 on direction, with hysteresis
//========================================================

static float run_backlash(float omega_ref, int calls)
{
    float offset = 0.0f;
    for (int i = 0; i < calls; i++)
    {
        offset = motion_control_backlash_offset(&mc, omega_ref);
    }
    return offset;
}

static void test_backlash_zero_when_disabled(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, run_backlash(1.0f, 10));
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, run_backlash(-1.0f, 10));
}

static void test_backlash_does_not_jump_in_one_call(void)
{
    cfg.backlash_rad = 0.02f;
    motion_control_init(&mc, &cfg);
    float first = motion_control_backlash_offset(&mc, 1.0f);
    TEST_ASSERT_TRUE(first < 0.01f);
}

static void test_backlash_settles_at_half_b_each_way(void)
{
    cfg.backlash_rad = 0.02f;
    motion_control_init(&mc, &cfg);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.01f, run_backlash(1.0f, 100000));
    TEST_ASSERT_FLOAT_WITHIN(TOL, -0.01f, run_backlash(-1.0f, 100000));
}

static void test_backlash_tiny_omega_does_not_flip(void)
{
    cfg.backlash_rad = 0.02f;
    motion_control_init(&mc, &cfg);
    run_backlash(-1.0f, 100000);
    TEST_ASSERT_FLOAT_WITHIN(TOL, -0.01f, run_backlash(1e-6f, 100000));
}

//========================================================
// init, reset, homing
//========================================================

static void test_init_starts_idle_unhomed_and_quiet(void)
{
    TEST_ASSERT_EQUAL_INT(MOTION_CONTROL_IDLE, mc.mode);
    TEST_ASSERT_FALSE(motion_control_is_homed(&mc));
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.5f, mc.vel_pi.Kp);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, mc.tau_accel);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, mc.tau_gravity);
}

static void test_set_homed_stores_offset(void)
{
    motion_control_set_homed(&mc, -1.57f, 0.3f);
    TEST_ASSERT_TRUE(motion_control_is_homed(&mc));
    TEST_ASSERT_FLOAT_WITHIN(TOL, -1.87f, mc.theta_homing_offset);
}

static void test_reset_clears_integrator_and_goes_idle(void)
{
    motion_control_cmd_velocity(&mc, 1.0f);
    motion_control_feedback_t fb = { .theta = 0.0f, .omega = -1.0f };
    for (int i = 0; i < 100; i++)
    {
        motion_control_velocity_update(&mc, &fb);
    }
    TEST_ASSERT_TRUE(mc.vel_pi.I != 0.0f);

    mc.tau_accel = 1.0f;
    motion_control_reset(&mc);
    TEST_ASSERT_EQUAL_INT(MOTION_CONTROL_IDLE, mc.mode);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, mc.vel_pi.I);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, mc.tau_accel);
    TEST_ASSERT_FALSE(mc.traj_active);
}

//========================================================
// commands
//========================================================

static void test_cmd_position_refused_before_homing(void)
{
    TEST_ASSERT_FALSE(motion_control_cmd_position(&mc, 1.0f, 0.0f));
    TEST_ASSERT_EQUAL_INT(MOTION_CONTROL_IDLE, mc.mode);
}

static void test_cmd_position_refuses_nan(void)
{
    motion_control_set_homed(&mc, 0.0f, 0.0f);
    TEST_ASSERT_FALSE(motion_control_cmd_position(&mc, NAN, 0.0f));
}

static void test_cmd_position_after_homing_enters_position_mode(void)
{
    motion_control_set_homed(&mc, 0.0f, 0.0f);
    TEST_ASSERT_TRUE(motion_control_cmd_position(&mc, 1.0f, 0.0f));
    TEST_ASSERT_EQUAL_INT(MOTION_CONTROL_POSITION, mc.mode);
    TEST_ASSERT_TRUE(mc.traj_active);
    TEST_ASSERT_FALSE(motion_control_trajectory_done(&mc));
}

static void test_cmd_position_clamps_target_to_range(void)
{
    motion_control_set_homed(&mc, 0.0f, 0.0f);
    TEST_ASSERT_TRUE(motion_control_cmd_position(&mc, 5.0f, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(TOL, 2.0f, mc.traj_plan.x_f);
}

static void test_cmd_velocity_clamps_and_sets_velocity_mode(void)
{
    mc.tau_accel = 1.0f;
    motion_control_cmd_velocity(&mc, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 3.0f, mc.omega_cmd);
    TEST_ASSERT_EQUAL_INT(MOTION_CONTROL_VELOCITY, mc.mode);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, mc.tau_accel);

    motion_control_cmd_velocity(&mc, -10.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, -3.0f, mc.omega_cmd);
}

static void test_cmd_velocity_on_wheel_sets_wheel_mode(void)
{
    cfg.is_wheel = true;
    cfg.gear_ratio = 1.0f;
    motion_control_init(&mc, &cfg);
    motion_control_cmd_velocity(&mc, 1.0f);
    TEST_ASSERT_EQUAL_INT(MOTION_CONTROL_WHEEL, mc.mode);
}

static void test_set_torque_ff_stores_clamps_and_ignores_nan(void)
{
    motion_control_set_torque_ff(&mc, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 1.0f, mc.tau_gravity);
    motion_control_set_torque_ff(&mc, NAN);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 1.0f, mc.tau_gravity);
    motion_control_set_torque_ff(&mc, 100.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 5.0f, mc.tau_gravity);
}

static void test_stop_zeroes_velocity_command(void)
{
    motion_control_cmd_velocity(&mc, 2.0f);
    motion_control_stop(&mc);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, mc.omega_cmd);
}

//========================================================
// velocity loop (5 kHz)
//========================================================

static void test_velocity_update_idle_outputs_zero(void)
{
    motion_control_feedback_t fb = { .theta = 0.0f, .omega = 5.0f };
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, motion_control_velocity_update(&mc, &fb));
}

static void test_velocity_update_zero_error_outputs_feedforward_only(void)
{
    mc.mode = MOTION_CONTROL_POSITION;
    mc.omega_ref = 1.0f;
    mc.tau_accel = 0.3f;
    mc.tau_gravity = 0.2f;
    motion_control_feedback_t fb = { .theta = 0.0f, .omega = 1.0f };
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.5f, motion_control_velocity_update(&mc, &fb));
}

static void test_velocity_update_saturates_and_clears_flag(void)
{
    mc.mode = MOTION_CONTROL_POSITION;
    mc.omega_ref = 100.0f;
    mc.tau_gravity = 4.0f;
    motion_control_feedback_t fb = { .theta = 0.0f, .omega = 0.0f };
    TEST_ASSERT_FLOAT_WITHIN(TOL, 5.0f, motion_control_velocity_update(&mc, &fb));
    TEST_ASSERT_TRUE(mc.tau_saturated);

    mc.omega_ref = 0.0f;
    mc.tau_gravity = 0.0f;
    motion_control_velocity_update(&mc, &fb);
    TEST_ASSERT_FALSE(mc.tau_saturated);
}

static void test_velocity_mode_slews_command(void)
{
    motion_control_cmd_velocity(&mc, 2.0f);
    motion_control_feedback_t fb = { .theta = 0.0f, .omega = 0.0f };
    motion_control_velocity_update(&mc, &fb);
    // one 5 kHz step at 10 rad/s^2 = 0.002 rad/s
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.002f, mc.omega_applied);
}

//========================================================
// position loop (1 kHz)
//========================================================

static void test_trajectory_done_uses_1khz_clock(void)
{
    motion_control_set_homed(&mc, 0.0f, 0.0f);
    TEST_ASSERT_TRUE(motion_control_cmd_position(&mc, 1.0f, 0.0f));
    uint32_t expected_ticks = (uint32_t)ceilf(mc.traj_plan.t_f / POSITION_LOOP_PERIOD);

    motion_control_feedback_t fb = { .theta = 0.0f, .omega = 0.0f };
    uint32_t ticks = 0;
    while (!motion_control_trajectory_done(&mc) && ticks < 100000u)
    {
        motion_control_position_update(&mc, &fb);
        ticks++;
    }
    TEST_ASSERT_UINT32_WITHIN(1u, expected_ticks, ticks);
}

static void test_position_hold_uses_homing_offset(void)
{
    // Raw 0 is joint 1.0. Move to joint 1.5, i.e. raw 0.5.
    motion_control_set_homed(&mc, 1.0f, 0.0f);
    TEST_ASSERT_TRUE(motion_control_cmd_position(&mc, 1.5f, 1.0f));

    motion_control_feedback_t fb = { .theta = 0.5f, .omega = 0.0f };
    for (int i = 0; i < 100000 && !motion_control_trajectory_done(&mc); i++)
    {
        motion_control_position_update(&mc, &fb);
    }
    motion_control_position_update(&mc, &fb);

    // Sitting exactly on the target: no velocity request.
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, mc.omega_ref);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, mc.tau_accel);
}

static void test_position_error_drives_omega_ref(void)
{
    // Holding at joint 0.5 but measured 0.05 short: omega_ref = Kp * 0.05 = 1.0
    motion_control_set_homed(&mc, 0.0f, 0.0f);
    TEST_ASSERT_TRUE(motion_control_cmd_position(&mc, 0.5f, 0.0f));
    motion_control_feedback_t on = { .theta = 0.5f, .omega = 0.0f };
    for (int i = 0; i < 100000 && !motion_control_trajectory_done(&mc); i++)
    {
        motion_control_position_update(&mc, &on);
    }
    motion_control_feedback_t off = { .theta = 0.45f, .omega = 0.0f };
    motion_control_position_update(&mc, &off);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, mc.omega_ref);
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_slew_moves_one_step_up_when_far);
    RUN_TEST(test_slew_moves_one_step_down_when_far);
    RUN_TEST(test_slew_lands_on_target_when_close);

    RUN_TEST(test_feedback_zero_is_zero);
    RUN_TEST(test_feedback_one_motor_turn_is_one_ninth_output_turn);
    RUN_TEST(test_feedback_adds_turns_and_angle_in_turn);
    RUN_TEST(test_feedback_negative_turns);
    RUN_TEST(test_feedback_omega_divided_by_ratio);
    RUN_TEST(test_feedback_reversed_dir_flips_whole_angle);

    RUN_TEST(test_soft_limit_mid_range_passes_through);
    RUN_TEST(test_soft_limit_caps_speed_toward_max);
    RUN_TEST(test_soft_limit_caps_speed_toward_min);
    RUN_TEST(test_soft_limit_ignores_motion_away_from_limit);
    RUN_TEST(test_soft_limit_past_limit_blocks_toward_allows_away);

    RUN_TEST(test_backlash_zero_when_disabled);
    RUN_TEST(test_backlash_does_not_jump_in_one_call);
    RUN_TEST(test_backlash_settles_at_half_b_each_way);
    RUN_TEST(test_backlash_tiny_omega_does_not_flip);

    RUN_TEST(test_init_starts_idle_unhomed_and_quiet);
    RUN_TEST(test_set_homed_stores_offset);
    RUN_TEST(test_reset_clears_integrator_and_goes_idle);

    RUN_TEST(test_cmd_position_refused_before_homing);
    RUN_TEST(test_cmd_position_refuses_nan);
    RUN_TEST(test_cmd_position_after_homing_enters_position_mode);
    RUN_TEST(test_cmd_position_clamps_target_to_range);
    RUN_TEST(test_cmd_velocity_clamps_and_sets_velocity_mode);
    RUN_TEST(test_cmd_velocity_on_wheel_sets_wheel_mode);
    RUN_TEST(test_set_torque_ff_stores_clamps_and_ignores_nan);
    RUN_TEST(test_stop_zeroes_velocity_command);

    RUN_TEST(test_velocity_update_idle_outputs_zero);
    RUN_TEST(test_velocity_update_zero_error_outputs_feedforward_only);
    RUN_TEST(test_velocity_update_saturates_and_clears_flag);
    RUN_TEST(test_velocity_mode_slews_command);

    RUN_TEST(test_trajectory_done_uses_1khz_clock);
    RUN_TEST(test_position_hold_uses_homing_offset);
    RUN_TEST(test_position_error_drives_omega_ref);

    return UNITY_END();
}
