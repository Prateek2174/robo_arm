#include "unity.h"
#include "torque_mode.h"
#include <math.h>

// Tests come from the torque_mode spec (impedance law, saturation order,
// limp-on-reset, reject bad commands), not from the current implementation.
// Not testable here: the torn-write between set_impedance (main loop) and
// impedance_update (5 kHz ISR). That needs a review or an on-target check.

#define TOL 1e-4f

// LA8308 KV90 on J2: Kt = 8.27/90, N = 9, eta = 0.8 (eta is a guess until measured)
#define KT        0.0919f
#define GEAR      9.0f
#define ETA       0.8f
#define NM_PER_A  (GEAR * ETA * KT)   // ~0.6617 N·m/A at the output
#define TAU_MAX   5.0f                // below NM_PER_A * IQ_MAX, so the τ clamp acts first
#define IQ_MAX    10.0f
#define K_MAX     50.0f
#define B_MAX     2.0f

static torque_mode_t tm;

static torque_mode_config_t good_cfg(void)
{
    torque_mode_config_t c = {
        .kt = KT, .gear_ratio = GEAR, .efficiency = ETA,
        .torque_max = TAU_MAX, .iq_max = IQ_MAX,
        .K_max = K_MAX, .B_max = B_MAX,
    };
    return c;
}

static torque_mode_impedance_cmd_t cmd_of(float theta_ref, float omega_ref, float tau_ff, float K, float B)
{
    torque_mode_impedance_cmd_t c = {
        .theta_ref = theta_ref, .omega_ref = omega_ref, .tau_ff = tau_ff, .K = K, .B = B,
    };
    return c;
}

static motion_control_feedback_t fb_of(float theta, float omega)
{
    motion_control_feedback_t f = { .theta = theta, .omega = omega };
    return f;
}

void setUp(void)
{
    torque_mode_config_t c = good_cfg();
    TEST_ASSERT_TRUE(torque_mode_init(&tm, &c));
}

void tearDown(void) {}

//========================================================
// init: accepts a good config, rejects each bad field
//========================================================

static void test_init_good_config_computes_nm_per_amp(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOL, NM_PER_A, tm.nm_per_amp);
}

static void test_init_rejects_each_bad_field(void)
{
    torque_mode_t t;
    torque_mode_config_t c;

    c = good_cfg(); c.kt = 0.0f;          TEST_ASSERT_FALSE(torque_mode_init(&t, &c));
    c = good_cfg(); c.kt = -0.09f;        TEST_ASSERT_FALSE(torque_mode_init(&t, &c));
    c = good_cfg(); c.gear_ratio = 0.0f;  TEST_ASSERT_FALSE(torque_mode_init(&t, &c));
    c = good_cfg(); c.efficiency = 0.0f;  TEST_ASSERT_FALSE(torque_mode_init(&t, &c));
    c = good_cfg(); c.torque_max = 0.0f;  TEST_ASSERT_FALSE(torque_mode_init(&t, &c));
    c = good_cfg(); c.iq_max = 0.0f;      TEST_ASSERT_FALSE(torque_mode_init(&t, &c));
    c = good_cfg(); c.K_max = -1.0f;      TEST_ASSERT_FALSE(torque_mode_init(&t, &c));
    c = good_cfg(); c.B_max = -1.0f;      TEST_ASSERT_FALSE(torque_mode_init(&t, &c));
}

static void test_init_rejects_efficiency_above_one(void)
{
    // no gearbox is more than 100% efficient; 8.0 instead of 0.8 is a typo
    torque_mode_t t;
    torque_mode_config_t c = good_cfg();
    c.efficiency = 8.0f;
    TEST_ASSERT_FALSE(torque_mode_init(&t, &c));
}

static void test_init_rejects_nan_kt(void)
{
    torque_mode_t t;
    torque_mode_config_t c = good_cfg();
    c.kt = NAN;
    TEST_ASSERT_FALSE(torque_mode_init(&t, &c));
}

static void test_init_starts_limp(void)
{
    // fresh from init: no spring, no damper, no preload, whatever the feedback
    motion_control_feedback_t f = fb_of(1.0f, 3.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, torque_mode_impedance_update(&tm, &f));
    TEST_ASSERT_FALSE(torque_mode_is_saturated(&tm));
}

//========================================================
// torque_to_iq: divide, then the two clamps in order
//========================================================

static void test_torque_to_iq_zero(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, torque_mode_torque_to_iq(&tm, 0.0f));
    TEST_ASSERT_FALSE(torque_mode_is_saturated(&tm));
}

static void test_torque_to_iq_in_range_positive_and_negative(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOL, 2.0f / NM_PER_A, torque_mode_torque_to_iq(&tm, 2.0f));
    TEST_ASSERT_FALSE(torque_mode_is_saturated(&tm));
    TEST_ASSERT_FLOAT_WITHIN(TOL, -2.0f / NM_PER_A, torque_mode_torque_to_iq(&tm, -2.0f));
    TEST_ASSERT_FALSE(torque_mode_is_saturated(&tm));
}

static void test_torque_to_iq_clamps_tau_max_first(void)
{
    // 6 N·m is over τ_max (5) but under i_q,max · N·η·Kt (~6.6), so only the τ clamp can catch it
    TEST_ASSERT_FLOAT_WITHIN(TOL, TAU_MAX / NM_PER_A, torque_mode_torque_to_iq(&tm, 6.0f));
    TEST_ASSERT_TRUE(torque_mode_is_saturated(&tm));
}

static void test_torque_to_iq_clamps_negative_tau_max(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOL, -TAU_MAX / NM_PER_A, torque_mode_torque_to_iq(&tm, -6.0f));
    TEST_ASSERT_TRUE(torque_mode_is_saturated(&tm));
}

static void test_torque_to_iq_clamps_iq_max_when_tau_max_is_loose(void)
{
    // τ_max = 20 lets 10 N·m through, which needs ~15 A, over the 10 A limit
    torque_mode_config_t c = good_cfg();
    c.torque_max = 20.0f;
    TEST_ASSERT_TRUE(torque_mode_init(&tm, &c));

    TEST_ASSERT_FLOAT_WITHIN(TOL, IQ_MAX, torque_mode_torque_to_iq(&tm, 10.0f));
    TEST_ASSERT_TRUE(torque_mode_is_saturated(&tm));
    TEST_ASSERT_FLOAT_WITHIN(TOL, -IQ_MAX, torque_mode_torque_to_iq(&tm, -10.0f));
    TEST_ASSERT_TRUE(torque_mode_is_saturated(&tm));
}

static void test_torque_to_iq_saturated_clears_when_back_in_range(void)
{
    torque_mode_torque_to_iq(&tm, 100.0f);
    TEST_ASSERT_TRUE(torque_mode_is_saturated(&tm));
    torque_mode_torque_to_iq(&tm, 1.0f);
    TEST_ASSERT_FALSE(torque_mode_is_saturated(&tm));
}

static void test_torque_to_iq_nan_gives_zero_and_saturated(void)
{
    // a NaN must never reach current_loop
    float iq = torque_mode_torque_to_iq(&tm, NAN);
    TEST_ASSERT_FALSE(isnan(iq));
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, iq);
    TEST_ASSERT_TRUE(torque_mode_is_saturated(&tm));
}

static void test_torque_to_iq_infinity_gives_zero_and_saturated(void)
{
    float iq = torque_mode_torque_to_iq(&tm, INFINITY);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, iq);
    TEST_ASSERT_TRUE(torque_mode_is_saturated(&tm));
}

//========================================================
// iq_to_torque: the telemetry estimate
//========================================================

static void test_iq_to_torque_scales_by_nm_per_amp(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOL, 10.0f * NM_PER_A, torque_mode_iq_to_torque(&tm, 10.0f));
    TEST_ASSERT_FLOAT_WITHIN(TOL, -3.0f * NM_PER_A, torque_mode_iq_to_torque(&tm, -3.0f));
}

static void test_iq_to_torque_round_trips_an_unclamped_torque(void)
{
    float iq = torque_mode_torque_to_iq(&tm, 3.3f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 3.3f, torque_mode_iq_to_torque(&tm, iq));
}

//========================================================
// set_impedance: accept good, reject bad, keep the old command on reject
//========================================================

static void test_set_impedance_accepts_and_is_used(void)
{
    torque_mode_impedance_cmd_t c = cmd_of(0.5f, 0.0f, 0.0f, 4.0f, 0.0f);
    TEST_ASSERT_TRUE(torque_mode_set_impedance(&tm, &c));
    motion_control_feedback_t f = fb_of(0.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 2.0f, torque_mode_impedance_update(&tm, &f));
}

static void test_set_impedance_accepts_gains_exactly_at_caps(void)
{
    torque_mode_impedance_cmd_t c = cmd_of(0.0f, 0.0f, 0.0f, K_MAX, B_MAX);
    TEST_ASSERT_TRUE(torque_mode_set_impedance(&tm, &c));
}

static void test_set_impedance_rejects_out_of_range_gains(void)
{
    torque_mode_impedance_cmd_t c;
    c = cmd_of(0.0f, 0.0f, 0.0f, -1.0f, 0.0f);         TEST_ASSERT_FALSE(torque_mode_set_impedance(&tm, &c));
    c = cmd_of(0.0f, 0.0f, 0.0f, K_MAX + 1.0f, 0.0f);  TEST_ASSERT_FALSE(torque_mode_set_impedance(&tm, &c));
    c = cmd_of(0.0f, 0.0f, 0.0f, 0.0f, -0.1f);         TEST_ASSERT_FALSE(torque_mode_set_impedance(&tm, &c));
    c = cmd_of(0.0f, 0.0f, 0.0f, 0.0f, B_MAX + 0.1f);  TEST_ASSERT_FALSE(torque_mode_set_impedance(&tm, &c));
}

static void test_set_impedance_rejects_non_finite_in_every_field(void)
{
    const float bad[] = { NAN, INFINITY, -INFINITY };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++)
    {
        torque_mode_impedance_cmd_t c;
        c = cmd_of(bad[i], 0.0f, 0.0f, 1.0f, 0.1f); TEST_ASSERT_FALSE(torque_mode_set_impedance(&tm, &c));
        c = cmd_of(0.0f, bad[i], 0.0f, 1.0f, 0.1f); TEST_ASSERT_FALSE(torque_mode_set_impedance(&tm, &c));
        c = cmd_of(0.0f, 0.0f, bad[i], 1.0f, 0.1f); TEST_ASSERT_FALSE(torque_mode_set_impedance(&tm, &c));
        c = cmd_of(0.0f, 0.0f, 0.0f, bad[i], 0.1f); TEST_ASSERT_FALSE(torque_mode_set_impedance(&tm, &c));
        c = cmd_of(0.0f, 0.0f, 0.0f, 1.0f, bad[i]); TEST_ASSERT_FALSE(torque_mode_set_impedance(&tm, &c));
    }
}

static void test_set_impedance_reject_keeps_previous_command(void)
{
    torque_mode_impedance_cmd_t good = cmd_of(0.0f, 0.0f, 1.5f, 0.0f, 0.0f);
    TEST_ASSERT_TRUE(torque_mode_set_impedance(&tm, &good));

    torque_mode_impedance_cmd_t bad = cmd_of(0.0f, 0.0f, 3.0f, -5.0f, 0.0f);
    TEST_ASSERT_FALSE(torque_mode_set_impedance(&tm, &bad));

    motion_control_feedback_t f = fb_of(0.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 1.5f, torque_mode_impedance_update(&tm, &f));
}

//========================================================
// impedance_update: τ = K(θr − θ) + B(ωr − ω) + τ_ff
//========================================================

static void test_impedance_spring_only(void)
{
    torque_mode_impedance_cmd_t c = cmd_of(0.2f, 0.0f, 0.0f, 10.0f, 0.0f);
    torque_mode_set_impedance(&tm, &c);
    motion_control_feedback_t f = fb_of(0.05f, 5.0f);   // ω is ignored when B = 0
    TEST_ASSERT_FLOAT_WITHIN(TOL, 10.0f * 0.15f, torque_mode_impedance_update(&tm, &f));
}

static void test_impedance_spring_pushes_back_past_setpoint(void)
{
    torque_mode_impedance_cmd_t c = cmd_of(0.0f, 0.0f, 0.0f, 10.0f, 0.0f);
    torque_mode_set_impedance(&tm, &c);
    motion_control_feedback_t f = fb_of(0.1f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, -1.0f, torque_mode_impedance_update(&tm, &f));
}

static void test_impedance_damper_only(void)
{
    torque_mode_impedance_cmd_t c = cmd_of(1.0f, 0.5f, 0.0f, 0.0f, 1.2f);
    torque_mode_set_impedance(&tm, &c);
    motion_control_feedback_t f = fb_of(-2.0f, 2.0f);   // θ is ignored when K = 0
    TEST_ASSERT_FLOAT_WITHIN(TOL, 1.2f * (0.5f - 2.0f), torque_mode_impedance_update(&tm, &f));
}

static void test_impedance_pure_torque_mode_ignores_feedback(void)
{
    torque_mode_impedance_cmd_t c = cmd_of(0.0f, 0.0f, -0.8f, 0.0f, 0.0f);
    torque_mode_set_impedance(&tm, &c);
    motion_control_feedback_t f1 = fb_of(0.0f, 0.0f);
    motion_control_feedback_t f2 = fb_of(3.0f, -7.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, -0.8f, torque_mode_impedance_update(&tm, &f1));
    TEST_ASSERT_FLOAT_WITHIN(TOL, -0.8f, torque_mode_impedance_update(&tm, &f2));
}

static void test_impedance_all_three_terms_add(void)
{
    torque_mode_impedance_cmd_t c = cmd_of(0.3f, 1.0f, 0.25f, 8.0f, 0.5f);
    torque_mode_set_impedance(&tm, &c);
    motion_control_feedback_t f = fb_of(0.1f, 0.4f);
    float expected = 8.0f * (0.3f - 0.1f) + 0.5f * (1.0f - 0.4f) + 0.25f;
    TEST_ASSERT_FLOAT_WITHIN(TOL, expected, torque_mode_impedance_update(&tm, &f));
}

static void test_impedance_has_no_integrator(void)
{
    // holding the joint off the setpoint must give the same torque every tick, not a growing one
    torque_mode_impedance_cmd_t c = cmd_of(0.1f, 0.0f, 0.0f, 10.0f, 0.0f);
    torque_mode_set_impedance(&tm, &c);
    motion_control_feedback_t f = fb_of(0.0f, 0.0f);
    float first = torque_mode_impedance_update(&tm, &f);
    for (int k = 0; k < 5000; k++) { torque_mode_impedance_update(&tm, &f); }
    TEST_ASSERT_FLOAT_WITHIN(TOL, first, torque_mode_impedance_update(&tm, &f));
}

//========================================================
// reset: joint goes limp
//========================================================

static void test_reset_goes_limp_and_clears_saturated(void)
{
    torque_mode_impedance_cmd_t c = cmd_of(0.5f, 1.0f, 2.0f, 20.0f, 1.0f);
    torque_mode_set_impedance(&tm, &c);
    torque_mode_torque_to_iq(&tm, 100.0f);
    TEST_ASSERT_TRUE(torque_mode_is_saturated(&tm));

    torque_mode_reset(&tm);

    motion_control_feedback_t f = fb_of(-1.0f, -2.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, torque_mode_impedance_update(&tm, &f));
    TEST_ASSERT_FALSE(torque_mode_is_saturated(&tm));
}

static void test_reset_keeps_config(void)
{
    torque_mode_reset(&tm);
    TEST_ASSERT_FLOAT_WITHIN(TOL, NM_PER_A, tm.nm_per_amp);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 2.0f / NM_PER_A, torque_mode_torque_to_iq(&tm, 2.0f));
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_init_good_config_computes_nm_per_amp);
    RUN_TEST(test_init_rejects_each_bad_field);
    RUN_TEST(test_init_rejects_efficiency_above_one);
    RUN_TEST(test_init_rejects_nan_kt);
    RUN_TEST(test_init_starts_limp);

    RUN_TEST(test_torque_to_iq_zero);
    RUN_TEST(test_torque_to_iq_in_range_positive_and_negative);
    RUN_TEST(test_torque_to_iq_clamps_tau_max_first);
    RUN_TEST(test_torque_to_iq_clamps_negative_tau_max);
    RUN_TEST(test_torque_to_iq_clamps_iq_max_when_tau_max_is_loose);
    RUN_TEST(test_torque_to_iq_saturated_clears_when_back_in_range);
    RUN_TEST(test_torque_to_iq_nan_gives_zero_and_saturated);
    RUN_TEST(test_torque_to_iq_infinity_gives_zero_and_saturated);

    RUN_TEST(test_iq_to_torque_scales_by_nm_per_amp);
    RUN_TEST(test_iq_to_torque_round_trips_an_unclamped_torque);

    RUN_TEST(test_set_impedance_accepts_and_is_used);
    RUN_TEST(test_set_impedance_accepts_gains_exactly_at_caps);
    RUN_TEST(test_set_impedance_rejects_out_of_range_gains);
    RUN_TEST(test_set_impedance_rejects_non_finite_in_every_field);
    RUN_TEST(test_set_impedance_reject_keeps_previous_command);

    RUN_TEST(test_impedance_spring_only);
    RUN_TEST(test_impedance_spring_pushes_back_past_setpoint);
    RUN_TEST(test_impedance_damper_only);
    RUN_TEST(test_impedance_pure_torque_mode_ignores_feedback);
    RUN_TEST(test_impedance_all_three_terms_add);
    RUN_TEST(test_impedance_has_no_integrator);

    RUN_TEST(test_reset_goes_limp_and_clears_saturated);
    RUN_TEST(test_reset_keeps_config);

    return UNITY_END();
}
