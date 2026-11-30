// d/q current loop against a simulated RL motor.
// Module: #37   Milestone: M2
// HOST_TEST_LINKS: pi_controller

#include "unity.h"
#include "current_loop.h"
#include <math.h>
#include <string.h>

// Placeholder motor until calibration (#5) measures the real 8308.
#define MOTOR_R      0.2f     // ohm
#define MOTOR_L      100e-6f  // H
#define BANDWIDTH_HZ 1000.0f
#define TS           50e-6f   // 20 kHz
#define V_MARGIN     0.95f
#define V_BUS        24.0f
#define SQRT3_F      1.7320508f
#define PI_F         3.14159265f
#define SUBSTEPS     10       // motor model steps per control period

static const current_loop_config_t default_config = {
    .R = MOTOR_R,
    .L = MOTOR_L,
    .bandwidth_Hz = BANDWIDTH_HZ,
    .Ts = TS,
    .v_margin = V_MARGIN,
};

static const float V_MAX = V_MARGIN * V_BUS / SQRT3_F;

// Motor in the d-q frame (forward Euler):
//   L di_d/dt = v_d - R i_d + w_e L i_q
//   L di_q/dt = v_q - R i_q - w_e L i_d - w_e lambda
typedef struct {
    float i_d;
    float i_q;
    float lambda; // flux linkage of the simulated motor [V s]
} motor_sim_t;

static void motor_sim_step(motor_sim_t *m, const dq_t *v, float omega_e, float dt)
{
    float di_d = (v->d - MOTOR_R * m->i_d + omega_e * MOTOR_L * m->i_q) / MOTOR_L;
    float di_q = (v->q - MOTOR_R * m->i_q - omega_e * MOTOR_L * m->i_d - omega_e * m->lambda) / MOTOR_L;
    m->i_d += di_d * dt;
    m->i_q += di_q * dt;
}

// One control period: measure, run the loop, apply the voltage for Ts.
static dq_t run_cycle(current_loop_t *loop, motor_sim_t *m, const dq_t *i_ref, float omega_e)
{
    dq_t i_meas = { .d = m->i_d, .q = m->i_q };
    dq_t v;
    current_loop_update(loop, i_ref, &i_meas, V_BUS, omega_e, &v);
    for (int k = 0; k < SUBSTEPS; k++) {
        motor_sim_step(m, &v, omega_e, TS / (float)SUBSTEPS);
    }
    return v;
}

static float magnitude(const dq_t *v)
{
    return sqrtf(v->d * v->d + v->q * v->q);
}

void setUp(void) {}
void tearDown(void) {}

// ---------------------------------------------------------------- init / gains

static void test_init_valid_config_returns_true(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);

    TEST_ASSERT_TRUE(current_loop_init(&default_config, &loop));
}

static void test_init_rejects_zero_Ts(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    current_loop_config_t cfg = default_config;
    cfg.Ts = 0.0f;

    TEST_ASSERT_FALSE(current_loop_init(&cfg, &loop));
}

// Init must judge the config it is given, not whatever the struct held before.
static void test_init_rejects_zero_Ts_even_if_struct_had_one(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    loop.Ts = TS;
    current_loop_config_t cfg = default_config;
    cfg.Ts = 0.0f;

    TEST_ASSERT_FALSE(current_loop_init(&cfg, &loop));
}

static void test_init_rejects_bandwidth_out_of_range(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    current_loop_config_t cfg = default_config;

    cfg.bandwidth_Hz = 0.0f;
    TEST_ASSERT_FALSE(current_loop_init(&cfg, &loop));

    // Limit is f_s / 10 = 2 kHz at 20 kHz. 2.5 kHz stays clear of float rounding at the edge.
    cfg.bandwidth_Hz = 2500.0f;
    TEST_ASSERT_FALSE(current_loop_init(&cfg, &loop));
}

static void test_set_motor_gains_from_R_L_bandwidth(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &loop));

    float omega_c = 2.0f * PI_F * BANDWIDTH_HZ;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, MOTOR_L * omega_c, loop.d_pi_controller.Kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, MOTOR_R * omega_c, loop.d_pi_controller.Ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, MOTOR_L * omega_c, loop.q_pi_controller.Kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, MOTOR_R * omega_c, loop.q_pi_controller.Ki);
}

static void test_reset_clears_integrators(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &loop));
    motor_sim_t m = {0};
    dq_t ref = { .d = 0.5f, .q = 2.0f };
    for (int i = 0; i < 50; i++) {
        run_cycle(&loop, &m, &ref, 0.0f);
    }

    current_loop_reset(&loop);

    TEST_ASSERT_EQUAL_FLOAT(0.0f, loop.d_pi_controller.I);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, loop.q_pi_controller.I);
}

// ---------------------------------------------------------- closed loop, ω_e = 0

static void test_zero_reference_gives_zero_voltage(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &loop));
    motor_sim_t m = {0};
    dq_t ref = {0};

    dq_t v = run_cycle(&loop, &m, &ref, 0.0f);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, v.d);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, v.q);
}

// Step i_q to 1 A: at 1 kHz bandwidth, 20 cycles (1 ms) is about 6 time constants.
static void test_iq_step_settles_with_id_near_zero(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &loop));
    motor_sim_t m = {0};
    dq_t ref = { .d = 0.0f, .q = 1.0f };
    float max_abs_id = 0.0f;
    float max_iq = 0.0f;

    for (int i = 0; i < 20; i++) {
        run_cycle(&loop, &m, &ref, 0.0f);
        max_abs_id = fmaxf(max_abs_id, fabsf(m.i_d));
        max_iq = fmaxf(max_iq, m.i_q);
    }

    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.0f, m.i_q);
    TEST_ASSERT_LESS_THAN_FLOAT(0.01f, max_abs_id);
    TEST_ASSERT_LESS_THAN_FLOAT(1.10f, max_iq); // overshoot under 10%
}

static void test_negative_iq_step_is_symmetric(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &loop));
    motor_sim_t m = {0};
    dq_t ref = { .d = 0.0f, .q = -1.0f };

    for (int i = 0; i < 20; i++) {
        run_cycle(&loop, &m, &ref, 0.0f);
    }

    TEST_ASSERT_FLOAT_WITHIN(0.02f, -1.0f, m.i_q);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, m.i_d);
}

static void test_id_step_settles(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &loop));
    motor_sim_t m = {0};
    dq_t ref = { .d = 1.0f, .q = 0.0f };

    for (int i = 0; i < 20; i++) {
        run_cycle(&loop, &m, &ref, 0.0f);
    }

    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.0f, m.i_d);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, m.i_q);
}

// ------------------------------------------------------------- voltage circle

// Ask for far more current than 24 V can push: |v| must never leave the circle.
static void test_voltage_stays_inside_circle_when_saturated(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &loop));
    motor_sim_t m = {0};
    dq_t ref = { .d = 50.0f, .q = 500.0f };

    for (int i = 0; i < 200; i++) {
        dq_t v = run_cycle(&loop, &m, &ref, 0.0f);
        TEST_ASSERT_LESS_OR_EQUAL_FLOAT(V_MAX * 1.0001f, magnitude(&v));
    }
}

// Both axes saturated: d is served first, so v_d takes the whole circle.
static void test_d_axis_has_priority_when_saturated(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &loop));
    motor_sim_t m = {0};
    dq_t ref = { .d = 500.0f, .q = 500.0f };

    dq_t v = run_cycle(&loop, &m, &ref, 0.0f);

    TEST_ASSERT_FLOAT_WITHIN(1e-3f, V_MAX, v.d);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, v.q);
}

// Partly loaded d axis: q may only use what is left of the circle.
static void test_q_limit_is_what_d_leaves(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &loop));
    motor_sim_t m = {0};
    // About 0.6*V_MAX of d voltage on the first cycle (P plus the first integrator step).
    float kp = loop.d_pi_controller.Kp;
    dq_t ref = { .d = 0.6f * V_MAX / kp, .q = 500.0f };

    dq_t v = run_cycle(&loop, &m, &ref, 0.0f);

    TEST_ASSERT_GREATER_THAN_FLOAT(0.4f * V_MAX, v.d); // d is partly loaded,
    TEST_ASSERT_LESS_THAN_FLOAT(0.9f * V_MAX, v.d);    // not saturated
    float vq_max = sqrtf(V_MAX * V_MAX - v.d * v.d);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, vq_max, v.q);
}

// Anti-windup: a loop that sat in saturation for 20 ms must recover like a loop with no
// history starting from the same current. Wind-up would make the two diverge.
// (Both take ~3 ms: zeroing the R/L pole makes recovery from 66 A follow tau = L/R = 0.5 ms.)
static void test_saturation_leaves_no_windup(void)
{
    current_loop_t wound;
    memset(&wound, 0, sizeof wound);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &wound));
    motor_sim_t m_wound = {0};
    dq_t big = { .d = 0.0f, .q = 500.0f };
    for (int i = 0; i < 400; i++) {
        run_cycle(&wound, &m_wound, &big, 0.0f);
    }

    current_loop_t fresh;
    memset(&fresh, 0, sizeof fresh);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &fresh));
    motor_sim_t m_fresh = { .i_d = m_wound.i_d, .i_q = m_wound.i_q }; // about 66 A

    dq_t ref = { .d = 0.0f, .q = 1.0f };
    for (int i = 0; i < 60; i++) {
        run_cycle(&wound, &m_wound, &ref, 0.0f);
        run_cycle(&fresh, &m_fresh, &ref, 0.0f);
        // 0.1 A plus 5%: the trapezoidal integrator carries one stale error sample
        // across the reference jump, which nudges the fast 66 A -> 1 A descent.
        float tol = 0.1f + 0.05f * fabsf(m_fresh.i_q);
        TEST_ASSERT_FLOAT_WITHIN(tol, m_fresh.i_q, m_wound.i_q);
    }

    TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f, m_wound.i_q);
}

// ---------------------------------------------------------- spinning rotor

static float max_id_during_iq_step(current_loop_t *loop, float omega_e)
{
    motor_sim_t m = {0};
    dq_t ref = { .d = 0.0f, .q = 2.0f };
    float max_abs_id = 0.0f;
    for (int i = 0; i < 40; i++) {
        run_cycle(loop, &m, &ref, omega_e);
        max_abs_id = fmaxf(max_abs_id, fabsf(m.i_d));
    }
    return max_abs_id;
}

// Cross-coupling feedforward (ff_d = -w_e L i_q) keeps i_d from being dragged by an i_q step.
static void test_feedforward_reduces_cross_coupling_at_speed(void)
{
    const float omega_e = 3000.0f; // rad/s electrical

    current_loop_t with_ff;
    memset(&with_ff, 0, sizeof with_ff);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &with_ff));

    current_loop_t without_ff;
    memset(&without_ff, 0, sizeof without_ff);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &without_ff));
    without_ff.L = 0.0f; // the loop's L only feeds the feedforward; 0 turns it off

    float id_with = max_id_during_iq_step(&with_ff, omega_e);
    float id_without = max_id_during_iq_step(&without_ff, omega_e);

    // ff uses the measured i_q from the start of each cycle, so some coupling remains
    // while i_q is rising; it should still cut the i_d disturbance by at least 5x.
    TEST_ASSERT_LESS_THAN_FLOAT(id_without / 5.0f, id_with);
}

// Spinning with back-EMF and lambda = 0 in the loop: the integrator still finds it.
static void test_iq_tracks_at_speed_with_back_emf(void)
{
    current_loop_t loop;
    memset(&loop, 0, sizeof loop);
    TEST_ASSERT_TRUE(current_loop_init(&default_config, &loop));
    motor_sim_t m = { .lambda = 0.002f }; // 3000 rad/s * 0.002 = 6 V of back-EMF
    dq_t ref = { .d = 0.0f, .q = 1.0f };

    for (int i = 0; i < 100; i++) {
        run_cycle(&loop, &m, &ref, 3000.0f);
    }

    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.0f, m.i_q);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, m.i_d);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_valid_config_returns_true);
    RUN_TEST(test_init_rejects_zero_Ts);
    RUN_TEST(test_init_rejects_zero_Ts_even_if_struct_had_one);
    RUN_TEST(test_init_rejects_bandwidth_out_of_range);
    RUN_TEST(test_set_motor_gains_from_R_L_bandwidth);
    RUN_TEST(test_reset_clears_integrators);
    RUN_TEST(test_zero_reference_gives_zero_voltage);
    RUN_TEST(test_iq_step_settles_with_id_near_zero);
    RUN_TEST(test_negative_iq_step_is_symmetric);
    RUN_TEST(test_id_step_settles);
    RUN_TEST(test_voltage_stays_inside_circle_when_saturated);
    RUN_TEST(test_d_axis_has_priority_when_saturated);
    RUN_TEST(test_q_limit_is_what_d_leaves);
    RUN_TEST(test_saturation_leaves_no_windup);
    RUN_TEST(test_feedforward_reduces_cross_coupling_at_speed);
    RUN_TEST(test_iq_tracks_at_speed_with_back_emf);
    return UNITY_END();
}
