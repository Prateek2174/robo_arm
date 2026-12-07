// Profile respects limits and reaches the end point.
// Module: #37   Milestone: M2
//
// Every move uses v_max = 2 rad/s, a_max = 1 rad/s^2, so the boundary between
// triangle and trapezoid is D_min = v^2 / a = 4 rad. Expected values:
//
//   move        shape       v_peak  t_a  t_v  t_f
//   0 -> 10     trapezoid     2      2    3    7
//   0 -> 4      boundary      2      2    0    4
//   0 -> 1      triangle      1      1    0    2
//   0 -> -10    mirrored     -2      2    3    7
//   0 -> 0      no motion     0      0    0    0
//
// Each moving case is also swept the way the control loop will call it,
// t = (float)n * dt, checking limits, direction and the exact end point.

#include "unity.h"
#include "trajectory.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

#define TOLERANCE 1e-4f
#define DT        1e-3f   // 1 kHz, the motion loop rate

static const trajectory_limits_t LIM = { .v_max = 2.0f, .a_max = 1.0f };

void setUp(void) {}
void tearDown(void) {}

// ---------------------------------------------------------------- helpers

static trajectory_plan_t plan_ok(float start, float end)
{
    trajectory_plan_t plan;
    TEST_ASSERT_TRUE_MESSAGE(trajectory_plan(&plan, start, end, &LIM), "valid move was rejected");
    return plan;
}

static void check_shape(const trajectory_plan_t *plan, float v_peak, float t_a, float t_v, float t_f)
{
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOLERANCE, v_peak, plan->v_peak, "v_peak");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOLERANCE, t_a, plan->t_a, "t_a");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOLERANCE, t_v, plan->t_v, "t_v");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(TOLERANCE, t_f, trajectory_duration(plan), "duration");
}

// At and after the end the sample must be EXACTLY the target, at rest.
// Exact == on purpose: trajectory_sample snaps instead of evaluating a formula.
static void check_exact_end(const trajectory_plan_t *plan, float end)
{
    const float t_f = trajectory_duration(plan);
    const float times[] = { t_f, t_f + DT, t_f + 1.0f, 1e6f };

    for (unsigned i = 0; i < sizeof times / sizeof times[0]; i++) {
        trajectory_instant_t in = trajectory_sample(plan, times[i]);
        TEST_ASSERT_TRUE_MESSAGE(in.d == end, "end position is not exact");
        TEST_ASSERT_TRUE_MESSAGE(in.v == 0.0f, "not at rest at the end");
        TEST_ASSERT_TRUE_MESSAGE(in.a == 0.0f, "still accelerating at the end");
    }
}

// Before (and at) t = 0 the joint is at the start, at rest.
static void check_start(const trajectory_plan_t *plan, float start)
{
    const float times[] = { -1.0f, -DT, 0.0f };

    for (unsigned i = 0; i < sizeof times / sizeof times[0]; i++) {
        trajectory_instant_t in = trajectory_sample(plan, times[i]);
        TEST_ASSERT_TRUE_MESSAGE(in.d == start, "start position is not exact");
        TEST_ASSERT_TRUE_MESSAGE(in.v == 0.0f, "moving before the start");
        TEST_ASSERT_TRUE_MESSAGE(in.a == 0.0f, "accelerating before the start");
    }
}

// Walk the whole move at the loop rate, t from an integer tick count.
static void sweep(const trajectory_plan_t *plan, float start, float end)
{
    const float s = (end >= start) ? 1.0f : -1.0f;
    const float t_f = trajectory_duration(plan);
    const float v_peak = fabsf(plan->v_peak);

    // Float slack: one position step at 110 rad is ~1e-5, divided by DT.
    const float pos_eps = 2e-5f;
    const float v_eps = 1e-4f;
    const float a_eps = 1e-4f;
    const float slope_tol = LIM.a_max * DT + 0.02f;

    trajectory_instant_t prev = trajectory_sample(plan, 0.0f);
    float v_seen = 0.0f;

    for (unsigned n = 1; ; n++) {
        const float t = (float)n * DT;
        trajectory_instant_t in = trajectory_sample(plan, t);

        // Limits.
        TEST_ASSERT_TRUE_MESSAGE(fabsf(in.v) <= LIM.v_max + v_eps, "velocity limit exceeded");
        TEST_ASSERT_TRUE_MESSAGE(fabsf(in.a) <= LIM.a_max + a_eps, "acceleration limit exceeded");

        // Never moves backward, never overshoots, never jumps.
        TEST_ASSERT_TRUE_MESSAGE(s * (in.d - prev.d) >= -pos_eps, "position moved backward");
        TEST_ASSERT_TRUE_MESSAGE(s * (in.d - end) <= pos_eps, "position overshot the end");
        TEST_ASSERT_TRUE_MESSAGE(fabsf(in.d - prev.d) <= LIM.v_max * DT + pos_eps, "position jumped");

        // Velocity is continuous and agrees with how position actually moved.
        TEST_ASSERT_TRUE_MESSAGE(fabsf(in.v - prev.v) <= LIM.a_max * DT + v_eps, "velocity jumped");
        if (t < t_f) {
            const float slope = (in.d - prev.d) / DT;
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(slope_tol, slope, in.v, "velocity disagrees with position");
            TEST_ASSERT_TRUE_MESSAGE(s * in.v >= -v_eps, "velocity has the wrong sign");
        }

        // Acceleration agrees with how velocity actually changed (catches a
        // flipped sign, which the |a| limit check cannot). Skip the one step
        // that straddles a phase change, where a jumps by design.
        const float t_prev = (float)(n - 1) * DT;
        const float edges[] = { plan->t_a, plan->t_a + plan->t_v, t_f };
        bool straddles = false;
        for (unsigned k = 0; k < sizeof edges / sizeof edges[0]; k++) {
            if (t_prev < edges[k] && edges[k] <= t) straddles = true;
        }
        if (!straddles && t < t_f) {
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1e-2f, (in.v - prev.v) / DT, in.a, "acceleration disagrees with velocity");
        }

        if (fabsf(in.v) > v_seen) v_seen = fabsf(in.v);
        prev = in;
        if (t > t_f + 0.05f) break;
    }

    // The sweep really reached the planned peak (not just stayed under it).
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(LIM.a_max * DT + v_eps, v_peak, v_seen, "never reached v_peak");
    TEST_ASSERT_TRUE_MESSAGE(prev.d == end, "sweep did not finish exactly at the end");
}

static void check_move(float start, float end, float v_peak, float t_a, float t_v, float t_f)
{
    trajectory_plan_t plan = plan_ok(start, end);
    check_shape(&plan, v_peak, t_a, t_v, t_f);
    check_start(&plan, start);
    check_exact_end(&plan, end);
    sweep(&plan, start, end);
}

// ------------------------------------------------------------------ shapes

static void test_trajectory_trapezoid(void)
{
    check_move(0.0f, 10.0f, 2.0f, 2.0f, 3.0f, 7.0f);
}

static void test_trajectory_boundary_no_cruise(void)
{
    check_move(0.0f, 4.0f, 2.0f, 2.0f, 0.0f, 4.0f);
}

static void test_trajectory_triangle(void)
{
    check_move(0.0f, 1.0f, 1.0f, 1.0f, 0.0f, 2.0f);
}

static void test_trajectory_mirrored_trapezoid(void)
{
    check_move(0.0f, -10.0f, -2.0f, 2.0f, 3.0f, 7.0f);
}

static void test_trajectory_backward_triangle(void)
{
    check_move(5.0f, 4.0f, -1.0f, 1.0f, 0.0f, 2.0f);
}

static void test_trajectory_start_offset_same_shape(void)
{
    // Timing depends only on the distance, not on where the move starts.
    check_move(3.0f, 13.0f, 2.0f, 2.0f, 3.0f, 7.0f);
}

static void test_trajectory_no_motion(void)
{
    trajectory_plan_t plan = plan_ok(1.5f, 1.5f);
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, 0.0f, plan.v_peak);
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, 0.0f, trajectory_duration(&plan));
    check_start(&plan, 1.5f);
    check_exact_end(&plan, 1.5f);
}

// ------------------------------------------------------- floating point

static void test_trajectory_boundary_rounding_never_negative(void)
{
    // Distances one float step either side of D_min = 4: the shape flips from
    // triangle to trapezoid here, and neither side may produce a negative
    // cruise time, a NaN from sqrtf, or a duration jump.
    const float ds[] = { nextafterf(4.0f, 0.0f), 4.0f, nextafterf(4.0f, 8.0f) };

    for (unsigned i = 0; i < sizeof ds / sizeof ds[0]; i++) {
        trajectory_plan_t plan = plan_ok(0.0f, ds[i]);
        TEST_ASSERT_TRUE_MESSAGE(plan.t_v >= 0.0f, "negative cruise time");
        TEST_ASSERT_FALSE_MESSAGE(isnan(plan.v_peak), "v_peak is NaN");
        TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, 4.0f, trajectory_duration(&plan));
        check_exact_end(&plan, ds[i]);
    }
}

static void test_trajectory_large_position_ends_exactly(void)
{
    // Near 100 rad a float step is ~7.6e-6, so a formula-evaluated end would
    // miss. The snap at t >= t_f must still land exactly on the target.
    check_move(100.0f, 110.0f, 2.0f, 2.0f, 3.0f, 7.0f);
}

static void test_trajectory_nan_time_returns_finite(void)
{
    trajectory_plan_t plan = plan_ok(0.0f, 10.0f);
    trajectory_instant_t in = trajectory_sample(&plan, NAN);
    TEST_ASSERT_FALSE_MESSAGE(isnan(in.d), "NaN t gave NaN position");
    TEST_ASSERT_FALSE_MESSAGE(isnan(in.v), "NaN t gave NaN velocity");
    TEST_ASSERT_FALSE_MESSAGE(isnan(in.a), "NaN t gave NaN acceleration");
}

// --------------------------------------------------------- bad inputs

static void expect_rejected(float start, float end, float v_max, float a_max)
{
    const trajectory_limits_t lim = { .v_max = v_max, .a_max = a_max };
    trajectory_plan_t plan, before;
    memset(&plan, 0xA5, sizeof plan);   // sentinel pattern
    before = plan;

    TEST_ASSERT_FALSE_MESSAGE(trajectory_plan(&plan, start, end, &lim), "bad input was accepted");
    TEST_ASSERT_EQUAL_MEMORY_MESSAGE(&before, &plan, sizeof plan, "plan changed on rejection");
}

static void test_trajectory_rejects_bad_limits(void)
{
    expect_rejected(0.0f, 1.0f, 0.0f, 1.0f);
    expect_rejected(0.0f, 1.0f, -2.0f, 1.0f);
    expect_rejected(0.0f, 1.0f, 2.0f, 0.0f);
    expect_rejected(0.0f, 1.0f, 2.0f, -1.0f);
    expect_rejected(0.0f, 1.0f, NAN, 1.0f);
    expect_rejected(0.0f, 1.0f, 2.0f, NAN);
    expect_rejected(0.0f, 1.0f, INFINITY, 1.0f);
    expect_rejected(0.0f, 1.0f, 2.0f, INFINITY);
}

static void test_trajectory_rejects_bad_positions(void)
{
    expect_rejected(NAN, 1.0f, 2.0f, 1.0f);
    expect_rejected(0.0f, NAN, 2.0f, 1.0f);
    expect_rejected(INFINITY, 1.0f, 2.0f, 1.0f);
    expect_rejected(0.0f, -INFINITY, 2.0f, 1.0f);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_trajectory_trapezoid);
    RUN_TEST(test_trajectory_boundary_no_cruise);
    RUN_TEST(test_trajectory_triangle);
    RUN_TEST(test_trajectory_mirrored_trapezoid);
    RUN_TEST(test_trajectory_backward_triangle);
    RUN_TEST(test_trajectory_start_offset_same_shape);
    RUN_TEST(test_trajectory_no_motion);
    RUN_TEST(test_trajectory_boundary_rounding_never_negative);
    RUN_TEST(test_trajectory_large_position_ends_exactly);
    RUN_TEST(test_trajectory_nan_time_returns_finite);
    RUN_TEST(test_trajectory_rejects_bad_limits);
    RUN_TEST(test_trajectory_rejects_bad_positions);
    return UNITY_END();
}
