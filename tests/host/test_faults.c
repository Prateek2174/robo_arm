// Each fault -> correct response, latching.
// Module: #37   Milestone: M2

#include "unity.h"
#include "faults.h"
#include <stdint.h>
#include <stdbool.h>

// Written from the faults.c spec, not from the implementation.
//
// API these tests expect from faults.h:
//   fault_id_t        FAULT_ID_OVERCURRENT, _OVERVOLTAGE, _UNDERVOLTAGE, _OVERTEMP, _ENCODER,
//                     _HALL_INVALID, _CMD_TIMEOUT, _CAN_BUS_OFF, _ESTOP, _POSITION_LIMIT,
//                     _CURRENT_OFFSET, _CALIBRATION, _WATCHDOG_RESET, FAULT_COUNT
//   FAULT_BIT(id)
//   fault_response_t  FAULT_RESPONSE_NONE < _HOLD < _PHASE_SHORT < _STO
//   faults_config_t   oc_limit_a, ov_limit_v, uv_limit_v, ot_limit_c, ot_hysteresis_c,
//                     pos_min, pos_max, oc_samples, v_samples, enc_samples,
//                     cmd_timeout_ms, wdg_tolerance
//   faults_hooks_t    void (*sto)(void), void (*phase_short)(void)
//   faults_fast_in_t  i_a, i_b, i_c, v_bus, encoder_ok
//   faults_slow_in_t  temp_c (already filtered), theta, ms_since_cmd, running
//   bool             faults_init(const faults_config_t *, const faults_hooks_t *)
//   fault_response_t faults_check_fast(const faults_fast_in_t *)
//   fault_response_t faults_check_slow(const faults_slow_in_t *)
//   fault_response_t faults_raise(fault_id_t, int16_t value)
//   bool             faults_clear(void)
//   uint32_t         faults_get_active(void), faults_get_latched(void)
//   fault_response_t faults_get_response(void)
//   bool             faults_pop_report(fault_id_t *, int16_t *)
//   bool             faults_loop_healthy(uint32_t expected_ticks)
//
// Rules under test:
//   - every fault latches; latched stays set after the condition goes away
//   - faults_clear(): latched &= active, returns true only if nothing is left latched
//   - faults_raise() is a one-off event: it latches but does not set active
//   - the sto / phase_short hook is called inside the call that latches the fault,
//     only when the new response is stronger than the one already applied
//   - check_fast / check_slow / raise return the worst response of everything latched

//========================================================
// EXPECTED RESPONSES (one place to change if the FMEA changes)
//========================================================

static const faults_response_t k_expected[FAULT_COUNT] = {
    [FAULT_ID_OVERCURRENT]    = FAULT_RESPONSE_STO,
    [FAULT_ID_OVERVOLTAGE]    = FAULT_RESPONSE_PHASE_SHORT,
    [FAULT_ID_UNDERVOLTAGE]   = FAULT_RESPONSE_PHASE_SHORT,
    [FAULT_ID_OVERTEMP]       = FAULT_RESPONSE_HOLD,
    [FAULT_ID_ENCODER]        = FAULT_RESPONSE_PHASE_SHORT,
    [FAULT_ID_HALL_INVALID]   = FAULT_RESPONSE_PHASE_SHORT,
    [FAULT_ID_DMS_CMD_TIMEOUT]    = FAULT_RESPONSE_HOLD,
    [FAULT_ID_CAN_BUS_OFF]    = FAULT_RESPONSE_HOLD,
    [FAULT_ID_ESTOP]          = FAULT_RESPONSE_STO,
    [FAULT_ID_POSITION_LIMIT] = FAULT_RESPONSE_HOLD,
    [FAULT_ID_CURRENT_OFFSET] = FAULT_RESPONSE_STO,
    [FAULT_ID_CALIBRATION]    = FAULT_RESPONSE_STO,
    [FAULT_ID_WATCHDOG_RESET] = FAULT_RESPONSE_STO,
};

//========================================================
// FAKE HOOKS
//========================================================

static int sto_calls;
static int short_calls;

static void fake_sto(void)         { sto_calls++; }
static void fake_phase_short(void) { short_calls++; }

static const faults_hooks_t hooks = { .sto = fake_sto, .phase_short = fake_phase_short };

//========================================================
// CONFIG + NOMINAL INPUTS
//========================================================

#define OC_N   3
#define V_N    20
#define ENC_N  5

static faults_config_t default_cfg(void)
{
    faults_config_t c = {
        .oc_limit_a      = 40.0f,
        .ov_limit_v      = 26.0f,
        .uv_limit_v      = 18.0f,
        .ot_limit_c      = 80.0f,
        .ot_hysteresis_c = 5.0f,
        .pos_min         = -1.5f,
        .pos_max         = 1.5f,
        .oc_samples      = OC_N,
        .v_samples       = V_N,
        .enc_samples     = ENC_N,
        .cmd_timeout_ms  = 50,
        .wdg_tolerance   = 2,
    };
    return c;
}

static faults_fast_in_t fast_ok(void)
{
    faults_fast_in_t in = { .i_a = 1.0f, .i_b = -0.5f, .i_c = -0.5f, .v_bus = 24.0f, .encoder_ok = true };
    return in;
}

static faults_slow_in_t slow_ok(void)
{
    faults_slow_in_t in = { .temp_c = 40.0f, .theta = 0.0f, .ms_since_cmd = 0, .running = true };
    return in;
}

//========================================================
// HELPERS
//========================================================

// run check_fast n times with the same input, return the last response
static fault_response_t fast_n(faults_fast_in_t in, int n)
{
    fault_response_t r = FAULT_RESPONSE_NONE;
    for (int i = 0; i < n; i++) {
        r = faults_check_fast(&in);
    }
    return r;
}

static bool is_latched(fault_id_t id) { return (faults_get_latched() & FAULT_BIT(id)) != 0u; }
static bool is_active(fault_id_t id)  { return (faults_get_active()  & FAULT_BIT(id)) != 0u; }

void setUp(void)
{
    sto_calls = 0;
    short_calls = 0;
    faults_config_t c = default_cfg();
    TEST_ASSERT_TRUE(faults_init(&c, &hooks));
}

void tearDown(void) {}

//========================================================
// INIT
//========================================================

static void test_init_rejects_bad_config(void)
{
    faults_config_t c = default_cfg();
    faults_hooks_t no_sto = { .sto = NULL, .phase_short = fake_phase_short };
    faults_hooks_t no_short = { .sto = fake_sto, .phase_short = NULL };

    TEST_ASSERT_FALSE(faults_init(NULL, &hooks));
    TEST_ASSERT_FALSE(faults_init(&c, NULL));
    TEST_ASSERT_FALSE(faults_init(&c, &no_sto));
    TEST_ASSERT_FALSE(faults_init(&c, &no_short));

    c = default_cfg(); c.uv_limit_v = c.ov_limit_v;
    TEST_ASSERT_FALSE(faults_init(&c, &hooks));

    c = default_cfg(); c.pos_min = c.pos_max;
    TEST_ASSERT_FALSE(faults_init(&c, &hooks));

    c = default_cfg(); c.oc_samples = 0;
    TEST_ASSERT_FALSE(faults_init(&c, &hooks));

    c = default_cfg(); c.v_samples = 0;
    TEST_ASSERT_FALSE(faults_init(&c, &hooks));

    c = default_cfg(); c.enc_samples = 0;
    TEST_ASSERT_FALSE(faults_init(&c, &hooks));
}

static void test_init_starts_clean(void)
{
    fault_id_t id;
    int16_t value;

    TEST_ASSERT_EQUAL_HEX32(0u, faults_get_active());
    TEST_ASSERT_EQUAL_HEX32(0u, faults_get_latched());
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_NONE, faults_get_response());
    TEST_ASSERT_FALSE(faults_pop_report(&id, &value));
    TEST_ASSERT_EQUAL_INT(0, sto_calls);
    TEST_ASSERT_EQUAL_INT(0, short_calls);
}

static void test_init_clears_previous_faults(void)
{
    faults_raise(FAULT_ID_ESTOP, 0);
    faults_config_t c = default_cfg();
    TEST_ASSERT_TRUE(faults_init(&c, &hooks));
    TEST_ASSERT_EQUAL_HEX32(0u, faults_get_latched());
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_NONE, faults_get_response());
}

//========================================================
// RESPONSE TABLE: every fault id gives its documented response
//========================================================

static void test_each_fault_gives_documented_response(void)
{
    for (int i = 0; i < (int)FAULT_COUNT; i++) {
        setUp();
        fault_id_t id = (fault_id_t)i;
        fault_response_t want = k_expected[id];

        TEST_ASSERT_EQUAL_INT_MESSAGE(want, faults_raise(id, 0), "raise() return");
        TEST_ASSERT_EQUAL_INT_MESSAGE(want, faults_get_response(), "get_response()");
        TEST_ASSERT_TRUE_MESSAGE(is_latched(id), "latched bit");
        TEST_ASSERT_EQUAL_INT_MESSAGE(want == FAULT_RESPONSE_STO ? 1 : 0, sto_calls, "sto hook calls");
        TEST_ASSERT_EQUAL_INT_MESSAGE(want == FAULT_RESPONSE_PHASE_SHORT ? 1 : 0, short_calls, "phase_short hook calls");
    }
}

static void test_raise_invalid_id_does_nothing(void)
{
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_NONE, faults_raise(FAULT_COUNT, 0));
    TEST_ASSERT_EQUAL_HEX32(0u, faults_get_latched());
    TEST_ASSERT_EQUAL_INT(0, sto_calls);
}

//========================================================
// FAST CHECKS (20 kHz ADC ISR)
//========================================================

static void test_fast_nominal_no_fault(void)
{
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_NONE, fast_n(fast_ok(), 1000));
    TEST_ASSERT_EQUAL_HEX32(0u, faults_get_latched());
    TEST_ASSERT_EQUAL_INT(0, sto_calls);
    TEST_ASSERT_EQUAL_INT(0, short_calls);
}

static void test_overcurrent_trips_on_nth_sample_and_calls_sto_in_that_call(void)
{
    faults_fast_in_t in = fast_ok();
    in.i_a = 45.0f;

    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_NONE, fast_n(in, OC_N - 1));
    TEST_ASSERT_EQUAL_INT(0, sto_calls);
    TEST_ASSERT_FALSE(is_latched(FAULT_ID_OVERCURRENT));

    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_STO, faults_check_fast(&in));
    TEST_ASSERT_EQUAL_INT(1, sto_calls);              // inside the same call
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_OVERCURRENT));
    TEST_ASSERT_TRUE(is_active(FAULT_ID_OVERCURRENT));
}

static void test_overcurrent_any_phase_either_sign(void)
{
    faults_fast_in_t in = fast_ok();
    in.i_b = -45.0f;
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_STO, fast_n(in, OC_N));

    setUp();
    in = fast_ok();
    in.i_c = 45.0f;
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_STO, fast_n(in, OC_N));
}

static void test_overcurrent_good_sample_resets_count(void)
{
    faults_fast_in_t bad = fast_ok();
    bad.i_a = 45.0f;

    fast_n(bad, OC_N - 1);
    fast_n(fast_ok(), 1);
    fast_n(bad, OC_N - 1);

    TEST_ASSERT_FALSE(is_latched(FAULT_ID_OVERCURRENT));
    TEST_ASSERT_EQUAL_INT(0, sto_calls);
}

static void test_overvoltage_phase_short(void)
{
    faults_fast_in_t in = fast_ok();
    in.v_bus = 28.0f;

    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_NONE, fast_n(in, V_N - 1));
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_PHASE_SHORT, faults_check_fast(&in));
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_OVERVOLTAGE));
    TEST_ASSERT_EQUAL_INT(1, short_calls);
    TEST_ASSERT_EQUAL_INT(0, sto_calls);
}

static void test_undervoltage_phase_short(void)
{
    faults_fast_in_t in = fast_ok();
    in.v_bus = 15.0f;

    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_NONE, fast_n(in, V_N - 1));
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_PHASE_SHORT, faults_check_fast(&in));
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_UNDERVOLTAGE));
    TEST_ASSERT_EQUAL_INT(1, short_calls);
}

static void test_voltage_glitch_shorter_than_filter_ignored(void)
{
    faults_fast_in_t in = fast_ok();
    in.v_bus = 28.0f;

    fast_n(in, V_N - 1);
    fast_n(fast_ok(), 1);
    fast_n(in, V_N - 1);

    TEST_ASSERT_EQUAL_HEX32(0u, faults_get_latched());
}

static void test_encoder_errors_phase_short(void)
{
    faults_fast_in_t in = fast_ok();
    in.encoder_ok = false;

    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_NONE, fast_n(in, ENC_N - 1));
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_PHASE_SHORT, faults_check_fast(&in));
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_ENCODER));
    TEST_ASSERT_EQUAL_INT(1, short_calls);
}

static void test_single_encoder_error_ignored(void)
{
    faults_fast_in_t bad = fast_ok();
    bad.encoder_ok = false;

    for (int i = 0; i < 100; i++) {
        faults_check_fast(&bad);
        fast_n(fast_ok(), 1);
    }
    TEST_ASSERT_FALSE(is_latched(FAULT_ID_ENCODER));
}

//========================================================
// SLOW CHECKS (1 kHz TIM6)
//========================================================

static void test_slow_nominal_no_fault(void)
{
    faults_slow_in_t in = slow_ok();
    for (int i = 0; i < 1000; i++) {
        TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_NONE, faults_check_slow(&in));
    }
    TEST_ASSERT_EQUAL_HEX32(0u, faults_get_latched());
}

static void test_overtemp_hold_no_hook(void)
{
    faults_slow_in_t in = slow_ok();
    in.temp_c = 85.0f;

    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_HOLD, faults_check_slow(&in));
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_OVERTEMP));
    TEST_ASSERT_EQUAL_INT(0, sto_calls);
    TEST_ASSERT_EQUAL_INT(0, short_calls);
}

static void test_overtemp_hysteresis(void)
{
    faults_slow_in_t in = slow_ok();

    in.temp_c = 85.0f;
    faults_check_slow(&in);
    TEST_ASSERT_TRUE(is_active(FAULT_ID_OVERTEMP));

    in.temp_c = 77.0f;                    // inside the band: still active
    faults_check_slow(&in);
    TEST_ASSERT_TRUE(is_active(FAULT_ID_OVERTEMP));
    TEST_ASSERT_FALSE(faults_clear());

    in.temp_c = 70.0f;                    // below limit - hysteresis
    faults_check_slow(&in);
    TEST_ASSERT_FALSE(is_active(FAULT_ID_OVERTEMP));
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_OVERTEMP));
    TEST_ASSERT_TRUE(faults_clear());
}

static void test_overtemp_in_band_from_below_does_not_trip(void)
{
    faults_slow_in_t in = slow_ok();
    in.temp_c = 77.0f;
    faults_check_slow(&in);
    TEST_ASSERT_FALSE(is_latched(FAULT_ID_OVERTEMP));
}

static void test_cmd_timeout_hold(void)
{
    faults_slow_in_t in = slow_ok();

    in.ms_since_cmd = 30;
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_NONE, faults_check_slow(&in));

    in.ms_since_cmd = 80;
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_HOLD, faults_check_slow(&in));
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_CMD_TIMEOUT));
    TEST_ASSERT_EQUAL_INT(0, sto_calls);
    TEST_ASSERT_EQUAL_INT(0, short_calls);
}

static void test_cmd_timeout_ignored_when_not_running(void)
{
    faults_slow_in_t in = slow_ok();
    in.running = false;
    in.ms_since_cmd = 100000;

    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_NONE, faults_check_slow(&in));
    TEST_ASSERT_FALSE(is_latched(FAULT_ID_CMD_TIMEOUT));
}

static void test_position_limit_both_sides_hold(void)
{
    faults_slow_in_t in = slow_ok();

    in.theta = 1.6f;
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_HOLD, faults_check_slow(&in));
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_POSITION_LIMIT));

    setUp();
    in.theta = -1.6f;
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_HOLD, faults_check_slow(&in));
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_POSITION_LIMIT));
}

static void test_position_back_inside_clears_active(void)
{
    faults_slow_in_t in = slow_ok();
    in.theta = 1.6f;
    faults_check_slow(&in);
    TEST_ASSERT_FALSE(faults_clear());

    in.theta = 1.0f;
    faults_check_slow(&in);
    TEST_ASSERT_FALSE(is_active(FAULT_ID_POSITION_LIMIT));
    TEST_ASSERT_TRUE(faults_clear());
}

//========================================================
// LATCHING + CLEAR
//========================================================

static void test_latch_persists_after_condition_goes_away(void)
{
    faults_fast_in_t bad = fast_ok();
    bad.i_a = 45.0f;
    fast_n(bad, OC_N);

    // current back to normal: active drops, latched stays, response stays STO
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_STO, fast_n(fast_ok(), 1000));
    TEST_ASSERT_FALSE(is_active(FAULT_ID_OVERCURRENT));
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_OVERCURRENT));
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_STO, faults_get_response());
}

static void test_clear_fails_while_condition_active(void)
{
    faults_fast_in_t bad = fast_ok();
    bad.v_bus = 15.0f;
    fast_n(bad, V_N);

    TEST_ASSERT_FALSE(faults_clear());
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_UNDERVOLTAGE));
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_PHASE_SHORT, faults_get_response());
}

static void test_clear_succeeds_after_condition_gone(void)
{
    faults_fast_in_t bad = fast_ok();
    bad.i_a = 45.0f;
    fast_n(bad, OC_N);
    fast_n(fast_ok(), 1);

    TEST_ASSERT_TRUE(faults_clear());
    TEST_ASSERT_EQUAL_HEX32(0u, faults_get_latched());
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_NONE, faults_get_response());
    TEST_ASSERT_EQUAL_INT(1, sto_calls);          // clear never calls a hook
    TEST_ASSERT_EQUAL_INT(0, short_calls);
}

static void test_clear_keeps_active_fault_but_drops_gone_one(void)
{
    faults_raise(FAULT_ID_ESTOP, 0);              // event, not active
    faults_fast_in_t bad = fast_ok();
    bad.v_bus = 15.0f;
    fast_n(bad, V_N);                             // still active

    TEST_ASSERT_FALSE(faults_clear());
    TEST_ASSERT_FALSE(is_latched(FAULT_ID_ESTOP));
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_UNDERVOLTAGE));
}

static void test_raised_event_is_not_active_and_clears(void)
{
    faults_raise(FAULT_ID_CAN_BUS_OFF, 0);
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_CAN_BUS_OFF));
    TEST_ASSERT_FALSE(is_active(FAULT_ID_CAN_BUS_OFF));
    TEST_ASSERT_TRUE(faults_clear());
    TEST_ASSERT_EQUAL_HEX32(0u, faults_get_latched());
}

static void test_clear_with_nothing_latched_returns_true(void)
{
    TEST_ASSERT_TRUE(faults_clear());
}

//========================================================
// RESPONSE ESCALATION + HOOK CALL COUNTS
//========================================================

static void test_worst_response_wins(void)
{
    faults_slow_in_t in = slow_ok();
    in.temp_c = 85.0f;
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_HOLD, faults_check_slow(&in));

    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_STO, faults_raise(FAULT_ID_ESTOP, 0));
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_STO, faults_check_slow(&in));
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_STO, faults_get_response());
}

static void test_sto_hook_called_once_for_many_sto_faults(void)
{
    faults_fast_in_t bad = fast_ok();
    bad.i_a = 45.0f;
    fast_n(bad, 100);
    faults_raise(FAULT_ID_ESTOP, 0);
    faults_raise(FAULT_ID_ESTOP, 0);
    faults_raise(FAULT_ID_CALIBRATION, 0);

    TEST_ASSERT_EQUAL_INT(1, sto_calls);
}

static void test_phase_short_then_sto_escalates(void)
{
    faults_raise(FAULT_ID_ENCODER, 0);
    TEST_ASSERT_EQUAL_INT(1, short_calls);

    faults_raise(FAULT_ID_ESTOP, 0);
    TEST_ASSERT_EQUAL_INT(1, sto_calls);
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_STO, faults_get_response());
}

static void test_sto_then_phase_short_does_not_downgrade(void)
{
    faults_raise(FAULT_ID_ESTOP, 0);
    faults_raise(FAULT_ID_ENCODER, 0);

    TEST_ASSERT_EQUAL_INT(1, sto_calls);
    TEST_ASSERT_EQUAL_INT(0, short_calls);
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_STO, faults_get_response());
}

static void test_hook_fires_again_after_clear(void)
{
    faults_raise(FAULT_ID_ESTOP, 0);
    TEST_ASSERT_TRUE(faults_clear());
    faults_raise(FAULT_ID_ESTOP, 0);

    TEST_ASSERT_EQUAL_INT(2, sto_calls);
}

//========================================================
// CAN FAULT REPORTS
//========================================================

static void test_pop_report_each_fault_once_with_value(void)
{
    faults_raise(FAULT_ID_CAN_BUS_OFF, -3);
    faults_raise(FAULT_ID_CALIBRATION, 7);

    uint32_t seen = 0u;
    fault_id_t id;
    int16_t value;

    for (int i = 0; i < 2; i++) {
        TEST_ASSERT_TRUE(faults_pop_report(&id, &value));
        TEST_ASSERT_LESS_THAN_INT((int)FAULT_COUNT, (int)id);
        TEST_ASSERT_FALSE_MESSAGE(seen & FAULT_BIT(id), "same fault reported twice");
        seen |= FAULT_BIT(id);

        if (id == FAULT_ID_CAN_BUS_OFF) {
            TEST_ASSERT_EQUAL_INT16(-3, value);
        } else {
            TEST_ASSERT_EQUAL_INT(FAULT_ID_CALIBRATION, id);
            TEST_ASSERT_EQUAL_INT16(7, value);
        }
    }
    TEST_ASSERT_FALSE(faults_pop_report(&id, &value));
}

static void test_pop_report_keeps_first_value(void)
{
    faults_raise(FAULT_ID_WATCHDOG_RESET, 11);
    faults_raise(FAULT_ID_WATCHDOG_RESET, 99);

    fault_id_t id;
    int16_t value;
    TEST_ASSERT_TRUE(faults_pop_report(&id, &value));
    TEST_ASSERT_EQUAL_INT(FAULT_ID_WATCHDOG_RESET, id);
    TEST_ASSERT_EQUAL_INT16(11, value);
    TEST_ASSERT_FALSE(faults_pop_report(&id, &value));   // re-raise while latched is not a new report
}

static void test_pop_report_does_not_clear_latch(void)
{
    faults_raise(FAULT_ID_ESTOP, 0);
    fault_id_t id;
    int16_t value;
    TEST_ASSERT_TRUE(faults_pop_report(&id, &value));
    TEST_ASSERT_TRUE(is_latched(FAULT_ID_ESTOP));
    TEST_ASSERT_EQUAL_INT(FAULT_RESPONSE_STO, faults_get_response());
}

static void test_fast_fault_is_reported(void)
{
    faults_fast_in_t bad = fast_ok();
    bad.i_a = 45.0f;
    fast_n(bad, OC_N);

    fault_id_t id;
    int16_t value;
    TEST_ASSERT_TRUE(faults_pop_report(&id, &value));
    TEST_ASSERT_EQUAL_INT(FAULT_ID_OVERCURRENT, id);
}

//========================================================
// WATCHDOG HEALTH (IWDG fed only while the 20 kHz loop runs)
//========================================================

static void test_loop_healthy_exact_count(void)
{
    fast_n(fast_ok(), 20);
    TEST_ASSERT_TRUE(faults_loop_healthy(20));
}

static void test_loop_healthy_within_tolerance(void)
{
    fast_n(fast_ok(), 18);
    TEST_ASSERT_TRUE(faults_loop_healthy(20));
    fast_n(fast_ok(), 22);
    TEST_ASSERT_TRUE(faults_loop_healthy(20));
}

static void test_loop_unhealthy_outside_tolerance(void)
{
    fast_n(fast_ok(), 17);
    TEST_ASSERT_FALSE(faults_loop_healthy(20));
    fast_n(fast_ok(), 23);
    TEST_ASSERT_FALSE(faults_loop_healthy(20));
}

static void test_loop_unhealthy_when_isr_stopped(void)
{
    TEST_ASSERT_FALSE(faults_loop_healthy(20));
}

static void test_loop_healthy_resets_count_each_call(void)
{
    fast_n(fast_ok(), 20);
    TEST_ASSERT_TRUE(faults_loop_healthy(20));
    TEST_ASSERT_FALSE(faults_loop_healthy(20));   // no ticks since the last call
}

static void test_loop_healthy_while_fault_latched(void)
{
    // a latched fault is a handled state: keep feeding the watchdog,
    // otherwise the reset would erase the latch
    faults_raise(FAULT_ID_ESTOP, 0);
    fast_n(fast_ok(), 20);
    TEST_ASSERT_TRUE(faults_loop_healthy(20));
}

//========================================================

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_init_rejects_bad_config);
    RUN_TEST(test_init_starts_clean);
    RUN_TEST(test_init_clears_previous_faults);

    RUN_TEST(test_each_fault_gives_documented_response);
    RUN_TEST(test_raise_invalid_id_does_nothing);

    RUN_TEST(test_fast_nominal_no_fault);
    RUN_TEST(test_overcurrent_trips_on_nth_sample_and_calls_sto_in_that_call);
    RUN_TEST(test_overcurrent_any_phase_either_sign);
    RUN_TEST(test_overcurrent_good_sample_resets_count);
    RUN_TEST(test_overvoltage_phase_short);
    RUN_TEST(test_undervoltage_phase_short);
    RUN_TEST(test_voltage_glitch_shorter_than_filter_ignored);
    RUN_TEST(test_encoder_errors_phase_short);
    RUN_TEST(test_single_encoder_error_ignored);

    RUN_TEST(test_slow_nominal_no_fault);
    RUN_TEST(test_overtemp_hold_no_hook);
    RUN_TEST(test_overtemp_hysteresis);
    RUN_TEST(test_overtemp_in_band_from_below_does_not_trip);
    RUN_TEST(test_cmd_timeout_hold);
    RUN_TEST(test_cmd_timeout_ignored_when_not_running);
    RUN_TEST(test_position_limit_both_sides_hold);
    RUN_TEST(test_position_back_inside_clears_active);

    RUN_TEST(test_latch_persists_after_condition_goes_away);
    RUN_TEST(test_clear_fails_while_condition_active);
    RUN_TEST(test_clear_succeeds_after_condition_gone);
    RUN_TEST(test_clear_keeps_active_fault_but_drops_gone_one);
    RUN_TEST(test_raised_event_is_not_active_and_clears);
    RUN_TEST(test_clear_with_nothing_latched_returns_true);

    RUN_TEST(test_worst_response_wins);
    RUN_TEST(test_sto_hook_called_once_for_many_sto_faults);
    RUN_TEST(test_phase_short_then_sto_escalates);
    RUN_TEST(test_sto_then_phase_short_does_not_downgrade);
    RUN_TEST(test_hook_fires_again_after_clear);

    RUN_TEST(test_pop_report_each_fault_once_with_value);
    RUN_TEST(test_pop_report_keeps_first_value);
    RUN_TEST(test_pop_report_does_not_clear_latch);
    RUN_TEST(test_fast_fault_is_reported);

    RUN_TEST(test_loop_healthy_exact_count);
    RUN_TEST(test_loop_healthy_within_tolerance);
    RUN_TEST(test_loop_unhealthy_outside_tolerance);
    RUN_TEST(test_loop_unhealthy_when_isr_stopped);
    RUN_TEST(test_loop_healthy_resets_count_each_call);
    RUN_TEST(test_loop_healthy_while_fault_latched);

    return UNITY_END();
}
