// Close sequence, overlap, precharge timeouts, weld / fail-to-close, fault latch, now_ms wrap.
// Module: #37   Milestone: M5

#include "unity.h"
#include "contactor.h"
#include <stdint.h>

// Unity calls these around every test. Each test builds its own contactor.
void setUp(void) {}
void tearDown(void) {}

#define V_PACK      (24.0f)
#define V_LOW       (5.0f)     // bus still charging (well under 95%)
#define V_DONE      (23.5f)    // 97.9% of V_PACK, past the 95% line

static const contactor_config_t cfg = {
    .precharge_timeout_ms     = 500,
    .precharge_min_time_ms    = 50,
    .k1_operate_max_time_ms   = 50,
    .k1_release_max_time_ms   = 30,
    .precharge_complete_ratio = 0.95f,
    .v_pack_min               = 10.0f,
};

//========================================================
// HELPERS
//========================================================

static contactor_inputs_t inputs(float v_pack, float v_bus, bool aux)
{
    contactor_inputs_t in = { .v_pack = v_pack, .v_bus = v_bus, .k1_aux_closed = aux };
    return in;
}

// one tick at time t
static contactor_outputs_t tick(contactor_t *c, contactor_inputs_t in, contactor_cmd_t cmd, uint32_t t)
{
    contactor_outputs_t out;
    contactor_update(c, &in, cmd, t, &out);
    return out;
}

// n ticks, 1 ms apart, starting at *t; *t ends one past the last tick. returns the last outputs.
static contactor_outputs_t run(contactor_t *c, contactor_inputs_t in, contactor_cmd_t cmd, uint32_t *t, uint32_t n)
{
    contactor_outputs_t out = {0};
    for (uint32_t i = 0; i < n; i++) {
        out = tick(c, in, cmd, (*t)++);
    }
    return out;
}

static void assert_coils(contactor_outputs_t out, bool k1, bool k2)
{
    TEST_ASSERT_EQUAL_MESSAGE(k1, out.k1_coil, "k1_coil");
    TEST_ASSERT_EQUAL_MESSAGE(k2, out.k2_coil, "k2_coil");
}

// drives a fresh contactor from OPEN to CLOSED starting at *t (normal sequence)
static void drive_to_closed(contactor_t *c, uint32_t *t)
{
    run(c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, t, 1);                         // OPEN -> PRECHARGING
    run(c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, t, cfg.precharge_min_time_ms); // charging
    run(c, inputs(V_PACK, V_DONE, false), CONTACTOR_CMD_CLOSE, t, 1);                        // -> HANDOVER
    run(c, inputs(V_PACK, V_PACK, true), CONTACTOR_CMD_CLOSE, t, cfg.k1_operate_max_time_ms + 1); // -> CLOSED
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_CLOSED, contactor_get_state(c));
}

//========================================================
// INIT / IDLE
//========================================================

static void test_init_starts_open_no_fault(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_OPEN, contactor_get_state(&c));
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_NONE, contactor_get_fault(&c));
}

static void test_init_first_update_both_coils_off(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);

    contactor_outputs_t out = tick(&c, inputs(V_PACK, 0.0f, false), CONTACTOR_CMD_OPEN, 0);
    assert_coils(out, false, false);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_OPEN, out.state);
}

static void test_open_cmd_held_stays_open(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    contactor_outputs_t out = run(&c, inputs(V_PACK, 0.0f, false), CONTACTOR_CMD_OPEN, &t, 2000);
    assert_coils(out, false, false);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_OPEN, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_NONE, out.fault);
}

//========================================================
// NORMAL CLOSE SEQUENCE
//========================================================

static void test_close_starts_precharge_k2_only(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 1);      // OPEN -> PRECHARGING
    contactor_outputs_t out = run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 10);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_PRECHARGING, out.state);
    assert_coils(out, false, true);     // K1 must never close onto an uncharged bus
}

static void test_precharge_done_moves_to_handover_both_on(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 1);
    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, cfg.precharge_min_time_ms);
    run(&c, inputs(V_PACK, V_DONE, false), CONTACTOR_CMD_CLOSE, &t, 1);    // crosses 95% after min time
    contactor_outputs_t out = run(&c, inputs(V_PACK, V_PACK, false), CONTACTOR_CMD_CLOSE, &t, 1);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_HANDOVER, out.state);
    assert_coils(out, true, true);
}

static void test_handover_holds_k2_for_operate_time(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 1);
    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, cfg.precharge_min_time_ms);
    run(&c, inputs(V_PACK, V_DONE, false), CONTACTOR_CMD_CLOSE, &t, 1);    // enters HANDOVER here

    // K1 contacts closed (aux true) early, but K2 must still stay on for the full operate time
    uint32_t overlap_ms = 0;
    contactor_outputs_t out;
    do {
        out = tick(&c, inputs(V_PACK, V_PACK, true), CONTACTOR_CMD_CLOSE, t++);
        if (out.k1_coil && out.k2_coil) overlap_ms++;
    } while (out.state == CONTACTOR_STATE_HANDOVER && overlap_ms < 1000);

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(cfg.k1_operate_max_time_ms, overlap_ms);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(cfg.k1_operate_max_time_ms + 2, overlap_ms);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_CLOSED, out.state);
}

static void test_closed_k1_only(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    drive_to_closed(&c, &t);
    contactor_outputs_t out = run(&c, inputs(V_PACK, V_PACK, true), CONTACTOR_CMD_CLOSE, &t, 1000);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_CLOSED, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_NONE, out.fault);
    assert_coils(out, true, false);
}

//========================================================
// OPEN WINS (from every state, same tick)
//========================================================

static void test_open_during_precharging_same_tick(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 20);
    contactor_outputs_t out = tick(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_OPEN, t++);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_OPEN, out.state);
    assert_coils(out, false, false);
}

static void test_open_during_handover_same_tick(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 1);
    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, cfg.precharge_min_time_ms);
    run(&c, inputs(V_PACK, V_DONE, false), CONTACTOR_CMD_CLOSE, &t, 1);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_HANDOVER, contactor_get_state(&c));

    contactor_outputs_t out = tick(&c, inputs(V_PACK, V_PACK, false), CONTACTOR_CMD_OPEN, t++);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_OPEN, out.state);
    assert_coils(out, false, false);
}

static void test_open_from_closed_same_tick(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    drive_to_closed(&c, &t);
    contactor_outputs_t out = tick(&c, inputs(V_PACK, V_PACK, true), CONTACTOR_CMD_OPEN, t++);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_OPEN, out.state);
    assert_coils(out, false, false);
}

//========================================================
// PRECHARGE FAULTS
//========================================================

static void test_precharge_timeout_when_bus_never_rises(void)
{
    // short downstream: V_bus stays low forever
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    contactor_outputs_t out = run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, cfg.precharge_timeout_ms + 10);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_FAULT, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_PRECHARGE_TIMEOUT, out.fault);
    assert_coils(out, false, false);    // K2 off: R_pre must not keep cooking
}

static void test_precharge_not_timed_out_just_before_limit(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 1);   // enter PRECHARGING at t=0
    contactor_outputs_t out = run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, cfg.precharge_timeout_ms - 5);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_PRECHARGING, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_NONE, out.fault);
}

static void test_precharge_too_fast(void)
{
    // bus already at pack voltage right after K2 closes ---> nothing connected, or bus sense broken
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 1);   // OPEN -> PRECHARGING
    contactor_outputs_t out = run(&c, inputs(V_PACK, V_PACK, false), CONTACTOR_CMD_CLOSE, &t, 5);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_FAULT, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_PRECHARGE_TOO_FAST, out.fault);
    assert_coils(out, false, false);
}

static void test_dead_vpack_sensor_never_counts_as_done(void)
{
    // v_pack and v_bus both read 0 V: 0 >= 0.95*0 must NOT count as precharged
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    run(&c, inputs(0.0f, 0.0f, false), CONTACTOR_CMD_CLOSE, &t, 1);
    contactor_outputs_t out = run(&c, inputs(0.0f, 0.0f, false), CONTACTOR_CMD_CLOSE, &t, cfg.precharge_min_time_ms + 10);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_PRECHARGING, out.state);   // not HANDOVER, not TOO_FAST

    out = run(&c, inputs(0.0f, 0.0f, false), CONTACTOR_CMD_CLOSE, &t, cfg.precharge_timeout_ms);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_PRECHARGE_TIMEOUT, out.fault);
}

//========================================================
// FEEDBACK FAULTS (aux contact)
//========================================================

static void test_failed_to_close_in_handover(void)
{
    // K1 coil on, but aux never closes (coil open circuit, contactor dead)
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 1);
    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, cfg.precharge_min_time_ms);
    run(&c, inputs(V_PACK, V_DONE, false), CONTACTOR_CMD_CLOSE, &t, 1);   // -> HANDOVER

    // just before the operate time: still waiting, no fault yet
    contactor_outputs_t out = run(&c, inputs(V_PACK, V_DONE, false), CONTACTOR_CMD_CLOSE, &t, cfg.k1_operate_max_time_ms - 5);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_HANDOVER, out.state);

    out = run(&c, inputs(V_PACK, V_DONE, false), CONTACTOR_CMD_CLOSE, &t, 10);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_FAULT, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_FAILED_TO_CLOSE, out.fault);
    assert_coils(out, false, false);
}

static void test_aux_drops_out_while_closed(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    drive_to_closed(&c, &t);
    // aux opens while K1 is commanded on. If you add a 2-3 sample debounce, raise n to match.
    contactor_outputs_t out = run(&c, inputs(V_PACK, V_PACK, false), CONTACTOR_CMD_CLOSE, &t, 5);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_FAULT, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_FAILED_TO_CLOSE, out.fault);
    assert_coils(out, false, false);
}

static void test_normal_release_is_not_a_weld(void)
{
    // after OPEN, the aux takes a few ms to open: that's normal, inside the release time
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    drive_to_closed(&c, &t);
    run(&c, inputs(V_PACK, V_PACK, true), CONTACTOR_CMD_OPEN, &t, cfg.k1_release_max_time_ms - 10);
    contactor_outputs_t out = run(&c, inputs(V_PACK, 0.0f, false), CONTACTOR_CMD_OPEN, &t, 500);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_OPEN, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_NONE, out.fault);
}

static void test_weld_detected_after_release_time(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    drive_to_closed(&c, &t);
    // OPEN commanded and HELD every tick (normal idle), but aux never opens
    contactor_outputs_t out = run(&c, inputs(V_PACK, V_PACK, true), CONTACTOR_CMD_OPEN, &t, cfg.k1_release_max_time_ms + 10);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_FAULT, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_WELDED, out.fault);
    assert_coils(out, false, false);
}

static void test_weld_not_reported_before_release_time(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    drive_to_closed(&c, &t);
    contactor_outputs_t out = run(&c, inputs(V_PACK, V_PACK, true), CONTACTOR_CMD_OPEN, &t, cfg.k1_release_max_time_ms - 5);

    TEST_ASSERT_EQUAL(CONTACTOR_STATE_OPEN, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_NONE, out.fault);
}

//========================================================
// FAULT LATCH + CLEAR
//========================================================

static void test_fault_latches_ignores_commands(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, cfg.precharge_timeout_ms + 10);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_FAULT, contactor_get_state(&c));

    // aux is open, so a self-clearing bug would leave FAULT here. CLOSE held for 2 s must not retry.
    contactor_outputs_t out = run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 2000);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_FAULT, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_PRECHARGE_TIMEOUT, out.fault);
    assert_coils(out, false, false);

    // OPEN does not clear it either
    out = run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_OPEN, &t, 100);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_FAULT, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_PRECHARGE_TIMEOUT, out.fault);
}

static void test_clear_fault_refused_while_welded(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    drive_to_closed(&c, &t);
    run(&c, inputs(V_PACK, V_PACK, true), CONTACTOR_CMD_OPEN, &t, cfg.k1_release_max_time_ms + 10);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_WELDED, contactor_get_fault(&c));

    contactor_inputs_t in = inputs(V_PACK, V_PACK, true);   // still welded
    TEST_ASSERT_FALSE(contactor_clear_fault(&c, &in, t));
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_FAULT, contactor_get_state(&c));
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_WELDED, contactor_get_fault(&c));
}

static void test_clear_fault_then_close_again(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, cfg.precharge_timeout_ms + 10);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_FAULT, contactor_get_state(&c));

    contactor_inputs_t in = inputs(V_PACK, 0.0f, false);
    TEST_ASSERT_TRUE(contactor_clear_fault(&c, &in, t));
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_OPEN, contactor_get_state(&c));
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_NONE, contactor_get_fault(&c));

    // the full sequence works again after a clear
    drive_to_closed(&c, &t);
}

static void test_clear_fault_with_no_fault_returns_false(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);

    contactor_inputs_t in = inputs(V_PACK, 0.0f, false);
    TEST_ASSERT_FALSE(contactor_clear_fault(&c, &in, 0));
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_OPEN, contactor_get_state(&c));
}

//========================================================
// now_ms WRAP
//========================================================

static void test_full_sequence_across_now_ms_wrap(void)
{
    // start 20 ms before uint32 rollover: precharge, handover and closed all straddle the wrap
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = UINT32_MAX - 20u;

    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_OPEN, &t, 5);
    drive_to_closed(&c, &t);

    TEST_ASSERT_TRUE(t < 1000u);    // really did wrap
    contactor_outputs_t out = run(&c, inputs(V_PACK, V_PACK, true), CONTACTOR_CMD_CLOSE, &t, 100);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_CLOSED, out.state);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_NONE, out.fault);
}

static void test_precharge_timeout_across_now_ms_wrap(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = UINT32_MAX - 100u;

    run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 1);
    contactor_outputs_t out = run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, cfg.precharge_timeout_ms - 5);
    TEST_ASSERT_EQUAL(CONTACTOR_STATE_PRECHARGING, out.state);   // no false timeout at the wrap

    out = run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 20);
    TEST_ASSERT_EQUAL(CONTACTOR_FAULT_PRECHARGE_TIMEOUT, out.fault);
}

//========================================================
// OUTPUTS MATCH GETTERS
//========================================================

static void test_outputs_match_getters(void)
{
    contactor_t c;
    contactor_init(&c, &cfg);
    uint32_t t = 0;

    contactor_outputs_t out = run(&c, inputs(V_PACK, V_LOW, false), CONTACTOR_CMD_CLOSE, &t, 30);
    TEST_ASSERT_EQUAL(contactor_get_state(&c), out.state);
    TEST_ASSERT_EQUAL(contactor_get_fault(&c), out.fault);
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_init_starts_open_no_fault);
    RUN_TEST(test_init_first_update_both_coils_off);
    RUN_TEST(test_open_cmd_held_stays_open);

    RUN_TEST(test_close_starts_precharge_k2_only);
    RUN_TEST(test_precharge_done_moves_to_handover_both_on);
    RUN_TEST(test_handover_holds_k2_for_operate_time);
    RUN_TEST(test_closed_k1_only);

    RUN_TEST(test_open_during_precharging_same_tick);
    RUN_TEST(test_open_during_handover_same_tick);
    RUN_TEST(test_open_from_closed_same_tick);

    RUN_TEST(test_precharge_timeout_when_bus_never_rises);
    RUN_TEST(test_precharge_not_timed_out_just_before_limit);
    RUN_TEST(test_precharge_too_fast);
    RUN_TEST(test_dead_vpack_sensor_never_counts_as_done);

    RUN_TEST(test_failed_to_close_in_handover);
    RUN_TEST(test_aux_drops_out_while_closed);
    RUN_TEST(test_normal_release_is_not_a_weld);
    RUN_TEST(test_weld_detected_after_release_time);
    RUN_TEST(test_weld_not_reported_before_release_time);

    RUN_TEST(test_fault_latches_ignores_commands);
    RUN_TEST(test_clear_fault_refused_while_welded);
    RUN_TEST(test_clear_fault_then_close_again);
    RUN_TEST(test_clear_fault_with_no_fault_returns_false);

    RUN_TEST(test_full_sequence_across_now_ms_wrap);
    RUN_TEST(test_precharge_timeout_across_now_ms_wrap);

    RUN_TEST(test_outputs_match_getters);

    return UNITY_END();
}
