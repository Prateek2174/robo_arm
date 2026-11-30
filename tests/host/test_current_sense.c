// Current sensing: offset calibration, counts to amps / volts, phase pick, reconstruction.
// Module: #3   Milestone: M1-M2
//
// Uses the real B-G431B-ESC1 constants from board_config.h (R = 3 mOhm, G = 9.14,
// 3.3 V / 4096, VBUS ratio 10.39). Bench-supply and scope checks are pending hardware.

#include "unity.h"
#include "current_sense.h"
#include "board_config.h"
#include <math.h>
#include <string.h>

#define TOLERANCE      1e-4f
#define AMPS_TOL       1e-3f   // hand-computed values are rounded to 1 mA
#define VOLTS_TOL      0.01f
#define SUM_TOL        1e-5f   // a + b + c after reconstruction

#define K_EXPECTED     0.0293824f // A per count = 3.3 / (4096 * 9.14 * 0.003)
#define OFFSET_MID     2048.0f
#define OFFSET_REAL    2470.0f    // what the ESC1 actually reads (pat92fr/FOC2 measured ~2464-2485)
#define SENTINEL       -12345.0f

void setUp(void) {}
void tearDown(void) {}

//========================================================
// HELPERS
//========================================================

// Fill every phase with n copies of the same raw value.
static void fill_all(current_sense_offset_acc_t *acc, uint32_t n, uint16_t raw)
{
    for (uint32_t i = 0; i < n; i++)
    {
        current_sense_offset_add(acc, CURRENT_SENSE_PHASE_A, raw);
        current_sense_offset_add(acc, CURRENT_SENSE_PHASE_B, raw);
        current_sense_offset_add(acc, CURRENT_SENSE_PHASE_C, raw);
    }
}

static abc_t abc(float a, float b, float c)
{
    abc_t x = { .a = a, .b = b, .c = c };
    return x;
}

//========================================================
// COUNTS TO AMPS
//========================================================

static void test_amps_zero_at_offset(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, 0.0f, current_sense_count_to_amps(2048, OFFSET_MID));
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, 0.0f, current_sense_count_to_amps(2470, OFFSET_REAL));
}

static void test_amps_sign_is_inverted(void)
{
    // Inverting amplifier: reading BELOW the offset is positive current.
    TEST_ASSERT_FLOAT_WITHIN(AMPS_TOL, 2.938f, current_sense_count_to_amps(1948, OFFSET_MID));
    TEST_ASSERT_FLOAT_WITHIN(AMPS_TOL, -2.938f, current_sense_count_to_amps(2148, OFFSET_MID));
}

static void test_amps_one_count_is_k(void)
{
    // Ties the formula to the real board constants.
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, K_EXPECTED, current_sense_count_to_amps(2047, OFFSET_MID));
    float k_from_config = ADC_VREF / (ADC_TOTAL_STEPS * CSA_GAIN * R_SHUNT_OHM);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, k_from_config, current_sense_count_to_amps(2047, OFFSET_MID));
}

static void test_amps_uses_real_offset_not_mid_scale(void)
{
    // Same distance from the offset gives the same current, whatever the offset is.
    TEST_ASSERT_FLOAT_WITHIN(AMPS_TOL, 2.938f, current_sense_count_to_amps(2370, OFFSET_REAL));
    TEST_ASSERT_FLOAT_WITHIN(AMPS_TOL, -2.938f, current_sense_count_to_amps(2570, OFFSET_REAL));
}

static void test_amps_fractional_offset(void)
{
    // Offsets are averages, so they are floats; half a count is half of k.
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, K_EXPECTED * 0.5f, current_sense_count_to_amps(2470, 2470.5f));
}

static void test_amps_board_peak_40A(void)
{
    // 40 A is about 1362 counts from the offset.
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 40.0f, current_sense_count_to_amps(2470 - 1362, OFFSET_REAL));
    TEST_ASSERT_FLOAT_WITHIN(0.02f, -40.0f, current_sense_count_to_amps(2470 + 1362, OFFSET_REAL));
}

static void test_amps_adc_rails_do_not_wrap(void)
{
    // raw is unsigned: raw - offset must be done in float, not wrap to a huge number.
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 60.175f, current_sense_count_to_amps(0, OFFSET_MID));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -60.146f, current_sense_count_to_amps(4095, OFFSET_MID));
}

//========================================================
// COUNTS TO VBUS
//========================================================

static void test_vbus_zero(void)
{
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, 0.0f, current_sense_count_to_vbus(0));
}

static void test_vbus_known_points(void)
{
    TEST_ASSERT_FLOAT_WITHIN(VOLTS_TOL, 24.0f, current_sense_count_to_vbus(2867));  // nominal 6S
    TEST_ASSERT_FLOAT_WITHIN(VOLTS_TOL, 25.2f, current_sense_count_to_vbus(3011));  // full 6S
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 34.27f, current_sense_count_to_vbus(4095));     // ADC full scale
}

static void test_vbus_matches_config_formula(void)
{
    float expected = 2000.0f * ADC_VREF / ADC_TOTAL_STEPS * VBUS_DIV_RATIO;
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, expected, current_sense_count_to_vbus(2000));
}

//========================================================
// OFFSET ACCUMULATOR
//========================================================

static void test_offset_reset_clears_garbage(void)
{
    current_sense_offset_acc_t acc;
    memset(&acc, 0xA5, sizeof acc);  // simulate an uninitialised stack struct
    current_sense_offset_reset(&acc);
    for (int i = 0; i < 3; i++)
    {
        TEST_ASSERT_EQUAL_UINT32(0, acc.sum[i]);
        TEST_ASSERT_EQUAL_UINT32(0, acc.count[i]);
    }
}

static void test_offset_add_counts_per_phase(void)
{
    current_sense_offset_acc_t acc;
    current_sense_offset_reset(&acc);
    current_sense_offset_add(&acc, CURRENT_SENSE_PHASE_A, 2000);
    current_sense_offset_add(&acc, CURRENT_SENSE_PHASE_A, 2002);
    current_sense_offset_add(&acc, CURRENT_SENSE_PHASE_C, 2500);

    TEST_ASSERT_EQUAL_UINT32(4002, acc.sum[CURRENT_SENSE_PHASE_A]);
    TEST_ASSERT_EQUAL_UINT32(2, acc.count[CURRENT_SENSE_PHASE_A]);
    TEST_ASSERT_EQUAL_UINT32(0, acc.sum[CURRENT_SENSE_PHASE_B]);
    TEST_ASSERT_EQUAL_UINT32(0, acc.count[CURRENT_SENSE_PHASE_B]);
    TEST_ASSERT_EQUAL_UINT32(2500, acc.sum[CURRENT_SENSE_PHASE_C]);
    TEST_ASSERT_EQUAL_UINT32(1, acc.count[CURRENT_SENSE_PHASE_C]);
}

static void test_offset_add_ignores_bad_phase(void)
{
    current_sense_offset_acc_t acc;
    current_sense_offset_reset(&acc);
    current_sense_offset_add(&acc, (current_sense_phase_t)3, 2000);
    for (int i = 0; i < 3; i++)
    {
        TEST_ASSERT_EQUAL_UINT32(0, acc.sum[i]);
        TEST_ASSERT_EQUAL_UINT32(0, acc.count[i]);
    }
}

static void test_offset_finish_constant_input(void)
{
    current_sense_offset_acc_t acc;
    float off[3] = { 0 };
    current_sense_offset_reset(&acc);
    fill_all(&acc, 1000, 2470);

    TEST_ASSERT_TRUE(current_sense_offset_finish(&acc, 1000, off));
    for (int i = 0; i < 3; i++)
    {
        TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, 2470.0f, off[i]);
    }
}

static void test_offset_finish_keeps_fraction(void)
{
    // 2470 and 2471 alternating averages to 2470.5, not 2470 (integer division).
    current_sense_offset_acc_t acc;
    float off[3] = { 0 };
    current_sense_offset_reset(&acc);
    for (int i = 0; i < 500; i++)
    {
        fill_all(&acc, 1, 2470);
        fill_all(&acc, 1, 2471);
    }
    TEST_ASSERT_TRUE(current_sense_offset_finish(&acc, 1000, off));
    for (int i = 0; i < 3; i++)
    {
        TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, 2470.5f, off[i]);
    }
}

static void test_offset_finish_realistic_pair_rotation(void)
{
    // Only 2 ADCs: calibration rotates through pairs (A,B), (B,C), (A,C) with a little noise.
    // Each phase gets its own offset; noise of +/-3 counts averages out.
    static const int8_t noise[6] = { -3, 2, 0, 3, -2, 0 };
    static const uint16_t base[3] = { 2464, 2482, 2485 };
    current_sense_offset_acc_t acc;
    float off[3] = { 0 };
    current_sense_offset_reset(&acc);

    for (int i = 0; i < 1200; i++)
    {
        int pair = i % 3;
        int n = noise[i % 6];
        current_sense_phase_t p1 = (pair == 1) ? CURRENT_SENSE_PHASE_B : CURRENT_SENSE_PHASE_A;
        current_sense_phase_t p2 = (pair == 0) ? CURRENT_SENSE_PHASE_B : CURRENT_SENSE_PHASE_C;
        current_sense_offset_add(&acc, p1, (uint16_t)(base[p1] + n));
        current_sense_offset_add(&acc, p2, (uint16_t)(base[p2] - n));
    }

    TEST_ASSERT_TRUE(current_sense_offset_finish(&acc, 500, off));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 2464.0f, off[CURRENT_SENSE_PHASE_A]);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 2482.0f, off[CURRENT_SENSE_PHASE_B]);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 2485.0f, off[CURRENT_SENSE_PHASE_C]);
}

static void test_offset_finish_too_few_samples(void)
{
    current_sense_offset_acc_t acc;
    float off[3] = { 0 };
    current_sense_offset_reset(&acc);
    fill_all(&acc, 999, 2470);
    TEST_ASSERT_FALSE(current_sense_offset_finish(&acc, 1000, off));
}

static void test_offset_finish_one_phase_short(void)
{
    current_sense_offset_acc_t acc;
    float off[3] = { 0 };
    current_sense_offset_reset(&acc);
    for (int i = 0; i < 1000; i++)
    {
        current_sense_offset_add(&acc, CURRENT_SENSE_PHASE_A, 2470);
        current_sense_offset_add(&acc, CURRENT_SENSE_PHASE_B, 2470);
    }
    current_sense_offset_add(&acc, CURRENT_SENSE_PHASE_C, 2470);  // C only got 1 sample
    TEST_ASSERT_FALSE(current_sense_offset_finish(&acc, 1000, off));
}

static void test_offset_finish_rejects_dead_channel_low(void)
{
    // Stuck near 0 V (broken op-amp / missing bias).
    current_sense_offset_acc_t acc;
    float off[3] = { 0 };
    current_sense_offset_reset(&acc);
    fill_all(&acc, 1000, 100);
    TEST_ASSERT_FALSE(current_sense_offset_finish(&acc, 1000, off));
}

static void test_offset_finish_rejects_dead_channel_high(void)
{
    // Stuck near the 3.3 V rail.
    current_sense_offset_acc_t acc;
    float off[3] = { 0 };
    current_sense_offset_reset(&acc);
    fill_all(&acc, 1000, 4000);
    TEST_ASSERT_FALSE(current_sense_offset_finish(&acc, 1000, off));
}

static void test_offset_finish_window_edges(void)
{
    // Exactly on CSA_OFFSET_MIN / CSA_OFFSET_MAX passes; one count outside fails.
    current_sense_offset_acc_t acc;
    float off[3] = { 0 };

    current_sense_offset_reset(&acc);
    fill_all(&acc, 10, CSA_OFFSET_MIN);
    TEST_ASSERT_TRUE(current_sense_offset_finish(&acc, 10, off));

    current_sense_offset_reset(&acc);
    fill_all(&acc, 10, CSA_OFFSET_MAX);
    TEST_ASSERT_TRUE(current_sense_offset_finish(&acc, 10, off));

    current_sense_offset_reset(&acc);
    fill_all(&acc, 10, CSA_OFFSET_MIN - 1);
    TEST_ASSERT_FALSE(current_sense_offset_finish(&acc, 10, off));

    current_sense_offset_reset(&acc);
    fill_all(&acc, 10, CSA_OFFSET_MAX + 1);
    TEST_ASSERT_FALSE(current_sense_offset_finish(&acc, 10, off));
}

static void test_offset_finish_failure_leaves_output_untouched(void)
{
    // Header contract: "on failure offset_out is untouched".
    // A and B are fine, C is dead -> nothing may be written, not even A and B.
    current_sense_offset_acc_t acc;
    float off[3] = { SENTINEL, SENTINEL, SENTINEL };
    current_sense_offset_reset(&acc);
    for (int i = 0; i < 1000; i++)
    {
        current_sense_offset_add(&acc, CURRENT_SENSE_PHASE_A, 2470);
        current_sense_offset_add(&acc, CURRENT_SENSE_PHASE_B, 2470);
        current_sense_offset_add(&acc, CURRENT_SENSE_PHASE_C, 100);
    }
    TEST_ASSERT_FALSE(current_sense_offset_finish(&acc, 1000, off));
    for (int i = 0; i < 3; i++)
    {
        TEST_ASSERT_EQUAL_FLOAT(SENTINEL, off[i]);
    }
}

//========================================================
// PICK SKIPPED PHASE
//========================================================

static void test_pick_skips_highest_duty(void)
{
    TEST_ASSERT_EQUAL(CURRENT_SENSE_PHASE_A, current_sense_pick_skipped_phase(0.95f, 0.5f, 0.2f));
    TEST_ASSERT_EQUAL(CURRENT_SENSE_PHASE_B, current_sense_pick_skipped_phase(0.2f, 0.95f, 0.5f));
    TEST_ASSERT_EQUAL(CURRENT_SENSE_PHASE_C, current_sense_pick_skipped_phase(0.2f, 0.5f, 0.95f));
}

static void test_pick_tie_lowest_index_wins(void)
{
    TEST_ASSERT_EQUAL(CURRENT_SENSE_PHASE_A, current_sense_pick_skipped_phase(0.5f, 0.5f, 0.2f));
    TEST_ASSERT_EQUAL(CURRENT_SENSE_PHASE_B, current_sense_pick_skipped_phase(0.2f, 0.5f, 0.5f));
    TEST_ASSERT_EQUAL(CURRENT_SENSE_PHASE_A, current_sense_pick_skipped_phase(0.5f, 0.2f, 0.5f));
}

static void test_pick_all_equal_at_startup(void)
{
    // All three at 50% (zero voltage vector) -> tie rule gives A.
    TEST_ASSERT_EQUAL(CURRENT_SENSE_PHASE_A, current_sense_pick_skipped_phase(0.5f, 0.5f, 0.5f));
}

static void test_pick_small_difference(void)
{
    TEST_ASSERT_EQUAL(CURRENT_SENSE_PHASE_C, current_sense_pick_skipped_phase(0.500f, 0.500f, 0.501f));
}

//========================================================
// RECONSTRUCT
//========================================================

static void test_reconstruct_skip_c(void)
{
    abc_t out = current_sense_reconstruct(abc(2.0f, -0.5f, 0.0f), CURRENT_SENSE_PHASE_C);
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, 2.0f, out.a);
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, -0.5f, out.b);
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, -1.5f, out.c);
}

static void test_reconstruct_skip_a(void)
{
    abc_t out = current_sense_reconstruct(abc(0.0f, 3.0f, -1.0f), CURRENT_SENSE_PHASE_A);
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, -2.0f, out.a);
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, 3.0f, out.b);
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, -1.0f, out.c);
}

static void test_reconstruct_skip_b(void)
{
    abc_t out = current_sense_reconstruct(abc(-4.0f, 0.0f, 1.5f), CURRENT_SENSE_PHASE_B);
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, -4.0f, out.a);
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, 2.5f, out.b);
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, 1.5f, out.c);
}

static void test_reconstruct_overwrites_stale_slot(void)
{
    // The skipped slot may hold last cycle's reading; it must be replaced, not used.
    abc_t out = current_sense_reconstruct(abc(1.0f, 1.0f, 99.0f), CURRENT_SENSE_PHASE_C);
    TEST_ASSERT_FLOAT_WITHIN(TOLERANCE, -2.0f, out.c);
}

static void test_reconstruct_always_sums_to_zero(void)
{
    // Awkward non-round values, every choice of skipped phase.
    static const float vals[][2] = { { 1.234567f, -7.654321f }, { 39.9f, -0.001f }, { -12.5f, -12.5f } };
    for (unsigned v = 0; v < sizeof vals / sizeof vals[0]; v++)
    {
        for (int s = 0; s < 3; s++)
        {
            abc_t in = abc(0.0f, 0.0f, 0.0f);
            float *slot[3] = { &in.a, &in.b, &in.c };
            *slot[(s + 1) % 3] = vals[v][0];
            *slot[(s + 2) % 3] = vals[v][1];
            abc_t out = current_sense_reconstruct(in, (current_sense_phase_t)s);
            TEST_ASSERT_FLOAT_WITHIN(SUM_TOL, 0.0f, out.a + out.b + out.c);
        }
    }
}

//========================================================
// END TO END (one PWM cycle, no hardware)
//========================================================

static void test_cycle_raw_to_abc(void)
{
    // Calibrate, then one cycle: duties say skip C, ADCs read A and B.
    current_sense_offset_acc_t acc;
    float off[3] = { 0 };
    current_sense_offset_reset(&acc);
    fill_all(&acc, 1000, 2470);
    TEST_ASSERT_TRUE(current_sense_offset_finish(&acc, 1000, off));

    current_sense_phase_t skip = (current_sense_phase_t)current_sense_pick_skipped_phase(0.3f, 0.4f, 0.8f);
    TEST_ASSERT_EQUAL(CURRENT_SENSE_PHASE_C, skip);

    abc_t m = abc(0.0f, 0.0f, 0.0f);
    m.a = current_sense_count_to_amps(2370, off[CURRENT_SENSE_PHASE_A]);  // +2.938 A
    m.b = current_sense_count_to_amps(2520, off[CURRENT_SENSE_PHASE_B]);  // -1.469 A
    abc_t out = current_sense_reconstruct(m, skip);

    TEST_ASSERT_FLOAT_WITHIN(AMPS_TOL, 2.938f, out.a);
    TEST_ASSERT_FLOAT_WITHIN(AMPS_TOL, -1.469f, out.b);
    TEST_ASSERT_FLOAT_WITHIN(AMPS_TOL, -1.469f, out.c);
    TEST_ASSERT_FLOAT_WITHIN(SUM_TOL, 0.0f, out.a + out.b + out.c);
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_amps_zero_at_offset);
    RUN_TEST(test_amps_sign_is_inverted);
    RUN_TEST(test_amps_one_count_is_k);
    RUN_TEST(test_amps_uses_real_offset_not_mid_scale);
    RUN_TEST(test_amps_fractional_offset);
    RUN_TEST(test_amps_board_peak_40A);
    RUN_TEST(test_amps_adc_rails_do_not_wrap);

    RUN_TEST(test_vbus_zero);
    RUN_TEST(test_vbus_known_points);
    RUN_TEST(test_vbus_matches_config_formula);

    RUN_TEST(test_offset_reset_clears_garbage);
    RUN_TEST(test_offset_add_counts_per_phase);
    RUN_TEST(test_offset_add_ignores_bad_phase);
    RUN_TEST(test_offset_finish_constant_input);
    RUN_TEST(test_offset_finish_keeps_fraction);
    RUN_TEST(test_offset_finish_realistic_pair_rotation);
    RUN_TEST(test_offset_finish_too_few_samples);
    RUN_TEST(test_offset_finish_one_phase_short);
    RUN_TEST(test_offset_finish_rejects_dead_channel_low);
    RUN_TEST(test_offset_finish_rejects_dead_channel_high);
    RUN_TEST(test_offset_finish_window_edges);
    RUN_TEST(test_offset_finish_failure_leaves_output_untouched);

    RUN_TEST(test_pick_skips_highest_duty);
    RUN_TEST(test_pick_tie_lowest_index_wins);
    RUN_TEST(test_pick_all_equal_at_startup);
    RUN_TEST(test_pick_small_difference);

    RUN_TEST(test_reconstruct_skip_c);
    RUN_TEST(test_reconstruct_skip_a);
    RUN_TEST(test_reconstruct_skip_b);
    RUN_TEST(test_reconstruct_overwrites_stale_slot);
    RUN_TEST(test_reconstruct_always_sums_to_zero);

    RUN_TEST(test_cycle_raw_to_abc);

    return UNITY_END();
}
