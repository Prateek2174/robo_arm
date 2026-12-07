// Params: save/load round trip, CRC, version, range and power-loss behaviour.
// Module: #13   Milestone: M2
//
// Done when (robot-arm-todo.md): save/load round trip, corrupted CRC -> defaults,
// version mismatch -> defaults, interrupted write keeps the previous copy.
//
// The flash here is a RAM fake that behaves like the G431 (RM0440):
//   - erase sets a whole 2 KB page to 0xFF
//   - writes are 64-bit double words, 8-byte aligned, only into erased (0xFF) flash
//   - a write budget simulates power loss: after N double words nothing more is written,
//     and the dword that was being programmed is left "torn" (garbage + bad ECC)
// Real flash has per-double-word ECC: READING a torn dword raises an ECC error (NMI).
// The CRC alone would reject a torn record, but only after reading it. Writing the
// payload first and the header last means boot sees an erased header and never
// reads the torn payload dword. The fake counts reads of torn dwords to check that.
//
// If params.c calls calibration_is_valid(), add this line (without the leading "x"):
// x HOST_TEST_LINKS: calibration

#include "unity.h"
#include "params.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

//----------- FAKE FLASH -----------//

#define FAKE_PAGE0 0u
#define FAKE_PAGE1 PARAMS_PAGE_SIZE

static struct {
    uint8_t  mem[2 * PARAMS_PAGE_SIZE];
    int32_t  budget;             // dwords left before "power loss", -1 = unlimited
    bool     power_lost;
    uint32_t erases;
    uint32_t writes;
    uint32_t overwrite_attempts; // write into non-erased flash
    uint32_t bad_accesses;       // misaligned, out of range, or erase of a non-page address
    bool     has_torn;
    uint32_t torn_addr;          // dword left half-programmed by the power loss
    uint32_t torn_reads;         // reads touching it (an ECC NMI on the real chip)
} fake;

static bool fake_erase_page(uint32_t page_addr)
{
    if (fake.power_lost) {
        return false;
    }
    if (page_addr != FAKE_PAGE0 && page_addr != FAKE_PAGE1) {
        fake.bad_accesses++;
        return false;
    }
    memset(&fake.mem[page_addr], 0xFF, PARAMS_PAGE_SIZE);
    if (fake.has_torn && fake.torn_addr >= page_addr && fake.torn_addr < page_addr + PARAMS_PAGE_SIZE) {
        fake.has_torn = false;
    }
    fake.erases++;
    return true;
}

static bool fake_write_dword(uint32_t addr, uint64_t value)
{
    if (fake.power_lost) {
        return false;
    }
    if ((addr % 8u) != 0u || addr + 8u > sizeof(fake.mem)) {
        fake.bad_accesses++;
        return false;
    }
    if (fake.budget == 0) {
        // Power dies mid-program: some bits landed, ECC doesn't match.
        uint64_t garbage = value ^ 0x00FF00FF00FF00FFull;
        memcpy(&fake.mem[addr], &garbage, 8u);
        fake.has_torn   = true;
        fake.torn_addr  = addr;
        fake.power_lost = true;
        return false;
    }
    for (uint32_t i = 0; i < 8u; i++) {
        if (fake.mem[addr + i] != 0xFF) {
            fake.overwrite_attempts++;
            return false;
        }
    }
    memcpy(&fake.mem[addr], &value, 8u); // little endian, same as the Cortex-M4
    fake.writes++;
    if (fake.budget > 0) {
        fake.budget--;
    }
    return true;
}

static void fake_read(uint32_t addr, void *dst, uint32_t len)
{
    if (addr + len > sizeof(fake.mem)) {
        fake.bad_accesses++;
        memset(dst, 0xFF, len);
        return;
    }
    if (fake.has_torn && addr < fake.torn_addr + 8u && fake.torn_addr < addr + len) {
        fake.torn_reads++;
    }
    memcpy(dst, &fake.mem[addr], len);
}

static const params_flash_t flash = {
    .erase_page  = fake_erase_page,
    .write_dword = fake_write_dword,
    .read        = fake_read,
    .page_addr   = { FAKE_PAGE0, FAKE_PAGE1 },
};

static void fake_reset(void)
{
    memset(&fake, 0, sizeof(fake));
    memset(fake.mem, 0xFF, sizeof(fake.mem));
    fake.budget = -1;
}

static void fake_power_restored(void)
{
    fake.power_lost = false;
    fake.budget = -1;
}

//----------- HELPERS -----------//

#define RECORD_DWORDS ((sizeof(params_header_t) + sizeof(params_t) + 7u) / 8u)

// A valid, non-default set of values.
static void make_custom(params_t *p)
{
    params_get_defaults(p);
    p->node_id            = 3;
    p->calibrated         = true;
    p->cal.pole_pairs     = 7;
    p->cal.dir            = -1;
    p->cal.theta_offset   = 1.234f;
    p->cal.offset_ref     = CALIBRATION_REF_ABSOLUTE;
    p->gains.cur_kp       = 0.35f;
    p->gains.cur_ki       = 420.0f;
    p->gains.vel_kp       = 0.8f;
    p->gains.vel_ki       = 12.0f;
    p->gains.pos_kp       = 25.0f;
    p->limits.torque_max  = 6.0f;
    p->limits.iq_max      = 12.0f;
    p->limits.vel_max     = 3.0f;
    p->limits.accel_max   = 10.0f;
    p->limits.pos_min     = -1.5f;
    p->limits.pos_max     = 1.5f;
}

static void assert_params_equal(const params_t *e, const params_t *a)
{
    TEST_ASSERT_EQUAL_UINT8(e->node_id, a->node_id);
    TEST_ASSERT_EQUAL(e->calibrated, a->calibrated);
    TEST_ASSERT_EQUAL_UINT8(e->cal.pole_pairs, a->cal.pole_pairs);
    TEST_ASSERT_EQUAL_INT8(e->cal.dir, a->cal.dir);
    TEST_ASSERT_EQUAL_FLOAT(e->cal.theta_offset, a->cal.theta_offset);
    TEST_ASSERT_EQUAL(e->cal.offset_ref, a->cal.offset_ref);
    TEST_ASSERT_EQUAL_FLOAT(e->gains.cur_kp, a->gains.cur_kp);
    TEST_ASSERT_EQUAL_FLOAT(e->gains.cur_ki, a->gains.cur_ki);
    TEST_ASSERT_EQUAL_FLOAT(e->gains.vel_kp, a->gains.vel_kp);
    TEST_ASSERT_EQUAL_FLOAT(e->gains.vel_ki, a->gains.vel_ki);
    TEST_ASSERT_EQUAL_FLOAT(e->gains.pos_kp, a->gains.pos_kp);
    TEST_ASSERT_EQUAL_FLOAT(e->limits.torque_max, a->limits.torque_max);
    TEST_ASSERT_EQUAL_FLOAT(e->limits.iq_max, a->limits.iq_max);
    TEST_ASSERT_EQUAL_FLOAT(e->limits.vel_max, a->limits.vel_max);
    TEST_ASSERT_EQUAL_FLOAT(e->limits.accel_max, a->limits.accel_max);
    TEST_ASSERT_EQUAL_FLOAT(e->limits.pos_min, a->limits.pos_min);
    TEST_ASSERT_EQUAL_FLOAT(e->limits.pos_max, a->limits.pos_max);
}

static void assert_loaded_defaults(void)
{
    params_t d;
    params_get_defaults(&d);
    assert_params_equal(&d, params_get());
}

// Which page holds a record with this sequence number (-1 if none). Reads the
// header directly, so it doesn't depend on params.c's own parsing.
static int page_with_sequence(uint32_t seq)
{
    for (int i = 0; i < 2; i++) {
        params_header_t h;
        memcpy(&h, &fake.mem[flash.page_addr[i]], sizeof(h));
        if (h.magic == PARAMS_MAGIC && h.sequence == seq) {
            return i;
        }
    }
    return -1;
}

// Builds a record by hand (test backdoor, no write_dword) so a test can create
// records params_save() would never write: wrong version, wrong size, bad values.
static void write_raw_record(int page, uint16_t version, uint16_t size, uint32_t seq, const params_t *p)
{
    params_header_t h;
    memset(&h, 0, sizeof(h));
    h.magic    = PARAMS_MAGIC;
    h.version  = version;
    h.size     = size;
    h.sequence = seq;

    uint32_t crc = params_crc32(0, &h, (uint32_t)offsetof(params_header_t, crc));
    h.crc = params_crc32(crc, p, sizeof(params_t));

    uint8_t *base = &fake.mem[flash.page_addr[page]];
    memset(base, 0xFF, PARAMS_PAGE_SIZE);
    memcpy(base, &h, sizeof(h));
    memcpy(base + sizeof(h), p, sizeof(params_t));
}

static void set_and_save(const params_t *p)
{
    TEST_ASSERT_TRUE(params_set(p));
    TEST_ASSERT_TRUE(params_save());
}

void setUp(void)
{
    fake_reset();
}

void tearDown(void)
{
    // Rules every test must respect, whatever it checked.
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, fake.overwrite_attempts, "wrote into non-erased flash");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, fake.bad_accesses, "misaligned/out-of-range flash access");
}

//----------- CRC -----------//

static void test_crc32_check_value(void)
{
    // CRC-32/ISO-HDLC (zlib, Ethernet) check value from the CRC catalogue.
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, params_crc32(0, "123456789", 9));
}

static void test_crc32_chains(void)
{
    uint32_t crc = params_crc32(0, "12345", 5);
    crc = params_crc32(crc, "6789", 4);
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, crc);
}

static void test_crc32_of_nothing_is_zero(void)
{
    TEST_ASSERT_EQUAL_HEX32(0u, params_crc32(0, "", 0));
}

//----------- DEFAULTS -----------//

static void test_defaults_are_safe(void)
{
    params_t d;
    params_get_defaults(&d);
    TEST_ASSERT_EQUAL_UINT8(PARAMS_NODE_ID_UNCONFIGURED, d.node_id);
    TEST_ASSERT_FALSE(d.calibrated);
    TEST_ASSERT_TRUE(params_in_range(&d));
}

static void test_empty_flash_gives_defaults(void)
{
    TEST_ASSERT_EQUAL(PARAMS_DEFAULT_EMPTY, params_init(&flash));
    assert_loaded_defaults();
    TEST_ASSERT_EQUAL_UINT32(0, fake.erases);   // booting never erases
    TEST_ASSERT_EQUAL_UINT32(0, fake.writes);   // ...or writes
}

//----------- SET -----------//

static void test_set_updates_ram_only(void)
{
    params_t p;
    make_custom(&p);
    params_init(&flash);

    TEST_ASSERT_TRUE(params_set(&p));
    assert_params_equal(&p, params_get());
    TEST_ASSERT_EQUAL_UINT32(0, fake.erases);
    TEST_ASSERT_EQUAL_UINT32(0, fake.writes);
}

static void test_set_rejects_out_of_range_and_keeps_old_values(void)
{
    params_t good;
    make_custom(&good);
    params_init(&flash);
    TEST_ASSERT_TRUE(params_set(&good));

    params_t bad;

    bad = good; bad.gains.vel_kp = NAN;
    TEST_ASSERT_FALSE(params_set(&bad));

    bad = good; bad.limits.torque_max = INFINITY;
    TEST_ASSERT_FALSE(params_set(&bad));

    bad = good; bad.node_id = 0;
    TEST_ASSERT_FALSE(params_set(&bad));

    bad = good; bad.node_id = 0x80;
    TEST_ASSERT_FALSE(params_set(&bad));

    bad = good; bad.cal.pole_pairs = 0;          // calibrated = true here
    TEST_ASSERT_FALSE(params_set(&bad));

    bad = good; bad.cal.dir = 0;
    TEST_ASSERT_FALSE(params_set(&bad));

    bad = good; bad.limits.pos_min = 2.0f;       // min > max
    TEST_ASSERT_FALSE(params_set(&bad));

    bad = good; bad.limits.torque_max = -1.0f;   // a negative clamp is meaningless
    TEST_ASSERT_FALSE(params_set(&bad));

    TEST_ASSERT_FALSE(params_set(NULL));

    assert_params_equal(&good, params_get());    // nothing above changed the RAM copy
}

static void test_uncalibrated_set_ignores_cal_fields(void)
{
    params_t p;
    params_get_defaults(&p);
    p.calibrated = false;
    p.cal.pole_pairs = 0;   // garbage is fine while not calibrated
    params_init(&flash);
    TEST_ASSERT_TRUE(params_set(&p));
}

//----------- SAVE / LOAD -----------//

static void test_save_load_round_trip(void)
{
    params_t p;
    make_custom(&p);
    params_init(&flash);
    set_and_save(&p);

    TEST_ASSERT_EQUAL_UINT32(1, fake.erases);
    TEST_ASSERT_EQUAL_UINT32(RECORD_DWORDS, fake.writes);

    // "Reboot": a fresh init must find the same values.
    TEST_ASSERT_EQUAL(PARAMS_OK, params_init(&flash));
    assert_params_equal(&p, params_get());
}

static void test_record_layout_matches_header(void)
{
    params_t p;
    make_custom(&p);
    params_init(&flash);
    set_and_save(&p);

    int page = page_with_sequence(1);
    TEST_ASSERT_TRUE_MESSAGE(page >= 0, "first save should have sequence 1");

    params_header_t h;
    memcpy(&h, &fake.mem[flash.page_addr[page]], sizeof(h));
    TEST_ASSERT_EQUAL_HEX32(PARAMS_MAGIC, h.magic);
    TEST_ASSERT_EQUAL_UINT16(PARAMS_VERSION, h.version);
    TEST_ASSERT_EQUAL_UINT16(sizeof(params_t), h.size);

    // Padding after the payload up to the dword boundary stays erased.
    uint32_t end = (uint32_t)(sizeof(params_header_t) + sizeof(params_t));
    for (uint32_t i = end; i < RECORD_DWORDS * 8u; i++) {
        TEST_ASSERT_EQUAL_HEX8(0xFF, fake.mem[flash.page_addr[page] + i]);
    }
}

static void test_saves_alternate_pages_and_keep_the_previous_copy(void)
{
    params_t a, b, c;
    make_custom(&a);
    b = a; b.gains.pos_kp = 30.0f;
    c = a; c.gains.pos_kp = 35.0f;

    params_init(&flash);
    set_and_save(&a);
    int page_a = page_with_sequence(1);
    TEST_ASSERT_TRUE(page_a >= 0);

    uint8_t before[PARAMS_PAGE_SIZE];
    memcpy(before, &fake.mem[flash.page_addr[page_a]], PARAMS_PAGE_SIZE);

    set_and_save(&b);
    int page_b = page_with_sequence(2);
    TEST_ASSERT_EQUAL(1 - page_a, page_b);       // went to the other page
    TEST_ASSERT_EQUAL_MEMORY(before, &fake.mem[flash.page_addr[page_a]], PARAMS_PAGE_SIZE); // untouched

    set_and_save(&c);
    TEST_ASSERT_EQUAL(page_a, page_with_sequence(3)); // overwrote the oldest
    TEST_ASSERT_EQUAL(page_b, page_with_sequence(2)); // newest-but-one survives

    TEST_ASSERT_EQUAL_UINT32(3, fake.erases);    // exactly one erase per save
}

static void test_newest_sequence_wins(void)
{
    params_t a, b;
    make_custom(&a);
    b = a; b.gains.pos_kp = 30.0f;

    params_init(&flash);
    set_and_save(&a);
    set_and_save(&b);

    TEST_ASSERT_EQUAL(PARAMS_OK, params_init(&flash));
    assert_params_equal(&b, params_get());
}

static void test_newest_wins_whichever_page_it_is_in(void)
{
    params_t older, newer;
    make_custom(&older);
    newer = older; newer.node_id = 9;

    // Page 1 holds the newer one this time, and the numbers aren't 1 and 2.
    write_raw_record(0, PARAMS_VERSION, sizeof(params_t), 41, &older);
    write_raw_record(1, PARAMS_VERSION, sizeof(params_t), 42, &newer);
    TEST_ASSERT_EQUAL(PARAMS_OK, params_init(&flash));
    assert_params_equal(&newer, params_get());

    // The next save continues the count and replaces the older page.
    TEST_ASSERT_TRUE(params_save());
    TEST_ASSERT_EQUAL(0, page_with_sequence(43));
}

static void test_save_after_empty_boot_then_reload(void)
{
    // Boot on blank flash, save the defaults, reboot: now a real record.
    TEST_ASSERT_EQUAL(PARAMS_DEFAULT_EMPTY, params_init(&flash));
    TEST_ASSERT_TRUE(params_save());
    TEST_ASSERT_EQUAL(PARAMS_OK, params_init(&flash));
    assert_loaded_defaults();
}

//----------- CORRUPTION -----------//

static void test_corrupted_payload_gives_defaults(void)
{
    params_t p;
    make_custom(&p);
    params_init(&flash);
    set_and_save(&p);

    int page = page_with_sequence(1);
    fake.mem[flash.page_addr[page] + sizeof(params_header_t) + 4u] ^= 0x01; // one bit

    TEST_ASSERT_EQUAL(PARAMS_DEFAULT_CORRUPT, params_init(&flash));
    assert_loaded_defaults();
}

static void test_corrupted_crc_field_gives_defaults(void)
{
    params_t p;
    make_custom(&p);
    params_init(&flash);
    set_and_save(&p);

    int page = page_with_sequence(1);
    fake.mem[flash.page_addr[page] + offsetof(params_header_t, crc)] ^= 0x80;

    TEST_ASSERT_EQUAL(PARAMS_DEFAULT_CORRUPT, params_init(&flash));
    assert_loaded_defaults();
}

static void test_corrupted_sequence_is_covered_by_crc(void)
{
    // If the CRC didn't cover the header, a flipped sequence bit could make a
    // stale copy look like the newest one.
    params_t p;
    make_custom(&p);
    params_init(&flash);
    set_and_save(&p);

    int page = page_with_sequence(1);
    fake.mem[flash.page_addr[page] + offsetof(params_header_t, sequence) + 3u] ^= 0x40;

    TEST_ASSERT_EQUAL(PARAMS_DEFAULT_CORRUPT, params_init(&flash));
}

static void test_corrupted_newest_falls_back_to_older(void)
{
    params_t a, b;
    make_custom(&a);
    b = a; b.gains.pos_kp = 30.0f;

    params_init(&flash);
    set_and_save(&a);
    set_and_save(&b);

    int page_b = page_with_sequence(2);
    fake.mem[flash.page_addr[page_b] + sizeof(params_header_t)] ^= 0xFF;

    TEST_ASSERT_EQUAL(PARAMS_OK, params_init(&flash)); // a valid copy was found
    assert_params_equal(&a, params_get());
}

static void test_wrong_size_is_corrupt(void)
{
    params_t p;
    make_custom(&p);
    // Valid CRC over sizeof(params_t) bytes, but the header claims another size.
    write_raw_record(0, PARAMS_VERSION, (uint16_t)(sizeof(params_t) - 4u), 1, &p);

    TEST_ASSERT_EQUAL(PARAMS_DEFAULT_CORRUPT, params_init(&flash));
    assert_loaded_defaults();
}

static void test_huge_size_does_not_read_past_the_page(void)
{
    params_t p;
    make_custom(&p);
    write_raw_record(0, PARAMS_VERSION, 0xFFF0u, 1, &p);

    TEST_ASSERT_EQUAL(PARAMS_DEFAULT_CORRUPT, params_init(&flash));
    // tearDown also checks there were no out-of-range reads.
}

//----------- VERSION -----------//

static void test_unknown_version_gives_defaults(void)
{
    params_t p;
    make_custom(&p);
    write_raw_record(0, (uint16_t)(PARAMS_VERSION + 50u), sizeof(params_t), 1, &p);

    TEST_ASSERT_EQUAL(PARAMS_DEFAULT_VERSION, params_init(&flash));
    assert_loaded_defaults();
}

static void test_unknown_version_does_not_hide_an_older_valid_copy(void)
{
    params_t good, future;
    make_custom(&good);
    future = good; future.node_id = 9;

    write_raw_record(0, PARAMS_VERSION, sizeof(params_t), 1, &good);
    write_raw_record(1, (uint16_t)(PARAMS_VERSION + 50u), sizeof(params_t), 2, &future);

    TEST_ASSERT_EQUAL(PARAMS_OK, params_init(&flash));
    assert_params_equal(&good, params_get());
}

//----------- RANGE -----------//

static void test_good_crc_bad_value_gives_defaults(void)
{
    params_t p;
    make_custom(&p);
    p.cal.pole_pairs = 0;   // calibrated = true, so this is invalid
    write_raw_record(0, PARAMS_VERSION, sizeof(params_t), 1, &p);

    TEST_ASSERT_EQUAL(PARAMS_DEFAULT_RANGE, params_init(&flash));
    assert_loaded_defaults();
}

static void test_good_crc_nan_gives_defaults(void)
{
    params_t p;
    make_custom(&p);
    p.gains.cur_kp = NAN;
    write_raw_record(0, PARAMS_VERSION, sizeof(params_t), 1, &p);

    TEST_ASSERT_EQUAL(PARAMS_DEFAULT_RANGE, params_init(&flash));
    assert_loaded_defaults();
}

//----------- POWER LOSS -----------//

// Power dies after 0, 1, ... dwords of the second save. Every time, the next
// boot must still load the first save. Then one full save must win.
static void test_interrupted_write_keeps_previous_copy(void)
{
    params_t a, b;
    make_custom(&a);
    b = a; b.gains.pos_kp = 30.0f; b.node_id = 5;

    params_init(&flash);
    set_and_save(&a);

    static uint8_t snapshot[sizeof(fake.mem)];
    memcpy(snapshot, fake.mem, sizeof(snapshot));

    const int32_t header_dwords = (int32_t)(sizeof(params_header_t) / 8u);
    char msg[64];
    for (int32_t budget = 0; budget < (int32_t)RECORD_DWORDS; budget++) {
        memcpy(fake.mem, snapshot, sizeof(snapshot));
        fake.has_torn = false;
        fake.torn_reads = 0;
        fake_power_restored();

        TEST_ASSERT_EQUAL(PARAMS_OK, params_init(&flash));
        TEST_ASSERT_TRUE(params_set(&b));

        fake.budget = budget;
        snprintf(msg, sizeof(msg), "power lost after %ld dwords", (long)budget);
        TEST_ASSERT_FALSE_MESSAGE(params_save(), msg);

        fake_power_restored();  // "reboot"
        TEST_ASSERT_EQUAL_MESSAGE(PARAMS_OK, params_init(&flash), msg);
        assert_params_equal(&a, params_get());

        // Tear inside the payload: the header is still erased, so boot must
        // not have read the torn dword. (A tear in the header itself can't be
        // avoided by ordering; on target that's the ECC/NMI handler's job.)
        if (budget < (int32_t)RECORD_DWORDS - header_dwords) {
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, fake.torn_reads, msg);
        }
    }

    // Enough budget for the whole record: the new copy wins.
    memcpy(fake.mem, snapshot, sizeof(snapshot));
    fake.has_torn = false;
    fake_power_restored();
    params_init(&flash);
    TEST_ASSERT_TRUE(params_set(&b));
    fake.budget = (int32_t)RECORD_DWORDS;
    TEST_ASSERT_TRUE(params_save());
    fake_power_restored();
    TEST_ASSERT_EQUAL(PARAMS_OK, params_init(&flash));
    assert_params_equal(&b, params_get());
}

static void test_failed_save_keeps_ram_copy(void)
{
    // A failed save must not throw away what the user set.
    params_t p;
    make_custom(&p);
    params_init(&flash);
    TEST_ASSERT_TRUE(params_set(&p));

    fake.budget = 2;
    TEST_ASSERT_FALSE(params_save());
    assert_params_equal(&p, params_get());
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_crc32_check_value);
    RUN_TEST(test_crc32_chains);
    RUN_TEST(test_crc32_of_nothing_is_zero);

    RUN_TEST(test_defaults_are_safe);
    RUN_TEST(test_empty_flash_gives_defaults);

    RUN_TEST(test_set_updates_ram_only);
    RUN_TEST(test_set_rejects_out_of_range_and_keeps_old_values);
    RUN_TEST(test_uncalibrated_set_ignores_cal_fields);

    RUN_TEST(test_save_load_round_trip);
    RUN_TEST(test_record_layout_matches_header);
    RUN_TEST(test_saves_alternate_pages_and_keep_the_previous_copy);
    RUN_TEST(test_newest_sequence_wins);
    RUN_TEST(test_newest_wins_whichever_page_it_is_in);
    RUN_TEST(test_save_after_empty_boot_then_reload);

    RUN_TEST(test_corrupted_payload_gives_defaults);
    RUN_TEST(test_corrupted_crc_field_gives_defaults);
    RUN_TEST(test_corrupted_sequence_is_covered_by_crc);
    RUN_TEST(test_corrupted_newest_falls_back_to_older);
    RUN_TEST(test_wrong_size_is_corrupt);
    RUN_TEST(test_huge_size_does_not_read_past_the_page);

    RUN_TEST(test_unknown_version_gives_defaults);
    RUN_TEST(test_unknown_version_does_not_hide_an_older_valid_copy);

    RUN_TEST(test_good_crc_bad_value_gives_defaults);
    RUN_TEST(test_good_crc_nan_gives_defaults);

    RUN_TEST(test_interrupted_write_keeps_previous_copy);
    RUN_TEST(test_failed_save_keeps_ram_copy);

    return UNITY_END();
}
