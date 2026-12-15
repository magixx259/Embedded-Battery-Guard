#include "battery_guard.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(c) do { if (!(c)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

static BatteryGuard g;
static BgConfig c;
static BgReading r;
static BgFeedback f;
static unsigned passed;

static void setup(uint32_t now)
{
    c = BatteryGuardLipo6sConfig();
    memset(&r, 0, sizeof(r));
    memset(&f, 0, sizeof(f));
    r.pack_valid = 1u;
    r.pack_mv = 23400u;
    r.cell_count = 6u;
    r.cell_valid_mask = 0x3fu;
    for (unsigned i = 0; i < 6; ++i) r.cell_mv[i] = 3900u;
    f.valid = 1u;
    f.all_motors_disabled = 1u;
    BatteryGuardInit(&g, &c, now);
}

static BgOutput step(uint32_t now)
{
    r.pack_sample_ms = now;
    r.cells_sample_ms = now;
    f.sample_ms = now;
    return BatteryGuardStep(&g, now, &r, &f);
}

static void test_healthy_and_stale_feedback(void)
{
    BgOutput o;
    setup(0u);
    CHECK(!step(0u).allow_arm);
    CHECK(!step(499u).allow_arm);
    CHECK(step(500u).allow_arm);
    r.pack_sample_ms = r.cells_sample_ms = 600u;
    o = BatteryGuardStep(&g, 600u, &r, &f);
    CHECK(!o.allow_arm); /* Motor acknowledgement has aged beyond 50 ms. */
    f.motors_running = 1u;
    f.all_motors_disabled = 0u;
    CHECK(!step(601u).allow_arm);
    ++passed;
}

static void test_pack_boundary_and_rebound_latch(void)
{
    BgOutput o;
    setup(0u);
    step(0u);
    CHECK(step(500u).allow_arm);
    f.motors_running = 1u; f.all_motors_disabled = 0u;
    r.pack_mv = 21600u;
    CHECK(!step(600u).allow_arm);
    CHECK(step(699u).latched_reasons == 0u);
    o = step(700u);
    CHECK(o.latched_reasons & BG_REASON_PACK_LOW);
    CHECK(o.request_motor_disable && !o.request_power_cut);
    r.pack_mv = 25000u;
    o = step(701u);
    CHECK(o.request_motor_disable && !o.allow_arm);
    f.motors_running = 0u; f.all_motors_disabled = 1u;
    o = step(702u);
    CHECK(o.request_power_cut && o.phase == BG_CUT_REQUESTED);
    f.power_cut_confirmed = 1u;
    CHECK(step(703u).phase == BG_OFF_CONFIRMED);
    ++passed;
}

static void test_one_cell_with_good_total(void)
{
    for (unsigned i = 0u; i < 6u; ++i) {
        setup(0u);
        r.pack_mv = 23000u;
        r.cell_mv[i] = 3500u;
        step(0u);
        CHECK(step(99u).latched_reasons == 0u);
        BgOutput o = step(100u);
        CHECK(o.latched_reasons & BG_REASON_CELL_LOW);
        CHECK(!(o.latched_reasons & BG_REASON_PACK_LOW));
        CHECK(o.request_power_cut); /* Already disabled, fresh acknowledgement. */
    }
    ++passed;
}

static void test_one_mv_above_and_both_boundaries(void)
{
    setup(0u);
    r.pack_mv = 21601u; r.cell_mv[0] = 3501u;
    step(0u);
    CHECK(step(1000u).latched_reasons == 0u);
    r.pack_mv = 21600u; r.cell_mv[0] = 3500u;
    step(1001u);
    CHECK(step(1101u).latched_reasons == (BG_REASON_PACK_LOW | BG_REASON_CELL_LOW));
    ++passed;
}

static void test_short_sag_and_independent_timers(void)
{
    setup(0u);
    step(0u); step(500u);
    r.pack_mv = 21600u;
    step(600u);
    r.pack_mv = 23400u;
    CHECK(step(650u).latched_reasons == 0u);
    r.cell_mv[0] = 3500u;
    CHECK(step(651u).latched_reasons == 0u);
    CHECK(step(750u).latched_reasons == 0u);
    CHECK(step(751u).latched_reasons == BG_REASON_CELL_LOW);
    ++passed;
}

static void test_missing_cells_not_estimated(void)
{
    setup(0u);
    r.cell_count = 0u;
    r.cell_valid_mask = 0u;
    CHECK(!step(0u).allow_arm);
    CHECK(!step(1000u).allow_arm);
    BgOutput o = step(2000u);
    CHECK(o.latched_reasons & BG_REASON_DATA_LOST);
    CHECK(o.request_power_cut);
    ++passed;
}

static void test_cell_wire_fault_and_count(void)
{
    setup(0u);
    step(0u); step(500u);
    r.cell_valid_mask &= (uint16_t)~4u;
    CHECK(step(501u).latched_reasons & BG_REASON_DATA_LOST);
    setup(0u);
    step(0u); step(500u);
    r.cell_count = 5u;
    CHECK(step(501u).latched_reasons & BG_REASON_DATA_LOST);
    ++passed;
}

static void test_stale_sensor_while_running(void)
{
    setup(0u);
    step(0u); step(500u);
    f.motors_running = 1u; f.all_motors_disabled = 0u;
    f.sample_ms = 701u;
    BgOutput o = BatteryGuardStep(&g, 701u, &r, &f);
    CHECK(o.latched_reasons & BG_REASON_DATA_LOST);
    CHECK(o.request_motor_disable && !o.request_power_cut);
    CHECK(step(901u).request_power_cut);
    ++passed;
}

static void test_disable_ack_timeout_and_old_ack(void)
{
    setup(0u);
    f.motors_running = 1u; f.all_motors_disabled = 0u;
    r.pack_mv = 21600u;
    step(0u);
    CHECK(step(100u).phase == BG_DISABLING);
    f.all_motors_disabled = 1u;
    f.sample_ms = 99u;
    r.pack_sample_ms = r.cells_sample_ms = 101u;
    CHECK(!BatteryGuardStep(&g, 101u, &r, &f).request_power_cut);
    f.all_motors_disabled = 0u;
    CHECK(!step(299u).request_power_cut);
    CHECK(step(300u).request_power_cut);
    ++passed;
}

static void test_future_parking_hook(void)
{
    setup(0u);
    c.parking_timeout_ms = 400u;
    BatteryGuardInit(&g, &c, 0u);
    f.motors_running = 1u; f.all_motors_disabled = 0u; f.parking_available = 1u;
    r.pack_mv = 21600u;
    step(0u);
    BgOutput o = step(100u);
    CHECK(o.phase == BG_STOPPING && o.request_safe_stop);
    CHECK(!o.request_motor_disable && !o.request_power_cut);
    f.parked_confirmed = 1u;
    CHECK(step(101u).phase == BG_DISABLING);
    f.all_motors_disabled = 1u; f.motors_running = 0u;
    CHECK(step(102u).request_power_cut);
    ++passed;
}

static void test_parking_cannot_delay_forever(void)
{
    setup(0u);
    c.parking_timeout_ms = 400u;
    BatteryGuardInit(&g, &c, 0u);
    f.motors_running = 1u; f.all_motors_disabled = 0u; f.parking_available = 1u;
    r.pack_mv = 21600u;
    step(0u); step(100u);
    CHECK(step(499u).phase == BG_STOPPING);
    CHECK(step(500u).phase == BG_DISABLING);
    CHECK(step(700u).request_power_cut);
    ++passed;
}

static void test_parking_feedback_loss(void)
{
    setup(0u);
    c.parking_timeout_ms = 400u;
    BatteryGuardInit(&g, &c, 0u);
    f.motors_running = 1u; f.all_motors_disabled = 0u; f.parking_available = 1u;
    r.pack_mv = 21600u;
    step(0u); step(100u);
    f.valid = 0u;
    CHECK(step(101u).phase == BG_DISABLING);
    CHECK(step(301u).request_power_cut);
    ++passed;
}

static void test_default_does_not_claim_parking(void)
{
    setup(0u);
    f.motors_running = 1u; f.all_motors_disabled = 0u; f.parking_available = 1u;
    r.pack_mv = 21600u;
    step(0u);
    CHECK(step(100u).phase == BG_DISABLING); /* Default parking_timeout is zero. */
    ++passed;
}

static void test_bad_config_is_fail_closed(void)
{
    setup(0u);
    c.cell_count = 0u; c.disable_ack_timeout_ms = UINT32_MAX;
    BatteryGuardInit(&g, &c, 0u);
    BgOutput o = step(0u);
    CHECK(o.latched_reasons & BG_REASON_BAD_CONFIG);
    CHECK(o.request_power_cut && !o.allow_arm);
    ++passed;
}

static void test_external_cut_is_latched(void)
{
    setup(0u);
    f.power_cut_confirmed = 1u;
    BgOutput o = step(0u);
    CHECK(o.phase == BG_OFF_CONFIRMED);
    CHECK(o.latched_reasons & BG_REASON_EXTERNAL_CUT);
    f.power_cut_confirmed = 0u;
    CHECK(step(1000u).phase == BG_OFF_CONFIRMED);
    CHECK(!step(2000u).allow_arm);
    ++passed;
}

static void test_tick_wrap(void)
{
    const uint32_t t = UINT32_MAX - 50u;
    setup(t);
    r.pack_mv = 21600u;
    step(t);
    CHECK(step(t + 99u).latched_reasons == 0u);
    CHECK(step(t + 100u).latched_reasons & BG_REASON_PACK_LOW);
    ++passed;
}

int main(void)
{
    test_healthy_and_stale_feedback();
    test_pack_boundary_and_rebound_latch();
    test_one_cell_with_good_total();
    test_one_mv_above_and_both_boundaries();
    test_short_sag_and_independent_timers();
    test_missing_cells_not_estimated();
    test_cell_wire_fault_and_count();
    test_stale_sensor_while_running();
    test_disable_ack_timeout_and_old_ack();
    test_future_parking_hook();
    test_parking_cannot_delay_forever();
    test_parking_feedback_loss();
    test_default_does_not_claim_parking();
    test_bad_config_is_fail_closed();
    test_external_cut_is_latched();
    test_tick_wrap();
    printf("PASS: %u battery-guard scenario groups\n", passed);
    return 0;
}
