#include "battery_guard.h"
#include <string.h>

static uint8_t elapsed(uint32_t now, uint32_t since, uint32_t period)
{
    return (uint32_t)(now - since) >= period;
}

static uint8_t fresh(uint32_t now, uint32_t stamp, uint32_t timeout)
{
    return (uint32_t)(now - stamp) <= timeout;
}

static uint8_t config_ok(const BgConfig *c)
{
    return c->cell_count > 0u && c->cell_count <= BG_MAX_CELLS &&
        c->pack_stop_mv > 0u && c->pack_warning_mv > c->pack_stop_mv &&
        c->pack_start_mv >= c->pack_warning_mv &&
        c->cell_stop_mv > 0u && c->cell_warning_mv > c->cell_stop_mv &&
        c->cell_start_mv >= c->cell_warning_mv &&
        c->sample_timeout_ms > 0u && c->feedback_timeout_ms > 0u &&
        c->startup_timeout_ms >= c->sample_timeout_ms &&
        c->startup_timeout_ms < 0x80000000u &&
        c->sample_timeout_ms < 0x80000000u &&
        c->feedback_timeout_ms < 0x80000000u &&
        c->low_confirm_ms < 0x80000000u &&
        c->arm_good_ms < 0x80000000u &&
        c->disable_ack_timeout_ms < 0x80000000u &&
        c->parking_timeout_ms < 0x80000000u;
}

BgConfig BatteryGuardLipo6sConfig(void)
{
    const BgConfig c = {
        .cell_count = 6u, .require_cells = 1u,
        .pack_stop_mv = 21600u, .pack_warning_mv = 22200u, .pack_start_mv = 22200u,
        .cell_stop_mv = 3500u, .cell_warning_mv = 3650u, .cell_start_mv = 3650u,
        .sample_timeout_ms = 200u, .startup_timeout_ms = 2000u,
        .low_confirm_ms = 100u, .arm_good_ms = 500u,
        .feedback_timeout_ms = 50u, .disable_ack_timeout_ms = 200u,
        .parking_timeout_ms = 0u
    };
    return c;
}

void BatteryGuardInit(BatteryGuard *g, const BgConfig *c, uint32_t now)
{
    memset(g, 0, sizeof(*g));
    g->config = *c;
    g->boot_ms = now;
    g->phase_ms = now;
    if (!config_ok(c)) {
        g->reasons = BG_REASON_BAD_CONFIG;
        g->phase = BG_CUT_REQUESTED;
    }
}

static uint8_t confirmed(BatteryGuard *g, unsigned slot, uint8_t low, uint32_t now)
{
    if (!low) {
        g->low_pending[slot] = 0u;
        return 0u;
    }
    if (!g->low_pending[slot]) {
        g->low_pending[slot] = 1u;
        g->low_since_ms[slot] = now;
    }
    return elapsed(now, g->low_since_ms[slot], g->config.low_confirm_ms);
}

static void transition(BatteryGuard *g, BgPhase phase, uint32_t now)
{
    g->phase = phase;
    g->phase_ms = now;
}

BgOutput BatteryGuardStep(BatteryGuard *g, uint32_t now,
                         const BgReading *r, const BgFeedback *f)
{
    const BgConfig *c = &g->config;
    BgOutput out = {0};
    uint8_t pack_ok = 0u, cells_ok = 0u, data_ok = 0u;
    uint8_t pack_low = 0u, cell_low = 0u, good = 0u;
    uint8_t warning = 0u;
    const uint8_t feedback_ok = f->valid && fresh(now, f->sample_ms, c->feedback_timeout_ms);

    if (config_ok(c)) {
        const uint16_t mask = (uint16_t)((1u << c->cell_count) - 1u);
        uint16_t min_cell = UINT16_MAX;
        pack_ok = r->pack_valid && fresh(now, r->pack_sample_ms, c->sample_timeout_ms) &&
                  r->pack_mv > 0u && r->pack_mv <= (uint32_t)c->cell_count * 5000u;
        cells_ok = r->cell_count == c->cell_count &&
                   (r->cell_valid_mask & mask) == mask &&
                   fresh(now, r->cells_sample_ms, c->sample_timeout_ms);
        if (cells_ok) {
            for (uint8_t i = 0u; i < c->cell_count; ++i) {
                if (r->cell_mv[i] == 0u || r->cell_mv[i] > 5000u) cells_ok = 0u;
                if (r->cell_mv[i] < min_cell) min_cell = r->cell_mv[i];
            }
        }
        data_ok = pack_ok && (cells_ok || !c->require_cells);
        pack_low = pack_ok && r->pack_mv <= c->pack_stop_mv;
        cell_low = cells_ok && min_cell <= c->cell_stop_mv;
        warning = (pack_ok && r->pack_mv <= c->pack_warning_mv) ||
                  (cells_ok && min_cell <= c->cell_warning_mv);
        good = data_ok && r->pack_mv >= c->pack_start_mv &&
               (!cells_ok || min_cell >= c->cell_start_mv);

        if (confirmed(g, 0u, pack_low, now)) g->reasons |= BG_REASON_PACK_LOW;
        if (confirmed(g, 1u, cell_low, now)) g->reasons |= BG_REASON_CELL_LOW;
        if (data_ok) g->seen_valid_data = 1u;
        else if (g->seen_valid_data || (feedback_ok && f->motors_running) ||
                 elapsed(now, g->boot_ms, c->startup_timeout_ms))
            g->reasons |= BG_REASON_DATA_LOST;
    } else {
        g->reasons |= BG_REASON_BAD_CONFIG;
        if (g->phase < BG_CUT_REQUESTED) transition(g, BG_CUT_REQUESTED, now);
    }

    if (feedback_ok && f->power_cut_confirmed) {
        if (g->phase < BG_CUT_REQUESTED) g->reasons |= BG_REASON_EXTERNAL_CUT;
        transition(g, BG_OFF_CONFIRMED, now);
    }

    if (g->phase <= BG_READY) {
        if (good && !pack_low && !cell_low) {
            if (!g->good_pending) {
                g->good_pending = 1u;
                g->good_since_ms = now;
            }
            if (elapsed(now, g->good_since_ms, c->arm_good_ms))
                g->phase = BG_READY;
        } else {
            g->good_pending = 0u;
            g->phase = BG_WAIT_DATA;
        }
        if (g->reasons != 0u) {
            if (c->parking_timeout_ms != 0u && feedback_ok &&
                f->motors_running && f->parking_available)
                transition(g, BG_STOPPING, now);
            else transition(g, BG_DISABLING, now);
        }
    }

    if (g->phase == BG_STOPPING &&
        ((feedback_ok && f->parked_confirmed) ||
         !feedback_ok || elapsed(now, g->phase_ms, c->parking_timeout_ms)))
        transition(g, BG_DISABLING, now);

    if (g->phase == BG_DISABLING) {
        /* Require a fresh acknowledgement from this disable phase. */
        const uint8_t ack = feedback_ok && f->all_motors_disabled &&
                            (int32_t)(f->sample_ms - g->phase_ms) >= 0;
        if (ack || elapsed(now, g->phase_ms, c->disable_ack_timeout_ms))
            transition(g, BG_CUT_REQUESTED, now);
    }

    out.phase = g->phase;
    out.latched_reasons = g->reasons;
    out.allow_arm = g->phase == BG_READY && g->reasons == 0u && good &&
                    feedback_ok && f->all_motors_disabled && !f->motors_running;
    out.warning = warning || g->reasons != 0u || !data_ok;
    out.request_safe_stop = g->reasons != 0u;
    out.request_motor_disable = g->phase >= BG_DISABLING;
    out.request_power_cut = g->phase >= BG_CUT_REQUESTED;
    return out;
}
