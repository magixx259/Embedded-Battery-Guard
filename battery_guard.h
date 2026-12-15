#ifndef BATTERY_GUARD_H
#define BATTERY_GUARD_H

#include <stdint.h>

#define BG_MAX_CELLS 12u

typedef enum {
    BG_WAIT_DATA = 0,
    BG_READY,
    BG_STOPPING,
    BG_DISABLING,
    BG_CUT_REQUESTED,
    BG_OFF_CONFIRMED
} BgPhase;

enum {
    BG_REASON_PACK_LOW = 1u,
    BG_REASON_CELL_LOW = 2u,
    BG_REASON_DATA_LOST = 4u,
    BG_REASON_BAD_CONFIG = 8u,
    BG_REASON_EXTERNAL_CUT = 16u
};

typedef struct {
    uint8_t cell_count;
    uint8_t require_cells;
    uint32_t pack_stop_mv, pack_warning_mv, pack_start_mv;
    uint16_t cell_stop_mv, cell_warning_mv, cell_start_mv;
    uint32_t sample_timeout_ms, startup_timeout_ms;
    uint32_t low_confirm_ms, arm_good_ms;
    uint32_t feedback_timeout_ms, disable_ack_timeout_ms;
    /* 0: parking is NOT implemented; do not delay disable for a fake landing. */
    uint32_t parking_timeout_ms;
} BgConfig;

typedef struct {
    uint32_t pack_mv, pack_sample_ms;
    uint8_t pack_valid;
    uint16_t cell_mv[BG_MAX_CELLS];
    uint16_t cell_valid_mask;
    uint8_t cell_count;
    uint32_t cells_sample_ms;
} BgReading;

typedef struct {
    uint8_t valid;
    uint32_t sample_ms;
    uint8_t motors_running;
    uint8_t all_motors_disabled;
    /* Set ONLY by a verified support/parking controller, never just small pitch. */
    uint8_t parking_available, parked_confirmed;
    /* A GPIO write or a CAN disable acknowledgement is NOT this confirmation. */
    uint8_t power_cut_confirmed;
} BgFeedback;

typedef struct {
    uint8_t allow_arm, warning;
    uint8_t request_safe_stop, request_motor_disable, request_power_cut;
    BgPhase phase;
    uint32_t latched_reasons;
} BgOutput;

typedef struct {
    BgConfig config;
    BgPhase phase;
    uint32_t reasons, boot_ms, phase_ms;
    uint32_t low_since_ms[2], good_since_ms;
    uint8_t low_pending[2], good_pending, seen_valid_data;
} BatteryGuard;

/* No HAL, GPIO, CAN, allocator, or battery-brand dependency. Values are mV. */
BgConfig BatteryGuardLipo6sConfig(void);
void BatteryGuardInit(BatteryGuard *guard, const BgConfig *config, uint32_t now_ms);
BgOutput BatteryGuardStep(BatteryGuard *guard, uint32_t now_ms,
                         const BgReading *reading, const BgFeedback *feedback);
/* Faults do not auto-clear on voltage rebound. Re-init is a manual boot action. */

#endif
