/**
 * @file safety_controller.h
 * @brief Deterministic 3-channel protection/actuation controller running on a
 *        dedicated TAL thread.
 *
 * Channels:
 *   0: TRIAC_1 (GPIO6)     + ACS71020 CS1 (U8)
 *   1: TRIAC_2 (GPIO7)     + ACS71020 CS2 (U9)
 *   2: RELAY_1 (SET=GPIO5, REST=GPIO4 latching) + ACS71020 CS3 (U10)
 *
 * Protection is automatic and local (no extra DPs):
 *   - Over-voltage / under-voltage / outage / voltage fluctuation -> all
 *     channels open, automatic recovery after the voltage stays stable for
 *     the configured stability window.
 *   - Per-channel over-current -> that channel trips open and retries
 *     automatically after a cool-down interval.
 *
 * Other threads interact only through:
 *   - safety_post_command()  (non-blocking command queue)
 *   - safety_get_snapshot()  (mutex-protected latest telemetry snapshot)
 */

#ifndef SAFETY_CONTROLLER_H
#define SAFETY_CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>
#include "platform_config.h"
#include "actuator_relay_triac.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SAFETY_CHANNEL_COUNT BOARD_NUM_CHANNELS

typedef enum {
    SAFETY_GRID_HOLD_OFF = 0, /* Voltage unstable/out-of-band or stabilizing */
    SAFETY_GRID_NORMAL   = 1, /* Grid stable within thresholds */
    SAFETY_GRID_OUTAGE   = 2, /* Brownout/outage */
    SAFETY_GRID_FAULT    = 3  /* Reserved (auto-protection no longer latches here) */
} safety_grid_state_t;

typedef struct {
    float    v_nominal_rms;
    float    max_voltage_rms;
    float    min_stable_voltage_rms;
    float    outage_voltage_rms;
    float    max_fluctuation_dv;
    uint32_t stability_window_ms;
    float    max_current_rms;
} safety_policy_t;

typedef enum {
    SAFETY_CMD_SET_CHANNEL = 0, /* channel 0..2, bool_value: desired state */
} safety_cmd_type_t;

typedef struct {
    safety_cmd_type_t type;
    uint8_t           channel;
    bool              bool_value;
} safety_command_t;

typedef struct {
    uint64_t timestamp_ms;
    float    v_rms;          /* grid reference voltage (max across sensors) */
    float    i_rms;          /* total current across the 3 channels */
    float    p_active;       /* total active power across the 3 channels */
    bool     channel_closed[SAFETY_CHANNEL_COUNT];
    bool     channel_desired[SAFETY_CHANNEL_COUNT];
    bool     channel_oc_tripped[SAFETY_CHANNEL_COUNT];
    bool     channel_sensor_ok[SAFETY_CHANNEL_COUNT];
    safety_grid_state_t grid_state;
    bool     fault_overcurrent;
    bool     fault_overvoltage;
    bool     fault_undervoltage;
    uint32_t stability_remaining_ms;
} safety_snapshot_t;

/**
 * @brief Fill a policy struct with the compile-time defaults from
 *        platform_config.h.
 */
void safety_policy_defaults(safety_policy_t *policy);

/**
 * @brief Initialise queues/mutex, initialise the three ACS71020 meters and
 *        the three actuators (safe OPEN state). Must be called after
 *        board_port_init() and TAL/timer init.
 * @return 0 on success, negative on fatal init failure
 */
int safety_controller_init(void);

/**
 * @brief Start the high-priority safety thread (10 ms tick).
 * @return 0 on success, negative on failure
 */
int safety_controller_start(void);

/**
 * @brief Post a command to the safety thread. Strictly non-blocking.
 * @return true when queued
 */
bool safety_post_command(const safety_command_t *cmd);

/**
 * @brief Copy the latest telemetry snapshot (thread-safe).
 */
void safety_get_snapshot(safety_snapshot_t *out);

/**
 * @brief Copy the active protection policy (thread-safe).
 */
void safety_get_policy(safety_policy_t *out);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_CONTROLLER_H */
