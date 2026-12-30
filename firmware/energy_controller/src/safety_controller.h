/**
 * @file safety_controller.h
 * @brief High-priority deterministic protection state machine (ported from
 *        the original Rust SafetyTask), running on a dedicated TAL thread.
 *
 * Owns the ACS71020 meter handle, the three output actuators and the FRAM
 * policy storage. Other threads interact only through:
 *   - safety_post_command()  (non-blocking command queue)
 *   - safety_get_snapshot()  (mutex-protected latest telemetry snapshot)
 */

#ifndef SAFETY_CONTROLLER_H
#define SAFETY_CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>
#include "actuator_relay_triac.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SAFETY_GRID_HOLD_OFF = 0, /* Grid present but unstable, waiting stability window */
    SAFETY_GRID_NORMAL   = 1, /* Grid stable within thresholds */
    SAFETY_GRID_OUTAGE   = 2, /* Brownout/outage, emergency relay closed */
    SAFETY_GRID_FAULT    = 3  /* Hard overcurrent/overvoltage/sensor fault, latched */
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
    SAFETY_CMD_SET_RELAY     = 0, /* bool_value: desired main triac state */
    SAFETY_CMD_SET_AUX_RELAY = 1, /* bool_value: desired GPIO5 aux relay state */
    SAFETY_CMD_EMERGENCY_TRIP = 2,
    SAFETY_CMD_CLEAR_FAULTS   = 3,
    SAFETY_CMD_UPDATE_POLICY  = 4
} safety_cmd_type_t;

typedef struct {
    safety_cmd_type_t type;
    bool              bool_value;
    safety_policy_t   policy;
} safety_command_t;

typedef struct {
    uint64_t timestamp_ms;
    float    v_rms;
    float    i_rms;
    float    p_active;
    float    p_apparent;
    float    power_factor;
    actuator_state_t    main_actuator_state;
    safety_grid_state_t grid_state;
    bool     fault_overcurrent;
    bool     fault_overvoltage;
    bool     fault_undervoltage;
    bool     stability_holdoff_alert;
    uint32_t stability_remaining_ms;
    bool     desired_relay_closed;
    bool     desired_aux_closed;
    bool     aux_relay_closed;
} safety_snapshot_t;

/**
 * @brief Fill a policy struct with the compile-time defaults from
 *        platform_config.h.
 */
void safety_policy_defaults(safety_policy_t *policy);

/**
 * @brief Initialise queues/mutex, load persisted policy from FRAM, initialise
 *        the ACS71020 meter and the three actuators (safe OPEN state).
 *        Must be called after board_port_init() and TAL/timer init.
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
