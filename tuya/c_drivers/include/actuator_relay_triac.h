/**
 * @file actuator_relay_triac.h
 * @brief Hardware-Agnostic Actuator Driver (Latching/Non-latching Relays & Triacs).
 *
 * Provides safe, deterministic actuation interfaces with built-in interlocks
 * and non-blocking pulse timing for dual-coil latching relays.
 */

#ifndef ACTUATOR_RELAY_TRIAC_H
#define ACTUATOR_RELAY_TRIAC_H

#include "bus_interface.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ACTUATOR_TYPE_RELAY_STATIC,    /**< Standard SPST/SPDT relay (continuous coil drive) */
    ACTUATOR_TYPE_RELAY_LATCHING,  /**< Dual-coil magnetic latching relay (pulse drive) */
    ACTUATOR_TYPE_TRIAC_FAST       /**< Solid-state triac / optocoupler for microsecond cutoff */
} actuator_type_t;

typedef enum {
    ACTUATOR_STATE_OPEN = 0,       /**< Circuit broken / load unpowered (safe state) */
    ACTUATOR_STATE_CLOSED = 1,     /**< Circuit closed / load powered */
    ACTUATOR_STATE_FAULT = 2       /**< Interlock trip / welded contact detected */
} actuator_state_t;

typedef struct {
    actuator_type_t  type;
    gpio_interface_t pin_primary;   /**< Drive pin (static/triac) or SET coil (latching) */
    gpio_interface_t pin_secondary; /**< RESET/REST coil for latching relay, or unused */
    uint32_t         pulse_width_ms;/**< Pulse duration for latching relay */
    uint32_t         pulse_start_ms;/**< Timestamp when the active coil pulse started */
    bool             active_high;
    bool             pulse_active;
    bool             state_known;
    actuator_state_t current_state;
} actuator_handle_t;

/**
 * @brief Initialize an actuator instance and force the safe OPEN pin levels.
 */
bus_status_t actuator_init(actuator_handle_t *handle,
                           actuator_type_t type,
                           const gpio_interface_t *pin_primary,
                           const gpio_interface_t *pin_secondary,
                           bool active_high);

/**
 * @brief Command actuator state (Closed/Open). Non-blocking.
 *
 * For latching relays this starts a SET (primary) or REST (secondary) coil
 * pulse that must be completed by actuator_tick(). Static/triac outputs are
 * driven immediately.
 *
 * @param now_ms Monotonic timestamp in milliseconds
 */
bus_status_t actuator_set_state(actuator_handle_t *handle,
                                actuator_state_t state,
                                uint32_t now_ms);

/**
 * @brief Advance the non-blocking latching-relay pulse timer.
 *        Must be called periodically (e.g. every safety tick) with now_ms.
 */
void actuator_tick(actuator_handle_t *handle, uint32_t now_ms);

/**
 * @brief Emergency Cutoff (Trips actuator immediately to OPEN/safe state).
 *        For latching relays this forces a REST coil pulse.
 */
void actuator_emergency_trip(actuator_handle_t *handle, uint32_t now_ms);

/**
 * @brief Query current actuator state
 */
actuator_state_t actuator_get_state(const actuator_handle_t *handle);

#ifdef __cplusplus
}
#endif

#endif /* ACTUATOR_RELAY_TRIAC_H */
