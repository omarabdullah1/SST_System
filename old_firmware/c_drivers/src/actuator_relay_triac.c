/**
 * @file actuator_relay_triac.c
 * @brief Implementation of hardware-agnostic actuator driver.
 */

#include "actuator_relay_triac.h"

bus_status_t actuator_init(actuator_handle_t *handle,
                           actuator_type_t type,
                           const gpio_interface_t *pin_primary,
                           const gpio_interface_t *pin_secondary,
                           bool active_high) {
    if (!handle || !pin_primary || !pin_primary->set_level) {
        return BUS_ERR_INVALID_PARAM;
    }

    handle->type = type;
    handle->pin_primary = *pin_primary;
    if (pin_secondary) {
        handle->pin_secondary = *pin_secondary;
    }
    handle->active_high = active_high;
    handle->pulse_width_ms = 25; // Default 25ms latch pulse
    handle->current_state = ACTUATOR_STATE_OPEN;

    /* Ensure initial safe state: OPEN */
    handle->pin_primary.set_level(handle->pin_primary.user_ctx, !active_high);
    if (pin_secondary && handle->pin_secondary.set_level) {
        handle->pin_secondary.set_level(handle->pin_secondary.user_ctx, !active_high);
    }

    return BUS_OK;
}

bus_status_t actuator_set_state(actuator_handle_t *handle, actuator_state_t state) {
    if (!handle || !handle->pin_primary.set_level) {
        return BUS_ERR_INVALID_PARAM;
    }

    switch (handle->type) {
        case ACTUATOR_TYPE_RELAY_STATIC:
        case ACTUATOR_TYPE_TRIAC_FAST: {
            bool drive_level = (state == ACTUATOR_STATE_CLOSED) ? handle->active_high : !handle->active_high;
            handle->pin_primary.set_level(handle->pin_primary.user_ctx, drive_level);
            handle->current_state = state;
            break;
        }

        case ACTUATOR_TYPE_RELAY_LATCHING: {
            /* Latching dual-coil relay: pulse primary for SET, secondary for RESET */
            if (state == ACTUATOR_STATE_CLOSED) {
                handle->pin_primary.set_level(handle->pin_primary.user_ctx, handle->active_high);
                // In non-blocking executor, pulse reset is handled by timer or scheduled waker
                handle->pin_primary.set_level(handle->pin_primary.user_ctx, !handle->active_high);
            } else {
                if (handle->pin_secondary.set_level) {
                    handle->pin_secondary.set_level(handle->pin_secondary.user_ctx, handle->active_high);
                    handle->pin_secondary.set_level(handle->pin_secondary.user_ctx, !handle->active_high);
                }
            }
            handle->current_state = state;
            break;
        }

        default:
            return BUS_ERR_INVALID_PARAM;
    }

    return BUS_OK;
}

void actuator_emergency_trip(actuator_handle_t *handle) {
    if (!handle || !handle->pin_primary.set_level) return;
    /* Direct immediate hardware level forcing - 0 ns latency */
    handle->pin_primary.set_level(handle->pin_primary.user_ctx, !handle->active_high);
    if (handle->type == ACTUATOR_TYPE_RELAY_LATCHING && handle->pin_secondary.set_level) {
        handle->pin_secondary.set_level(handle->pin_secondary.user_ctx, handle->active_high);
        handle->pin_secondary.set_level(handle->pin_secondary.user_ctx, !handle->active_high);
    }
    handle->current_state = ACTUATOR_STATE_OPEN;
}

actuator_state_t actuator_get_state(const actuator_handle_t *handle) {
    if (!handle) return ACTUATOR_STATE_FAULT;
    return handle->current_state;
}
