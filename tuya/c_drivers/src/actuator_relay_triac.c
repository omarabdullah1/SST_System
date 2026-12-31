/**
 * @file actuator_relay_triac.c
 * @brief Implementation of hardware-agnostic actuator driver.
 */

#include "actuator_relay_triac.h"
#include "platform_config.h"

#ifdef ACTUATOR_RELAY_PULSE_MS
#define ACTUATOR_DEFAULT_PULSE_MS ACTUATOR_RELAY_PULSE_MS
#else
#define ACTUATOR_DEFAULT_PULSE_MS 50U
#endif

static void actuator_drive_pin(const gpio_interface_t *pin,
                               bool active_high,
                               bool assert_output)
{
    if (pin == NULL || pin->set_level == NULL) {
        return;
    }
    bool level = assert_output ? active_high : !active_high;
    pin->set_level(pin->user_ctx, level);
}

static void actuator_release_coils(const actuator_handle_t *handle)
{
    actuator_drive_pin(&handle->pin_primary, handle->active_high, false);
    actuator_drive_pin(&handle->pin_secondary, handle->active_high, false);
}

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
    handle->active_high    = active_high;
    handle->pulse_width_ms = ACTUATOR_DEFAULT_PULSE_MS;
    handle->pulse_start_ms = 0U;
    handle->pulse_active   = false;
    handle->current_state  = ACTUATOR_STATE_OPEN;
    /* A latching relay's mechanical state is unknown until we pulse a coil. */
    handle->state_known    = (type != ACTUATOR_TYPE_RELAY_LATCHING);

    /* Ensure initial safe state: OPEN (both coils released for latching) */
    actuator_release_coils(handle);

    return BUS_OK;
}

bus_status_t actuator_set_state(actuator_handle_t *handle,
                                actuator_state_t state,
                                uint32_t now_ms) {
    if (!handle || !handle->pin_primary.set_level) {
        return BUS_ERR_INVALID_PARAM;
    }
    if (state != ACTUATOR_STATE_OPEN && state != ACTUATOR_STATE_CLOSED) {
        return BUS_ERR_INVALID_PARAM;
    }

    switch (handle->type) {
        case ACTUATOR_TYPE_RELAY_STATIC:
        case ACTUATOR_TYPE_TRIAC_FAST: {
            actuator_drive_pin(&handle->pin_primary,
                               handle->active_high,
                               state == ACTUATOR_STATE_CLOSED);
            handle->current_state = state;
            handle->state_known   = true;
            break;
        }

        case ACTUATOR_TYPE_RELAY_LATCHING: {
            if (handle->state_known && handle->current_state == state) {
                /* Already in requested state (pulse may still be completing) */
                break;
            }
            /* Release both coils first (break-before-make) */
            actuator_release_coils(handle);
            if (state == ACTUATOR_STATE_CLOSED) {
                /* SET coil = primary */
                actuator_drive_pin(&handle->pin_primary,
                                   handle->active_high, true);
            } else {
                /* REST coil = secondary */
                actuator_drive_pin(&handle->pin_secondary,
                                   handle->active_high, true);
            }
            handle->pulse_start_ms = now_ms;
            handle->pulse_active   = true;
            handle->current_state  = state;
            handle->state_known    = true;
            break;
        }

        default:
            return BUS_ERR_INVALID_PARAM;
    }

    return BUS_OK;
}

void actuator_tick(actuator_handle_t *handle, uint32_t now_ms) {
    if (handle == NULL || !handle->pulse_active ||
        handle->type != ACTUATOR_TYPE_RELAY_LATCHING) {
        return;
    }
    if ((uint32_t)(now_ms - handle->pulse_start_ms) >= handle->pulse_width_ms) {
        actuator_release_coils(handle);
        handle->pulse_active = false;
    }
}

void actuator_emergency_trip(actuator_handle_t *handle, uint32_t now_ms) {
    if (!handle || !handle->pin_primary.set_level) {
        return;
    }

    if (handle->type == ACTUATOR_TYPE_RELAY_LATCHING) {
        /* Force a REST coil pulse to guarantee the contact opens */
        actuator_release_coils(handle);
        actuator_drive_pin(&handle->pin_secondary, handle->active_high, true);
        handle->pulse_start_ms = now_ms;
        handle->pulse_active   = true;
    } else {
        actuator_drive_pin(&handle->pin_primary, handle->active_high, false);
    }

    handle->current_state = ACTUATOR_STATE_OPEN;
    handle->state_known   = true;
}

actuator_state_t actuator_get_state(const actuator_handle_t *handle) {
    if (!handle) return ACTUATOR_STATE_FAULT;
    return handle->current_state;
}
