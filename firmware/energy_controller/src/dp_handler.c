/**
 * @file dp_handler.c
 * @brief Tuya Data Point (DP) mapping for the energy controller.
 *
 * DP table (must match the product schema defined on iot.tuya.com):
 *   1    switch          bool   rw  main output (triac GPIO2)
 *   18   cur_voltage     value  ro  V * 10 (scale 1)
 *   19   cur_power       value  ro  W * 10 (scale 1)
 *   20   cur_current     value  ro  mA
 *   102  switch_aux      bool   rw  aux load relay (GPIO5)
 *   103  emergency_trip  bool   rw  momentary: true trips, device echoes false
 *   104  clear_faults    bool   rw  momentary: true clears, device echoes false
 *   105  power_factor    value  ro  |PF| * 1000 (scale 3)
 *   106  grid_state      enum   ro  0 hold-off, 1 normal, 2 outage, 3 fault
 *   107  fault           bitmap ro  bit0 OC, bit1 OV, bit2 UV, bit3 hold-off
 */

#include "dp_handler.h"
#include "app_config.h"
#include "safety_controller.h"

#include "tal_api.h"
#include "tuya_iot_dp.h"

#include <string.h>

enum {
    DP_IDX_SWITCH = 0,
    DP_IDX_SWITCH_AUX,
    DP_IDX_EMERGENCY_TRIP,
    DP_IDX_CLEAR_FAULTS,
    DP_IDX_CUR_VOLTAGE,
    DP_IDX_CUR_POWER,
    DP_IDX_CUR_CURRENT,
    DP_IDX_POWER_FACTOR,
    DP_IDX_GRID_STATE,
    DP_IDX_FAULT,
    DP_IDX_COUNT
};

_Static_assert((int)DP_IDX_COUNT == (int)APP_DP_COUNT,
               "APP_DP_COUNT must match the DP index table");

static THREAD_HANDLE s_telemetry_thread = NULL;

/* ============================================================================
 * Value conversion helpers (no libm dependency)
 * ============================================================================ */
static int32_t round_to_i32(float v)
{
    if (v >= 0.0f) {
        return (int32_t)(v + 0.5f);
    }
    return (int32_t)(v - 0.5f);
}

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* ============================================================================
 * Snapshot -> DP objects
 * ============================================================================ */
static void fill_dp_array(const safety_snapshot_t *snap,
                          dp_obj_t dps[APP_DP_COUNT])
{
    memset(dps, 0, sizeof(dp_obj_t) * APP_DP_COUNT);

    /* Main output: report the ACTUAL triac state */
    dps[DP_IDX_SWITCH].id              = DP_ID_SWITCH;
    dps[DP_IDX_SWITCH].type            = PROP_BOOL;
    dps[DP_IDX_SWITCH].value.dp_bool   =
        (snap->main_actuator_state == ACTUATOR_STATE_CLOSED);

    /* Auxiliary load relay (GPIO5): actual state */
    dps[DP_IDX_SWITCH_AUX].id            = DP_ID_SWITCH_AUX;
    dps[DP_IDX_SWITCH_AUX].type          = PROP_BOOL;
    dps[DP_IDX_SWITCH_AUX].value.dp_bool = snap->aux_relay_closed;

    /* Momentary commands always echo false */
    dps[DP_IDX_EMERGENCY_TRIP].id            = DP_ID_EMERGENCY_TRIP;
    dps[DP_IDX_EMERGENCY_TRIP].type          = PROP_BOOL;
    dps[DP_IDX_EMERGENCY_TRIP].value.dp_bool = false;

    dps[DP_IDX_CLEAR_FAULTS].id            = DP_ID_CLEAR_FAULTS;
    dps[DP_IDX_CLEAR_FAULTS].type          = PROP_BOOL;
    dps[DP_IDX_CLEAR_FAULTS].value.dp_bool = false;

    /* Analog telemetry */
    dps[DP_IDX_CUR_VOLTAGE].id            = DP_ID_CUR_VOLTAGE;
    dps[DP_IDX_CUR_VOLTAGE].type          = PROP_VALUE;
    dps[DP_IDX_CUR_VOLTAGE].value.dp_value = clamp_i32(
        round_to_i32(snap->v_rms * 10.0f), DP_CUR_VOLTAGE_MIN, DP_CUR_VOLTAGE_MAX);

    dps[DP_IDX_CUR_POWER].id            = DP_ID_CUR_POWER;
    dps[DP_IDX_CUR_POWER].type          = PROP_VALUE;
    dps[DP_IDX_CUR_POWER].value.dp_value = clamp_i32(
        round_to_i32(snap->p_active * 10.0f), DP_CUR_POWER_MIN, DP_CUR_POWER_MAX);

    dps[DP_IDX_CUR_CURRENT].id            = DP_ID_CUR_CURRENT;
    dps[DP_IDX_CUR_CURRENT].type          = PROP_VALUE;
    dps[DP_IDX_CUR_CURRENT].value.dp_value = clamp_i32(
        round_to_i32(snap->i_rms * 1000.0f), DP_CUR_CURRENT_MIN, DP_CUR_CURRENT_MAX);

    float pf = snap->power_factor;
    if (pf < 0.0f) {
        pf = -pf;
    }
    if (pf > 1.0f) {
        pf = 1.0f;
    }
    dps[DP_IDX_POWER_FACTOR].id            = DP_ID_POWER_FACTOR;
    dps[DP_IDX_POWER_FACTOR].type          = PROP_VALUE;
    dps[DP_IDX_POWER_FACTOR].value.dp_value = clamp_i32(
        round_to_i32(pf * 1000.0f), DP_POWER_FACTOR_MIN, DP_POWER_FACTOR_MAX);

    /* Grid state enum */
    uint32_t grid = (uint32_t)snap->grid_state;
    if (grid > DP_GRID_STATE_MAX) {
        grid = DP_GRID_STATE_MAX;
    }
    dps[DP_IDX_GRID_STATE].id            = DP_ID_GRID_STATE;
    dps[DP_IDX_GRID_STATE].type          = PROP_ENUM;
    dps[DP_IDX_GRID_STATE].value.dp_enum = grid;

    /* Fault bitmap */
    uint32_t faults = 0U;
    if (snap->fault_overcurrent) {
        faults |= DP_FAULT_BIT_OVERCURRENT;
    }
    if (snap->fault_overvoltage) {
        faults |= DP_FAULT_BIT_OVERVOLTAGE;
    }
    if (snap->fault_undervoltage) {
        faults |= DP_FAULT_BIT_UNDERVOLTAGE;
    }
    if (snap->grid_state == SAFETY_GRID_HOLD_OFF) {
        faults |= DP_FAULT_BIT_HOLDOFF;
    }
    dps[DP_IDX_FAULT].id              = DP_ID_FAULT;
    dps[DP_IDX_FAULT].type            = PROP_BITMAP;
    dps[DP_IDX_FAULT].value.dp_bitmap = faults;
}

/* ============================================================================
 * Incoming DP commands
 * ============================================================================ */
static void post_bool_command(safety_cmd_type_t type, bool value)
{
    safety_command_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.type       = type;
    cmd.bool_value = value;
    if (!safety_post_command(&cmd)) {
        PR_WARN("[DP] Command queue full, dropped cmd %d", (int)type);
    }
}

void dp_handler_on_received(tuya_iot_client_t *client, dp_obj_recv_t *dpobj)
{
    if (dpobj == NULL) {
        return;
    }

    bool echo_trip = false;
    bool echo_clear = false;

    for (uint32_t i = 0; i < dpobj->dpscnt; i++) {
        dp_obj_t *dp = &dpobj->dps[i];
        PR_DEBUG("[DP] RX id=%u type=%u", (unsigned)dp->id, (unsigned)dp->type);

        switch (dp->id) {
        case DP_ID_SWITCH:
            if (dp->type == PROP_BOOL) {
                post_bool_command(SAFETY_CMD_SET_RELAY, dp->value.dp_bool);
            }
            break;

        case DP_ID_SWITCH_AUX:
            if (dp->type == PROP_BOOL) {
                post_bool_command(SAFETY_CMD_SET_AUX_RELAY, dp->value.dp_bool);
            }
            break;

        case DP_ID_EMERGENCY_TRIP:
            if (dp->type == PROP_BOOL) {
                if (dp->value.dp_bool) {
                    post_bool_command(SAFETY_CMD_EMERGENCY_TRIP, true);
                }
                echo_trip = true;
            }
            break;

        case DP_ID_CLEAR_FAULTS:
            if (dp->type == PROP_BOOL) {
                if (dp->value.dp_bool) {
                    post_bool_command(SAFETY_CMD_CLEAR_FAULTS, true);
                }
                echo_clear = true;
            }
            break;

        default:
            /* Read-only telemetry DPs: ignore writes from the app */
            break;
        }
    }

    /* Echo momentary DPs back to false so the app button resets */
    if ((echo_trip || echo_clear) && client != NULL) {
        dp_obj_t echo[2];
        uint32_t count = 0U;
        memset(echo, 0, sizeof(echo));
        if (echo_trip) {
            echo[count].id            = DP_ID_EMERGENCY_TRIP;
            echo[count].type          = PROP_BOOL;
            echo[count].value.dp_bool = false;
            count++;
        }
        if (echo_clear) {
            echo[count].id            = DP_ID_CLEAR_FAULTS;
            echo[count].type          = PROP_BOOL;
            echo[count].value.dp_bool = false;
            count++;
        }
        if (count > 0U) {
            (void)tuya_iot_dp_obj_report(client, dpobj->devid, echo, count, 0);
        }
    }
}

/* ============================================================================
 * Telemetry thread: report on discrete change + 1 s heartbeat
 * ============================================================================ */
static void telemetry_thread_entry(void *arg)
{
    (void)arg;

    bool     last_sw = false;
    bool     last_aux = false;
    uint32_t last_grid = 0U;
    uint32_t last_fault = 0U;
    bool     have_last = false;
    uint64_t last_heartbeat_ms = 0U;

    for (;;) {
        tal_system_sleep(APP_TELEMETRY_POLL_MS);

        safety_snapshot_t snap;
        safety_get_snapshot(&snap);

        dp_obj_t dps[APP_DP_COUNT];
        fill_dp_array(&snap, dps);

        const bool sw    = dps[DP_IDX_SWITCH].value.dp_bool;
        const bool aux   = dps[DP_IDX_SWITCH_AUX].value.dp_bool;
        const uint32_t grid  = dps[DP_IDX_GRID_STATE].value.dp_enum;
        const uint32_t fault = dps[DP_IDX_FAULT].value.dp_bitmap;

        const uint64_t now = tal_system_get_millisecond();
        bool changed = !have_last ||
                       (sw != last_sw) ||
                       (aux != last_aux) ||
                       (grid != last_grid) ||
                       (fault != last_fault);
        const bool heartbeat = have_last &&
                               ((now - last_heartbeat_ms) >= APP_TELEMETRY_HEARTBEAT_MS);

        if (!changed && !heartbeat) {
            continue;
        }

        tuya_iot_client_t *client = tuya_iot_client_get();
        if (client == NULL) {
            continue;
        }

        int rt = tuya_iot_dp_obj_report(client, NULL, dps, APP_DP_COUNT, 0);
        if (rt == OPRT_OK) {
            last_sw           = sw;
            last_aux          = aux;
            last_grid         = grid;
            last_fault        = fault;
            have_last         = true;
            last_heartbeat_ms = now;
        }
    }
}

int dp_handler_start(void)
{
    if (s_telemetry_thread != NULL) {
        return 0;
    }
    THREAD_CFG_T thrd_cfg = {
        .stackDepth = TELEMETRY_TASK_STACK_BYTES,
        .priority   = THREAD_PRIO_2,
        .thrdname   = "telemetry",
    };
    if (tal_thread_create_and_start(&s_telemetry_thread, NULL, NULL,
                                    telemetry_thread_entry, NULL,
                                    &thrd_cfg) != OPRT_OK) {
        PR_ERR("[DP] Failed to start telemetry thread");
        return -1;
    }
    return 0;
}
