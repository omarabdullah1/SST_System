/**
 * @file dp_handler.c
 * @brief Tuya Data Point (DP) mapping for the 3-channel energy strip.
 *
 * DP table (matches the product schema on iot.tuya.com):
 *   1    switch_1     bool   rw  channel 1 triac (GPIO6) actual state
 *   2    switch_2     bool   rw  channel 2 triac (GPIO7) actual state
 *   3    switch_3     bool   rw  channel 3 latching relay (GPIO5/GPIO4) actual state
 *   18   cur_current  value  ro  total RMS current in mA (scale 0, 0..30000)
 *   19   cur_power    value  ro  total active power W * 10 (scale 1, 0..50000)
 *   20   cur_voltage  value  ro  grid RMS voltage V * 10 (scale 1, 0..5000)
 */

#include "dp_handler.h"
#include "app_config.h"
#include "safety_controller.h"

#include "tal_api.h"
#include "tuya_iot_dp.h"

#include <string.h>

enum {
    DP_IDX_SWITCH_1 = 0,
    DP_IDX_SWITCH_2,
    DP_IDX_SWITCH_3,
    DP_IDX_CUR_CURRENT,
    DP_IDX_CUR_POWER,
    DP_IDX_CUR_VOLTAGE,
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

    /* Channel switches: report the ACTUAL output states */
    dps[DP_IDX_SWITCH_1].id            = DP_ID_SWITCH_1;
    dps[DP_IDX_SWITCH_1].type          = PROP_BOOL;
    dps[DP_IDX_SWITCH_1].value.dp_bool = snap->channel_closed[0];

    dps[DP_IDX_SWITCH_2].id            = DP_ID_SWITCH_2;
    dps[DP_IDX_SWITCH_2].type          = PROP_BOOL;
    dps[DP_IDX_SWITCH_2].value.dp_bool = snap->channel_closed[1];

    dps[DP_IDX_SWITCH_3].id            = DP_ID_SWITCH_3;
    dps[DP_IDX_SWITCH_3].type          = PROP_BOOL;
    dps[DP_IDX_SWITCH_3].value.dp_bool = snap->channel_closed[2];

    /* Aggregate analog telemetry */
    dps[DP_IDX_CUR_CURRENT].id            = DP_ID_CUR_CURRENT;
    dps[DP_IDX_CUR_CURRENT].type          = PROP_VALUE;
    dps[DP_IDX_CUR_CURRENT].value.dp_value = clamp_i32(
        round_to_i32(snap->i_rms * 1000.0f),
        DP_CUR_CURRENT_MIN, DP_CUR_CURRENT_MAX);

    dps[DP_IDX_CUR_POWER].id            = DP_ID_CUR_POWER;
    dps[DP_IDX_CUR_POWER].type          = PROP_VALUE;
    dps[DP_IDX_CUR_POWER].value.dp_value = clamp_i32(
        round_to_i32(snap->p_active * 10.0f),
        DP_CUR_POWER_MIN, DP_CUR_POWER_MAX);

    dps[DP_IDX_CUR_VOLTAGE].id            = DP_ID_CUR_VOLTAGE;
    dps[DP_IDX_CUR_VOLTAGE].type          = PROP_VALUE;
    dps[DP_IDX_CUR_VOLTAGE].value.dp_value = clamp_i32(
        round_to_i32(snap->v_rms * 10.0f),
        DP_CUR_VOLTAGE_MIN, DP_CUR_VOLTAGE_MAX);
}

/* ============================================================================
 * Incoming DP commands
 * ============================================================================ */
static void post_switch_command(uint8_t channel, bool value)
{
    safety_command_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.type       = SAFETY_CMD_SET_CHANNEL;
    cmd.channel    = channel;
    cmd.bool_value = value;
    if (!safety_post_command(&cmd)) {
        PR_WARN("[DP] Command queue full, dropped switch ch%u=%d",
                (unsigned)(channel + 1U), (int)value);
    }
}

void dp_handler_on_received(tuya_iot_client_t *client, dp_obj_recv_t *dpobj)
{
    (void)client;
    if (dpobj == NULL) {
        return;
    }

    for (uint32_t i = 0; i < dpobj->dpscnt; i++) {
        dp_obj_t *dp = &dpobj->dps[i];
        PR_DEBUG("[DP] RX id=%u type=%u val=%d", (unsigned)dp->id,
                 (unsigned)dp->type,
                 (dp->type == PROP_BOOL) ? (int)dp->value.dp_bool
                                         : (int)dp->value.dp_value);

        switch (dp->id) {
        case DP_ID_SWITCH_1:
            if (dp->type == PROP_BOOL) {
                post_switch_command(0U, dp->value.dp_bool);
            }
            break;

        case DP_ID_SWITCH_2:
            if (dp->type == PROP_BOOL) {
                post_switch_command(1U, dp->value.dp_bool);
            }
            break;

        case DP_ID_SWITCH_3:
            if (dp->type == PROP_BOOL) {
                post_switch_command(2U, dp->value.dp_bool);
            }
            break;

        default:
            /* Read-only telemetry DPs: ignore writes from the app */
            break;
        }
    }
}

/* ============================================================================
 * Telemetry thread: report on discrete change + 1 s heartbeat
 * ============================================================================ */
static void telemetry_thread_entry(void *arg)
{
    (void)arg;

    bool     last_sw[SAFETY_CHANNEL_COUNT] = { false, false, false };
    bool     have_last = false;
    uint64_t last_heartbeat_ms = 0U;

    for (;;) {
        tal_system_sleep(APP_TELEMETRY_POLL_MS);

        safety_snapshot_t snap;
        safety_get_snapshot(&snap);

        dp_obj_t dps[APP_DP_COUNT];
        fill_dp_array(&snap, dps);

        bool changed = !have_last;
        for (uint8_t ch = 0U; ch < SAFETY_CHANNEL_COUNT; ch++) {
            const bool sw = snap.channel_closed[ch];
            if (sw != last_sw[ch]) {
                changed = true;
            }
        }

        const uint64_t now = tal_system_get_millisecond();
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
            for (uint8_t ch = 0U; ch < SAFETY_CHANNEL_COUNT; ch++) {
                last_sw[ch] = snap.channel_closed[ch];
            }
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
