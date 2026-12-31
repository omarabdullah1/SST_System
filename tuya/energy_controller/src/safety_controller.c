/**
 * @file safety_controller.c
 * @brief High-priority 3-channel protection/actuation controller.
 *
 * Threading model:
 *   - Safety thread (THREAD_PRIO_0, 10 ms period) owns the 3 ACS71020 meters
 *     and the 3 output actuators. It never blocks on network or heap.
 *   - Cloud/DP thread posts switch commands through a TAL queue (depth 8).
 *   - Telemetry thread reads snapshots through a short-lived TAL mutex.
 */

#include "safety_controller.h"
#include "app_config.h"
#include "board_port.h"
#include "platform_config.h"

#include "actuator_relay_triac.h"
#include "sensor_driver.h"

#include "tal_api.h"

#include <stddef.h>
#include <string.h>

/* ACS71020 scaling (030B3 variant: 30 A, 250 V full scale) */
#define ACS_FULL_SCALE_VOLTAGE    250.0f
#define ACS_FULL_SCALE_CURRENT    30.0f

/* Safety thread loop timing */
#define SAFETY_TICK_MS            ((uint32_t)SAFETY_TASK_TICK_MS)
#define SAFETY_SENSOR_POLL_MS     50U    /* read all 3 meters every 50 ms */
#define SAFETY_SENSOR_RETRY_MS    1000U  /* re-probe missing meters every 1 s */
#define SAFETY_OC_RETRY_MS        5000U  /* auto-retry an over-current channel after 5 s */

/* ============================================================================
 * State machine context (owned exclusively by the safety thread)
 * ============================================================================ */
typedef struct {
    safety_policy_t policy;
    uint64_t        loop_counter;
    safety_grid_state_t grid_state;
    float           prev_v_rms;
    uint32_t        stable_elapsed_ms;
    uint64_t        last_timestamp_ms;
    uint64_t        last_sensor_poll_ms;
    uint64_t        last_telemetry_log_ms;
    bool            desired_closed[SAFETY_CHANNEL_COUNT];
    bool            oc_tripped[SAFETY_CHANNEL_COUNT];
    uint32_t        oc_trip_ms[SAFETY_CHANNEL_COUNT];
    bool            sensor_ok[SAFETY_CHANNEL_COUNT];
    unified_sensor_telemetry_t tel[SAFETY_CHANNEL_COUNT];
    bool            hold_alert_sent_for_cycle;
} safety_ctx_t;

/* ============================================================================
 * Static module state
 * ============================================================================ */
static QUEUE_HANDLE   s_cmd_queue = NULL;
static MUTEX_HANDLE   s_snapshot_mutex = NULL;
static THREAD_HANDLE  s_safety_thread = NULL;
static bool           s_initialized = false;

static safety_ctx_t   s_ctx;
static safety_snapshot_t s_snapshot;      /* protected by s_snapshot_mutex */
static safety_policy_t   s_policy_view;   /* protected by s_snapshot_mutex */

static sensor_driver_handle_t s_sensors[SAFETY_CHANNEL_COUNT];
static actuator_handle_t      s_actuators[SAFETY_CHANNEL_COUNT];
static uint64_t               s_last_sensor_probe_ms = 0U;

/* ============================================================================
 * Policy helpers
 * ============================================================================ */
static bool policy_is_valid(const safety_policy_t *p)
{
    if (p->v_nominal_rms <= 0.0f || p->max_current_rms <= 0.0f) {
        return false;
    }
    if (p->max_fluctuation_dv <= 0.0f) {
        return false;
    }
    if (!(p->outage_voltage_rms < p->min_stable_voltage_rms &&
          p->min_stable_voltage_rms < p->max_voltage_rms)) {
        return false;
    }
    if (p->stability_window_ms < 100U || p->stability_window_ms > 60000U) {
        return false;
    }
    return true;
}

void safety_policy_defaults(safety_policy_t *policy)
{
    if (policy == NULL) {
        return;
    }
    policy->v_nominal_rms          = DEFAULT_V_NOMINAL_RMS;
    policy->max_voltage_rms        = DEFAULT_V_OVER_TRIP_RMS;
    policy->min_stable_voltage_rms = DEFAULT_V_UNDER_TRIP_RMS;
    policy->outage_voltage_rms     = DEFAULT_V_OUTAGE_RMS;
    policy->max_fluctuation_dv     = DEFAULT_V_FLUCT_MAX_DV;
    policy->stability_window_ms    = DEFAULT_V_STABLE_WINDOW_MS;
    policy->max_current_rms        = DEFAULT_I_OVER_TRIP_RMS;
}

/* ============================================================================
 * Hardware helpers (safety thread context only)
 * ============================================================================ */
static void apply_overcurrent_threshold_ch(uint8_t ch, const safety_policy_t *policy)
{
    if (ch < SAFETY_CHANNEL_COUNT &&
        s_sensors[ch].initialized &&
        s_sensors[ch].chip_type == SENSOR_CHIP_ACS71020) {
        (void)acs71020_set_overcurrent_threshold(
            &s_sensors[ch].impl.acs71020, policy->max_current_rms);
    }
}

static void apply_overcurrent_threshold_all(const safety_policy_t *policy)
{
    for (uint8_t ch = 0U; ch < SAFETY_CHANNEL_COUNT; ch++) {
        apply_overcurrent_threshold_ch(ch, policy);
    }
}

/* Probe any meter that is not initialised yet. Returns number initialised. */
static uint32_t sensor_probe_missing(void)
{
    uint32_t ok_count = 0U;
    for (uint8_t ch = 0U; ch < SAFETY_CHANNEL_COUNT; ch++) {
        if (!s_sensors[ch].initialized) {
            spi_bus_interface_t meter_bus = board_port_meter_spi(ch);
            acs71020_config_t acs_cfg = {
                .full_scale_voltage  = ACS_FULL_SCALE_VOLTAGE,
                .full_scale_current  = ACS_FULL_SCALE_CURRENT,
                .v_offset_correction = 0.0f,
                .i_offset_correction = 0.0f,
                .v_gain_correction   = 1.0f,
                .i_gain_correction   = 1.0f,
            };
            bus_status_t init_rt = sensor_driver_init_acs_spi(&s_sensors[ch],
                                                              &meter_bus,
                                                              &acs_cfg);
            if (init_rt == BUS_OK) {
                apply_overcurrent_threshold_ch(ch, &s_ctx.policy);
                PR_NOTICE("[SAFETY] ACS71020 ch%u initialized (CS%d)",
                          (unsigned)(ch + 1U), (unsigned)(ch + 1U));
            } else {
                /* Temporary diagnostics: dump raw registers of the failing
                 * probe so bus/CS3/contention issues can be told apart. */
                uint32_t dbg_flags = 0U;
                uint32_t dbg_vi = 0U;
                bus_status_t f_rt = acs71020_read_register(
                    &s_sensors[ch].impl.acs71020, ACS71020_REG_FAULT_FLAGS,
                    &dbg_flags);
                bus_status_t v_rt = acs71020_read_register(
                    &s_sensors[ch].impl.acs71020, ACS71020_REG_VRMS_IRMS,
                    &dbg_vi);
                PR_WARN("[SAFETY] ch%u probe fail rt=%d flags=0x%08lX(rt=%d) "
                        "vi=0x%08lX(rt=%d)",
                        (unsigned)(ch + 1U), (int)init_rt,
                        (unsigned long)dbg_flags, (int)f_rt,
                        (unsigned long)dbg_vi, (int)v_rt);
            }
        }
        if (s_sensors[ch].initialized) {
            ok_count++;
        }
    }
    return ok_count;
}

static void poll_sensors(safety_ctx_t *ctx, uint64_t now_ms)
{
    if ((now_ms - ctx->last_sensor_poll_ms) < SAFETY_SENSOR_POLL_MS) {
        return;
    }
    ctx->last_sensor_poll_ms = now_ms;

    for (uint8_t ch = 0U; ch < SAFETY_CHANNEL_COUNT; ch++) {
        unified_sensor_telemetry_t t;
        if (s_sensors[ch].initialized &&
            sensor_driver_read_telemetry(&s_sensors[ch], &t) == BUS_OK) {
            ctx->tel[ch]       = t;
            ctx->sensor_ok[ch] = true;
        } else {
            memset(&ctx->tel[ch], 0, sizeof(ctx->tel[ch]));
            ctx->sensor_ok[ch] = false;
        }
    }
}

static void publish_snapshot(const safety_snapshot_t *snap)
{
    if (s_snapshot_mutex == NULL) {
        return;
    }
    if (tal_mutex_lock(s_snapshot_mutex) == OPRT_OK) {
        s_snapshot = *snap;
        (void)tal_mutex_unlock(s_snapshot_mutex);
    }
}

/* ============================================================================
 * Command processing
 * ============================================================================ */
static void apply_command(safety_ctx_t *ctx, const safety_command_t *cmd)
{
    if (cmd == NULL) {
        return;
    }
    switch (cmd->type) {
    case SAFETY_CMD_SET_CHANNEL:
        if (cmd->channel < SAFETY_CHANNEL_COUNT) {
            ctx->desired_closed[cmd->channel] = cmd->bool_value;
        }
        break;
    default:
        break;
    }
}

/* ============================================================================
 * Deterministic state machine step
 * ============================================================================ */
static void safety_step(safety_ctx_t *ctx, uint64_t timestamp_ms,
                        const safety_command_t *pending_cmd)
{
    ctx->loop_counter++;
    uint64_t dt64 = (timestamp_ms >= ctx->last_timestamp_ms)
                        ? (timestamp_ms - ctx->last_timestamp_ms)
                        : 0U;
    if (dt64 > 500U) {
        dt64 = 500U;
    }
    const uint32_t dt_ms = (uint32_t)dt64;
    ctx->last_timestamp_ms = timestamp_ms;

    /* 1. Commands from the cloud/DP handler */
    apply_command(ctx, pending_cmd);

    /* 2. Poll all three meters (50 ms cadence) */
    poll_sensors(ctx, timestamp_ms);

    /* 3. Aggregate totals (voltage reference = max of valid channels) */
    float v_ref = 0.0f;
    float i_total = 0.0f;
    float p_total = 0.0f;
    bool  any_sensor_ok = false;
    for (uint8_t ch = 0U; ch < SAFETY_CHANNEL_COUNT; ch++) {
        if (ctx->sensor_ok[ch]) {
            any_sensor_ok = true;
            if (ctx->tel[ch].v_rms > v_ref) {
                v_ref = ctx->tel[ch].v_rms;
            }
            if (ctx->tel[ch].i_rms > 0.0f) {
                i_total += ctx->tel[ch].i_rms;
            }
            if (ctx->tel[ch].p_active > 0.0f) {
                p_total += ctx->tel[ch].p_active;
            }
        }
    }

    /* Temporary diagnostics: periodic per-channel telemetry dump */
    if (ctx->loop_counter <= 1U ||
        (timestamp_ms - ctx->last_telemetry_log_ms) >= 5000U) {
        ctx->last_telemetry_log_ms = timestamp_ms;
        for (uint8_t ch = 0U; ch < SAFETY_CHANNEL_COUNT; ch++) {
            PR_NOTICE("[SAFETY] tel ch%u ok=%u V=%.1f I=%.2f P=%.1f flags=0x%08lX",
                      (unsigned)(ch + 1U), (unsigned)ctx->sensor_ok[ch],
                      (double)ctx->tel[ch].v_rms, (double)ctx->tel[ch].i_rms,
                      (double)ctx->tel[ch].p_active,
                      (unsigned long)ctx->tel[ch].raw_status);
        }
    }

    const safety_policy_t *policy = &ctx->policy;

    /* 4. Per-channel over-current protection with automatic retry */
    for (uint8_t ch = 0U; ch < SAFETY_CHANNEL_COUNT; ch++) {
        const bool oc_now = ctx->sensor_ok[ch] &&
                            (ctx->tel[ch].fault_overcurrent ||
                             ctx->tel[ch].i_rms > policy->max_current_rms);
        if (oc_now && !ctx->oc_tripped[ch]) {
            ctx->oc_tripped[ch] = true;
            ctx->oc_trip_ms[ch] = (uint32_t)timestamp_ms;
            PR_WARN("[SAFETY] ch%u over-current (%.2f A), tripping",
                    (unsigned)(ch + 1U), (double)ctx->tel[ch].i_rms);
        } else if (ctx->oc_tripped[ch] &&
                   (uint32_t)((uint32_t)timestamp_ms - ctx->oc_trip_ms[ch]) >=
                       SAFETY_OC_RETRY_MS) {
            (void)sensor_driver_clear_faults(&s_sensors[ch]);
            ctx->oc_tripped[ch] = false;
            PR_NOTICE("[SAFETY] ch%u over-current retry", (unsigned)(ch + 1U));
        }
    }

    /* 5. Grid voltage classification (automatic recovery, no latched fault) */
    const bool fault_ov = any_sensor_ok && (v_ref > policy->max_voltage_rms);
    const bool is_outage = !any_sensor_ok ||
                           (v_ref < policy->outage_voltage_rms);
    const bool is_undervoltage = any_sensor_ok && !is_outage &&
                                 (v_ref < policy->min_stable_voltage_rms);
    float dv = v_ref - ctx->prev_v_rms;
    if (dv < 0.0f) {
        dv = -dv;
    }
    const bool is_fluctuating = (ctx->loop_counter > 1U) &&
                                (dv > policy->max_fluctuation_dv);
    ctx->prev_v_rms = v_ref;

    if (fault_ov || is_outage || is_undervoltage || is_fluctuating) {
        const safety_grid_state_t new_state =
            is_outage ? SAFETY_GRID_OUTAGE : SAFETY_GRID_HOLD_OFF;
        if (ctx->grid_state != new_state) {
            if (is_outage) {
                PR_WARN("[SAFETY] Grid outage (Vref=%.1f V)", (double)v_ref);
            } else if (fault_ov) {
                PR_WARN("[SAFETY] Over-voltage (Vref=%.1f V), holding off",
                        (double)v_ref);
            } else if (is_undervoltage) {
                PR_WARN("[SAFETY] Under-voltage (Vref=%.1f V), holding off",
                        (double)v_ref);
            } else {
                PR_WARN("[SAFETY] Voltage fluctuation (dV=%.1f V), holding off",
                        (double)dv);
            }
        }
        ctx->grid_state        = new_state;
        ctx->stable_elapsed_ms = 0U;
        ctx->hold_alert_sent_for_cycle = false;
    } else if (ctx->grid_state == SAFETY_GRID_NORMAL) {
        /* Stay normal while voltage remains inside the stable band */
    } else {
        /* Voltage in-band: accumulate the stability window before enabling */
        if (ctx->grid_state != SAFETY_GRID_HOLD_OFF) {
            PR_NOTICE("[SAFETY] Grid voltage back in range, stabilizing");
        }
        ctx->grid_state = SAFETY_GRID_HOLD_OFF;
        if (ctx->stable_elapsed_ms <= (UINT32_MAX - dt_ms)) {
            ctx->stable_elapsed_ms += dt_ms;
        }
        if (ctx->stable_elapsed_ms >= policy->stability_window_ms) {
            ctx->grid_state                = SAFETY_GRID_NORMAL;
            ctx->hold_alert_sent_for_cycle = false;
            PR_NOTICE("[SAFETY] Grid stable (Vref=%.1f V), outputs enabled",
                      (double)v_ref);
        } else if (!ctx->hold_alert_sent_for_cycle) {
            ctx->hold_alert_sent_for_cycle = true;
            PR_NOTICE("[SAFETY] Stabilizing grid, holding activation");
        }
    }

    /* 6. Drive the 3 channel actuators */
    const bool grid_allows = (ctx->grid_state == SAFETY_GRID_NORMAL);
    for (uint8_t ch = 0U; ch < SAFETY_CHANNEL_COUNT; ch++) {
        const bool allowed = (APP_BENCH_TEST != 0)
                                 ? (!ctx->oc_tripped[ch] &&
                                    ctx->desired_closed[ch])
                                 : (grid_allows &&
                                    ctx->sensor_ok[ch] &&
                                    !ctx->oc_tripped[ch] &&
                                    ctx->desired_closed[ch]);
        const actuator_state_t target =
            allowed ? ACTUATOR_STATE_CLOSED : ACTUATOR_STATE_OPEN;
        (void)actuator_set_state(&s_actuators[ch], target,
                                 (uint32_t)timestamp_ms);
        actuator_tick(&s_actuators[ch], (uint32_t)timestamp_ms);
    }

    /* 7. Publish non-blocking-safe snapshot */
    safety_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.timestamp_ms    = timestamp_ms;
    snap.v_rms           = v_ref;
    snap.i_rms           = i_total;
    snap.p_active        = p_total;
    snap.grid_state      = ctx->grid_state;
    snap.fault_overcurrent  = false;
    snap.fault_overvoltage  = fault_ov;
    snap.fault_undervoltage = is_undervoltage || is_outage;
    if (ctx->grid_state == SAFETY_GRID_HOLD_OFF) {
        if (policy->stability_window_ms > ctx->stable_elapsed_ms) {
            snap.stability_remaining_ms =
                policy->stability_window_ms - ctx->stable_elapsed_ms;
        }
    }
    for (uint8_t ch = 0U; ch < SAFETY_CHANNEL_COUNT; ch++) {
        snap.channel_closed[ch] =
            (actuator_get_state(&s_actuators[ch]) == ACTUATOR_STATE_CLOSED);
        snap.channel_desired[ch]     = ctx->desired_closed[ch];
        snap.channel_oc_tripped[ch]  = ctx->oc_tripped[ch];
        snap.channel_sensor_ok[ch]   = ctx->sensor_ok[ch];
        if (ctx->oc_tripped[ch]) {
            snap.fault_overcurrent = true;
        }
    }
    publish_snapshot(&snap);
}

/* ============================================================================
 * Safety thread
 * ============================================================================ */
static void safety_thread_entry(void *arg)
{
    (void)arg;
    uint64_t next_tick_ms = tal_system_get_millisecond();
    /* First step must have dt = 0 so no stability time is credited at boot. */
    s_ctx.last_timestamp_ms = next_tick_ms;

    for (;;) {
        const uint64_t now = tal_system_get_millisecond();

        /* Opportunistic sensor re-probe if any meter was missing at boot */
        if ((now - s_last_sensor_probe_ms) >= SAFETY_SENSOR_RETRY_MS) {
            s_last_sensor_probe_ms = now;
            uint32_t ok = sensor_probe_missing();
            if (ok == SAFETY_CHANNEL_COUNT) {
                /* all good */
            } else if (ok > 0U) {
                PR_WARN("[SAFETY] %u/%u ACS71020 detected",
                        (unsigned)ok, (unsigned)SAFETY_CHANNEL_COUNT);
            }
        }

        safety_command_t cmd;
        bool has_cmd = (s_cmd_queue != NULL) &&
                       (tal_queue_fetch(s_cmd_queue, &cmd, 0U) == OPRT_OK);
        safety_step(&s_ctx, now, has_cmd ? &cmd : NULL);

        next_tick_ms += SAFETY_TICK_MS;
        const uint64_t now_after = tal_system_get_millisecond();
        if (next_tick_ms > now_after) {
            uint64_t wait_ms = next_tick_ms - now_after;
            if (wait_ms > SAFETY_TICK_MS) {
                wait_ms = SAFETY_TICK_MS;
            }
            tal_system_sleep((uint32_t)wait_ms);
        } else if ((now_after - next_tick_ms) > 100U) {
            next_tick_ms = now_after;
        }
    }
}

/* ============================================================================
 * Public API
 * ============================================================================ */
int safety_controller_init(void)
{
    if (s_initialized) {
        return 0;
    }

    if (tal_queue_create_init(&s_cmd_queue, sizeof(safety_command_t), 8) != OPRT_OK) {
        PR_ERR("[SAFETY] Failed to create command queue");
        return -1;
    }
    if (tal_mutex_create_init(&s_snapshot_mutex) != OPRT_OK) {
        PR_ERR("[SAFETY] Failed to create snapshot mutex");
        return -1;
    }

    /* Initial snapshot: hold-off, everything open */
    memset(&s_snapshot, 0, sizeof(s_snapshot));
    s_snapshot.grid_state = SAFETY_GRID_HOLD_OFF;

    memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.grid_state = SAFETY_GRID_HOLD_OFF;
    safety_policy_defaults(&s_ctx.policy);
    if (!policy_is_valid(&s_ctx.policy)) {
        PR_ERR("[SAFETY] Invalid default policy");
        return -1;
    }
    s_policy_view = s_ctx.policy;

    /* Actuators: active-high drivers, initialised OPEN (safe) */
    gpio_interface_t triac1_gpio = board_port_gpio((uint8_t)PIN_ACTUATOR_TRIAC_1);
    gpio_interface_t triac2_gpio = board_port_gpio((uint8_t)PIN_ACTUATOR_TRIAC_2);
    gpio_interface_t relay_set_gpio  = board_port_gpio((uint8_t)PIN_ACTUATOR_RELAY_SET);
    gpio_interface_t relay_rest_gpio = board_port_gpio((uint8_t)PIN_ACTUATOR_RELAY_REST);

    if (actuator_init(&s_actuators[0], ACTUATOR_TYPE_TRIAC_FAST,
                      &triac1_gpio, NULL, true) != BUS_OK ||
        actuator_init(&s_actuators[1], ACTUATOR_TYPE_TRIAC_FAST,
                      &triac2_gpio, NULL, true) != BUS_OK ||
        actuator_init(&s_actuators[2], ACTUATOR_TYPE_RELAY_LATCHING,
                      &relay_set_gpio, &relay_rest_gpio, true) != BUS_OK) {
        PR_ERR("[SAFETY] Actuator init failed");
        return -1;
    }

    /* Ensure the latching relay starts in a known OPEN state (REST pulse) */
    const uint32_t now_ms = (uint32_t)tal_system_get_millisecond();
    for (uint8_t ch = 0U; ch < SAFETY_CHANNEL_COUNT; ch++) {
        (void)actuator_set_state(&s_actuators[ch], ACTUATOR_STATE_OPEN, now_ms);
        actuator_tick(&s_actuators[ch], now_ms);
    }
    PR_NOTICE("[SAFETY] 3 channels: CH1=TRIAC1(GPIO%u) CH2=TRIAC2(GPIO%u) "
              "CH3=RELAY(SET=%u,REST=%u)",
              (unsigned)PIN_ACTUATOR_TRIAC_1, (unsigned)PIN_ACTUATOR_TRIAC_2,
              (unsigned)PIN_ACTUATOR_RELAY_SET, (unsigned)PIN_ACTUATOR_RELAY_REST);

    /* Meters: probe all 3; missing ones are retried in the safety loop */
    s_last_sensor_probe_ms = tal_system_get_millisecond();
    uint32_t ok = sensor_probe_missing();
    if (ok == SAFETY_CHANNEL_COUNT) {
        PR_NOTICE("[SAFETY] All 3 ACS71020 Power Metering ICs initialized on SPI2");
    } else {
        PR_WARN("[SAFETY] %u/%u ACS71020 detected at boot, will retry",
                (unsigned)ok, (unsigned)SAFETY_CHANNEL_COUNT);
    }

    s_initialized = true;
#if APP_BENCH_TEST
    PR_WARN("[SAFETY] BENCH TEST MODE: grid + sensor interlocks bypassed");
#endif
    PR_NOTICE("[SAFETY] Policy: V[%.1f..%.1f] outage<%.1fV dV<%.1fV window=%ums I<%.1fA",
              s_ctx.policy.min_stable_voltage_rms, s_ctx.policy.max_voltage_rms,
              s_ctx.policy.outage_voltage_rms, s_ctx.policy.max_fluctuation_dv,
              (unsigned)s_ctx.policy.stability_window_ms, s_ctx.policy.max_current_rms);
    apply_overcurrent_threshold_all(&s_ctx.policy);
    return 0;
}

int safety_controller_start(void)
{
    if (!s_initialized) {
        return -1;
    }
    if (s_safety_thread != NULL) {
        return 0;
    }

    THREAD_CFG_T thrd_cfg = {
        .stackDepth = SAFETY_TASK_STACK_BYTES,
        .priority   = THREAD_PRIO_0, /* highest application priority */
        .thrdname   = "safety",
    };
    if (tal_thread_create_and_start(&s_safety_thread, NULL, NULL,
                                    safety_thread_entry, NULL,
                                    &thrd_cfg) != OPRT_OK) {
        PR_ERR("[SAFETY] Failed to start safety thread");
        return -1;
    }
    return 0;
}

bool safety_post_command(const safety_command_t *cmd)
{
    if (cmd == NULL || s_cmd_queue == NULL) {
        return false;
    }
    safety_command_t copy = *cmd;
    return tal_queue_post(s_cmd_queue, &copy, 0U) == OPRT_OK;
}

void safety_get_snapshot(safety_snapshot_t *out)
{
    if (out == NULL) {
        return;
    }
    if (s_snapshot_mutex != NULL && tal_mutex_lock(s_snapshot_mutex) == OPRT_OK) {
        *out = s_snapshot;
        (void)tal_mutex_unlock(s_snapshot_mutex);
    } else {
        *out = s_snapshot;
    }
}

void safety_get_policy(safety_policy_t *out)
{
    if (out == NULL) {
        return;
    }
    if (s_snapshot_mutex != NULL && tal_mutex_lock(s_snapshot_mutex) == OPRT_OK) {
        *out = s_policy_view;
        (void)tal_mutex_unlock(s_snapshot_mutex);
    } else {
        *out = s_policy_view;
    }
}
