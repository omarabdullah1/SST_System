/**
 * @file safety_controller.c
 * @brief High-priority protection state machine and hardware owner.
 *
 * Threading model:
 *   - Safety thread (THREAD_PRIO_0, 10 ms period) owns the ACS71020 sensor,
 *     FRAM and the three actuators. It never blocks on network or heap.
 *   - Cloud/DP thread posts commands through a TAL queue (depth 8).
 *   - Telemetry thread reads snapshots through a short-lived TAL mutex.
 */

#include "safety_controller.h"
#include "app_config.h"
#include "board_port.h"
#include "platform_config.h"

#include "actuator_relay_triac.h"
#include "fram_mb85rs64.h"
#include "sensor_driver.h"

#include "tal_api.h"

#include <stddef.h>
#include <string.h>

/* ============================================================================
 * FRAM policy record layout
 * ============================================================================ */
#define POLICY_FRAM_ADDR          0x0000U
#define POLICY_RECORD_MAGIC       0x4543504CU /* "ECPL" */
#define POLICY_RECORD_VERSION     1U

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    float    v_nominal_rms;
    float    max_voltage_rms;
    float    min_stable_voltage_rms;
    float    outage_voltage_rms;
    float    max_fluctuation_dv;
    uint32_t stability_window_ms;
    float    max_current_rms;
    uint32_t crc32; /* CRC-32 over all preceding bytes */
} policy_record_t;

/* ACS71020 scaling from the original firmware (platform_config / main_esp32) */
#define ACS_FULL_SCALE_VOLTAGE    250.0f
#define ACS_FULL_SCALE_CURRENT    30.0f

/* Retry ACS71020 probe at most once per second on failure */
#define SENSOR_RETRY_INTERVAL_MS  1000U

/* Safety thread loop timing */
#define SAFETY_TICK_MS            ((uint32_t)SAFETY_TASK_TICK_MS)

/* ============================================================================
 * State machine context (owned exclusively by the safety thread)
 * ============================================================================ */
typedef struct {
    safety_policy_t     policy;
    uint64_t            loop_counter;
    safety_grid_state_t grid_state;
    float               prev_v_rms;
    uint32_t            stable_elapsed_ms;
    uint64_t            last_timestamp_ms;
    bool                desired_relay_closed;
    bool                desired_aux_closed;
    bool                hold_alert_sent_for_cycle;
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

static sensor_driver_handle_t s_sensor;
static actuator_handle_t s_main_actuator;      /* GPIO2  main triac */
static actuator_handle_t s_emergency_relay;    /* GPIO4  emergency/inverter relay */
static actuator_handle_t s_aux_relay;          /* GPIO5  user auxiliary load relay */
static fram_mb85rs64_handle_t s_fram;
static bool           s_fram_ready = false;
static uint64_t       s_last_sensor_probe_ms = 0U;

/* ============================================================================
 * Policy persistence helpers
 * ============================================================================ */
static uint32_t policy_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (uint32_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 1U) != 0U) {
                crc = (crc >> 1) ^ 0xEDB88320U;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

static bool policy_record_crc_valid(const policy_record_t *rec)
{
    uint32_t crc = policy_crc32((const uint8_t *)rec,
                                offsetof(policy_record_t, crc32));
    return crc == rec->crc32;
}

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

static void policy_load(safety_policy_t *out)
{
    safety_policy_defaults(out);
    if (!s_fram_ready) {
        return;
    }

    policy_record_t rec;
    if (fram_mb85rs64_read(&s_fram, POLICY_FRAM_ADDR, (uint8_t *)&rec,
                           sizeof(rec)) != BUS_OK) {
        return;
    }
    if (rec.magic != POLICY_RECORD_MAGIC ||
        rec.version != POLICY_RECORD_VERSION ||
        !policy_record_crc_valid(&rec)) {
        return;
    }

    safety_policy_t loaded = {
        .v_nominal_rms          = rec.v_nominal_rms,
        .max_voltage_rms        = rec.max_voltage_rms,
        .min_stable_voltage_rms = rec.min_stable_voltage_rms,
        .outage_voltage_rms     = rec.outage_voltage_rms,
        .max_fluctuation_dv     = rec.max_fluctuation_dv,
        .stability_window_ms    = rec.stability_window_ms,
        .max_current_rms        = rec.max_current_rms,
    };
    if (!policy_is_valid(&loaded)) {
        return;
    }
    *out = loaded;
}

static void policy_save(const safety_policy_t *policy)
{
    if (!s_fram_ready) {
        return;
    }
    policy_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic                  = POLICY_RECORD_MAGIC;
    rec.version                = POLICY_RECORD_VERSION;
    rec.v_nominal_rms          = policy->v_nominal_rms;
    rec.max_voltage_rms        = policy->max_voltage_rms;
    rec.min_stable_voltage_rms = policy->min_stable_voltage_rms;
    rec.outage_voltage_rms     = policy->outage_voltage_rms;
    rec.max_fluctuation_dv     = policy->max_fluctuation_dv;
    rec.stability_window_ms    = policy->stability_window_ms;
    rec.max_current_rms        = policy->max_current_rms;
    rec.crc32                  = policy_crc32((const uint8_t *)&rec,
                                              offsetof(policy_record_t, crc32));
    (void)fram_mb85rs64_write(&s_fram, POLICY_FRAM_ADDR, (const uint8_t *)&rec,
                              sizeof(rec));
}

/* ============================================================================
 * Hardware helpers (safety thread context only)
 * ============================================================================ */
static void apply_overcurrent_threshold(const safety_policy_t *policy)
{
    if (s_sensor.initialized && s_sensor.chip_type == SENSOR_CHIP_ACS71020) {
        (void)acs71020_set_overcurrent_threshold(
            &s_sensor.impl.acs71020, policy->max_current_rms);
    }
}

static bus_status_t sensor_probe(void)
{
    spi_bus_interface_t meter_bus = board_port_meter_spi();
    acs71020_config_t acs_cfg = {
        .full_scale_voltage  = ACS_FULL_SCALE_VOLTAGE,
        .full_scale_current  = ACS_FULL_SCALE_CURRENT,
        .v_offset_correction = 0.0f,
        .i_offset_correction = 0.0f,
        .v_gain_correction   = 1.0f,
        .i_gain_correction   = 1.0f,
    };
    return sensor_driver_init_acs_spi(&s_sensor, &meter_bus, &acs_cfg);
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

static void raise_stability_alert(const char *reason)
{
    PR_WARN("[SAFETY] Grid stability alert: %s", reason);
}

static void fill_snapshot_from_telemetry(safety_snapshot_t *snap,
                                         const safety_ctx_t *ctx,
                                         uint64_t timestamp_ms,
                                         const unified_sensor_telemetry_t *t,
                                         bool fault_oc, bool fault_ov,
                                         bool fault_uv)
{
    const safety_policy_t *policy = &ctx->policy;

    memset(snap, 0, sizeof(*snap));
    snap->timestamp_ms       = timestamp_ms;
    snap->v_rms              = t->v_rms;
    snap->i_rms              = t->i_rms;
    snap->p_active           = t->p_active;
    snap->p_apparent         = t->p_apparent;
    snap->power_factor       = t->power_factor;
    snap->main_actuator_state = actuator_get_state(&s_main_actuator);
    snap->grid_state         = ctx->grid_state;
    snap->fault_overcurrent  = fault_oc;
    snap->fault_overvoltage  = fault_ov;
    snap->fault_undervoltage = fault_uv;
    snap->stability_holdoff_alert = (ctx->grid_state == SAFETY_GRID_HOLD_OFF);

    if (ctx->grid_state == SAFETY_GRID_HOLD_OFF) {
        if (policy->stability_window_ms > ctx->stable_elapsed_ms) {
            snap->stability_remaining_ms =
                policy->stability_window_ms - ctx->stable_elapsed_ms;
        } else {
            snap->stability_remaining_ms = 0U;
        }
    } else {
        snap->stability_remaining_ms = 0U;
    }

    snap->desired_relay_closed = ctx->desired_relay_closed;
    snap->desired_aux_closed   = ctx->desired_aux_closed;
    snap->aux_relay_closed     = (actuator_get_state(&s_aux_relay) == ACTUATOR_STATE_CLOSED);
}

/* ============================================================================
 * Command processing
 * ============================================================================ */
static void apply_command(safety_ctx_t *ctx, const safety_command_t *cmd)
{
    switch (cmd->type) {
    case SAFETY_CMD_SET_RELAY:
        ctx->desired_relay_closed = cmd->bool_value;
        if (!ctx->desired_relay_closed) {
            (void)actuator_set_state(&s_main_actuator, ACTUATOR_STATE_OPEN);
        }
        break;

    case SAFETY_CMD_SET_AUX_RELAY:
        ctx->desired_aux_closed = cmd->bool_value;
        if (!ctx->desired_aux_closed) {
            (void)actuator_set_state(&s_aux_relay, ACTUATOR_STATE_OPEN);
        }
        break;

    case SAFETY_CMD_EMERGENCY_TRIP:
        ctx->desired_relay_closed = false;
        ctx->grid_state           = SAFETY_GRID_FAULT;
        ctx->stable_elapsed_ms    = 0U;
        actuator_emergency_trip(&s_main_actuator);
        (void)actuator_set_state(&s_aux_relay, ACTUATOR_STATE_OPEN);
        break;

    case SAFETY_CMD_CLEAR_FAULTS:
        (void)sensor_driver_clear_faults(&s_sensor);
        if (ctx->grid_state == SAFETY_GRID_FAULT) {
            ctx->grid_state                 = SAFETY_GRID_HOLD_OFF;
            ctx->stable_elapsed_ms          = 0U;
            ctx->hold_alert_sent_for_cycle  = false;
        }
        break;

    case SAFETY_CMD_UPDATE_POLICY:
        if (policy_is_valid(&cmd->policy)) {
            ctx->policy = cmd->policy;
            apply_overcurrent_threshold(&ctx->policy);
            policy_save(&ctx->policy);
            if (s_snapshot_mutex != NULL &&
                tal_mutex_lock(s_snapshot_mutex) == OPRT_OK) {
                s_policy_view = ctx->policy;
                (void)tal_mutex_unlock(s_snapshot_mutex);
            }
        }
        break;

    default:
        break;
    }
}

/* ============================================================================
 * Deterministic state machine step (ported from Rust SafetyTaskContext::step)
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
    if (pending_cmd != NULL) {
        apply_command(ctx, pending_cmd);
    }

    /* 2. Poll sensor; communication loss is a latched hard trip */
    unified_sensor_telemetry_t telemetry;
    if (!s_sensor.initialized ||
        sensor_driver_read_telemetry(&s_sensor, &telemetry) != BUS_OK) {
        ctx->grid_state        = SAFETY_GRID_FAULT;
        ctx->stable_elapsed_ms = 0U;
        actuator_emergency_trip(&s_main_actuator);
        (void)actuator_set_state(&s_aux_relay, ACTUATOR_STATE_OPEN);
        raise_stability_alert("sensor read failure");

        safety_snapshot_t snap;
        unified_sensor_telemetry_t zero_tel;
        memset(&zero_tel, 0, sizeof(zero_tel));
        fill_snapshot_from_telemetry(&snap, ctx, timestamp_ms, &zero_tel,
                                     false, false, false);
        publish_snapshot(&snap);
        return;
    }

    const safety_policy_t *policy = &ctx->policy;

    /* 3. Instantaneous protection faults (local always has priority) */
    const bool fault_oc = telemetry.fault_overcurrent ||
                          (telemetry.i_rms > policy->max_current_rms);
    const bool fault_ov = telemetry.fault_overvoltage ||
                          (telemetry.v_rms > policy->max_voltage_rms);
    const bool is_outage = telemetry.v_rms < policy->outage_voltage_rms;
    const bool is_undervoltage = !is_outage &&
                                 (telemetry.v_rms < policy->min_stable_voltage_rms);
    float dv = telemetry.v_rms - ctx->prev_v_rms;
    if (dv < 0.0f) {
        dv = -dv;
    }
    const bool is_fluctuating = (ctx->loop_counter > 1U) &&
                                (dv > policy->max_fluctuation_dv);
    ctx->prev_v_rms = telemetry.v_rms;

    /* 4. Voltage stability & hold-off state machine */
    if (fault_oc || fault_ov) {
        ctx->grid_state        = SAFETY_GRID_FAULT;
        ctx->stable_elapsed_ms = 0U;
        actuator_emergency_trip(&s_main_actuator);
        (void)actuator_set_state(&s_aux_relay, ACTUATOR_STATE_OPEN);
    } else if (is_outage) {
        /* Grid outage: main open, emergency/inverter relay closed */
        if (ctx->grid_state != SAFETY_GRID_OUTAGE) {
            ctx->hold_alert_sent_for_cycle = false;
            raise_stability_alert("grid outage");
        }
        ctx->grid_state        = SAFETY_GRID_OUTAGE;
        ctx->stable_elapsed_ms = 0U;
        (void)actuator_set_state(&s_main_actuator, ACTUATOR_STATE_OPEN);
        (void)actuator_set_state(&s_emergency_relay, ACTUATOR_STATE_CLOSED);
        (void)actuator_set_state(&s_aux_relay, ACTUATOR_STATE_OPEN);
    } else if (is_undervoltage || is_fluctuating) {
        /* Grid present but unstable: reset stability timer and hold off */
        if (ctx->grid_state != SAFETY_GRID_HOLD_OFF) {
            ctx->hold_alert_sent_for_cycle = false;
        }
        ctx->grid_state        = SAFETY_GRID_HOLD_OFF;
        ctx->stable_elapsed_ms = 0U;
        (void)actuator_set_state(&s_main_actuator, ACTUATOR_STATE_OPEN);
        (void)actuator_set_state(&s_aux_relay, ACTUATOR_STATE_OPEN);

        if (!ctx->hold_alert_sent_for_cycle) {
            ctx->hold_alert_sent_for_cycle = true;
            raise_stability_alert("voltage unstable, holding activation");
        }
    } else {
        /* Voltage is inside the stable band without excessive steps */
        switch (ctx->grid_state) {
        case SAFETY_GRID_NORMAL:
            /* Grid stable: honour requested states, release emergency relay */
            (void)actuator_set_state(&s_emergency_relay, ACTUATOR_STATE_OPEN);
            (void)actuator_set_state(
                &s_aux_relay,
                ctx->desired_aux_closed ? ACTUATOR_STATE_CLOSED : ACTUATOR_STATE_OPEN);
            (void)actuator_set_state(
                &s_main_actuator,
                ctx->desired_relay_closed ? ACTUATOR_STATE_CLOSED : ACTUATOR_STATE_OPEN);
            break;

        case SAFETY_GRID_OUTAGE:
        case SAFETY_GRID_HOLD_OFF: {
            /* Transitioning back to grid: accumulate the stability window */
            ctx->grid_state = SAFETY_GRID_HOLD_OFF;
            if (ctx->stable_elapsed_ms <= (UINT32_MAX - dt_ms)) {
                ctx->stable_elapsed_ms += dt_ms;
            }
            (void)actuator_set_state(&s_main_actuator, ACTUATOR_STATE_OPEN);
            (void)actuator_set_state(&s_aux_relay, ACTUATOR_STATE_OPEN);

            if (!ctx->hold_alert_sent_for_cycle) {
                ctx->hold_alert_sent_for_cycle = true;
                raise_stability_alert("stabilizing grid, holding activation");
            }

            if (ctx->stable_elapsed_ms >= policy->stability_window_ms) {
                ctx->grid_state                = SAFETY_GRID_NORMAL;
                ctx->hold_alert_sent_for_cycle = false;
                (void)actuator_set_state(&s_emergency_relay, ACTUATOR_STATE_OPEN);
                (void)actuator_set_state(
                    &s_aux_relay,
                    ctx->desired_aux_closed ? ACTUATOR_STATE_CLOSED : ACTUATOR_STATE_OPEN);
                if (ctx->desired_relay_closed) {
                    (void)actuator_set_state(&s_main_actuator, ACTUATOR_STATE_CLOSED);
                }
            }
            break;
        }

        case SAFETY_GRID_FAULT:
            /* Stay tripped until an explicit ClearFaults command */
            actuator_emergency_trip(&s_main_actuator);
            (void)actuator_set_state(&s_aux_relay, ACTUATOR_STATE_OPEN);
            break;

        default:
            break;
        }
    }

    /* 5. Publish non-blocking-safe snapshot */
    safety_snapshot_t snap;
    fill_snapshot_from_telemetry(&snap, ctx, timestamp_ms, &telemetry,
                                 fault_oc, fault_ov,
                                 is_undervoltage || is_outage);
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

        /* Opportunistic sensor re-probe if the meter was missing at boot */
        if (!s_sensor.initialized &&
            (now - s_last_sensor_probe_ms) >= SENSOR_RETRY_INTERVAL_MS) {
            s_last_sensor_probe_ms = now;
            if (sensor_probe() == BUS_OK) {
                PR_NOTICE("[SAFETY] ACS71020 detected on SPI2");
                apply_overcurrent_threshold(&s_ctx.policy);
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
            /* Fell far behind (e.g. flash write): resynchronise the grid */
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
    s_snapshot.grid_state          = SAFETY_GRID_HOLD_OFF;
    s_snapshot.main_actuator_state = ACTUATOR_STATE_OPEN;

    memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.grid_state = SAFETY_GRID_HOLD_OFF;

    /* FRAM policy load (failure is non-fatal: defaults are used) */
    spi_bus_interface_t fram_bus = board_port_fram_spi();
    if (fram_mb85rs64_init(&s_fram, &fram_bus) == BUS_OK) {
        s_fram_ready = true;
        PR_NOTICE("[SAFETY] MB85RS64 FRAM detected");
    } else {
        s_fram_ready = false;
        PR_WARN("[SAFETY] MB85RS64 FRAM not detected, using default policy");
    }
    policy_load(&s_ctx.policy);
    s_policy_view = s_ctx.policy;

    /* Actuators: active-high drivers, initialised OPEN (safe) */
    gpio_interface_t triac_gpio  = board_port_gpio((uint8_t)PIN_ACTUATOR_TRIAC);
    gpio_interface_t emerg_gpio  = board_port_gpio((uint8_t)PIN_ACTUATOR_RELAY_MAIN);
    gpio_interface_t aux_gpio    = board_port_gpio((uint8_t)PIN_ACTUATOR_RELAY_AUX);

    if (actuator_init(&s_main_actuator, ACTUATOR_TYPE_TRIAC_FAST,
                      &triac_gpio, NULL, true) != BUS_OK ||
        actuator_init(&s_emergency_relay, ACTUATOR_TYPE_RELAY_STATIC,
                      &emerg_gpio, NULL, true) != BUS_OK ||
        actuator_init(&s_aux_relay, ACTUATOR_TYPE_RELAY_STATIC,
                      &aux_gpio, NULL, true) != BUS_OK) {
        PR_ERR("[SAFETY] Actuator init failed");
        return -1;
    }

    /* Meter: keep running even if initial probe fails (fail-safe trip and
     * retry from the safety loop). */
    s_last_sensor_probe_ms = tal_system_get_millisecond();
    if (sensor_probe() == BUS_OK) {
        PR_NOTICE("[SAFETY] ACS71020 Power Metering IC initialized on SPI2");
        apply_overcurrent_threshold(&s_ctx.policy);
    } else {
        PR_WARN("[SAFETY] ACS71020 not detected at boot, will retry");
    }

    s_initialized = true;
    PR_NOTICE("[SAFETY] Policy: V[%.1f..%.1f] outage<%.1fV dV<%.1fV window=%ums I<%.1fA",
              s_ctx.policy.min_stable_voltage_rms, s_ctx.policy.max_voltage_rms,
              s_ctx.policy.outage_voltage_rms, s_ctx.policy.max_fluctuation_dv,
              (unsigned)s_ctx.policy.stability_window_ms, s_ctx.policy.max_current_rms);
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
