/**
 * @file app_config.h
 * @brief Application-level constants: timing, task stacks and Tuya DP IDs.
 *
 * Hardware pin-outs and protection defaults live in
 * c_drivers/include/platform_config.h (single source of truth).
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "platform_config.h"

/* ============================================================================
 * Task configuration
 * ============================================================================ */
#define SAFETY_TASK_STACK_BYTES       4096U
#define TELEMETRY_TASK_STACK_BYTES    6144U
#define APP_THREAD_STACK_BYTES        4096U   /* TuyaOpen app main thread */

#define APP_TELEMETRY_POLL_MS         100U    /* telemetry task poll interval */
#define APP_TELEMETRY_HEARTBEAT_MS    1000U   /* full DP set heartbeat */

/* ============================================================================
 * Tuya Data Point (DP) IDs
 * Must match the "Smart Energy Strip" product schema on the Tuya IoT platform.
 *
 *   DP1  switch_1     bool   rw  channel 1 (TRIAC_1)
 *   DP2  switch_2     bool   rw  channel 2 (TRIAC_2)
 *   DP3  switch_3     bool   rw  channel 3 (latching relay)
 *   DP18 cur_current  value  ro  0..30000 mA, scale 0 (total of 3 channels)
 *   DP19 cur_power    value  ro  0..50000, scale 1 (0.1 W, total)
 *   DP20 cur_voltage  value  ro  0..5000, scale 1 (0.1 V, grid reference)
 * ============================================================================ */
#define DP_ID_SWITCH_1                1U
#define DP_ID_SWITCH_2                2U
#define DP_ID_SWITCH_3                3U
#define DP_ID_CUR_CURRENT             18U
#define DP_ID_CUR_POWER               19U
#define DP_ID_CUR_VOLTAGE             20U

/* DP value ranges (must match the DP schema on the Tuya IoT platform) */
#define DP_CUR_CURRENT_MIN            0
#define DP_CUR_CURRENT_MAX            30000   /* 0 .. 30000 mA (scale 0) */

#define DP_CUR_POWER_MIN              0
#define DP_CUR_POWER_MAX              50000   /* 0.0 .. 5000.0 W (scale 1) */

#define DP_CUR_VOLTAGE_MIN            0
#define DP_CUR_VOLTAGE_MAX            5000    /* 0.0 .. 500.0 V (scale 1) */

/* Total number of DPs reported in one object report (see dp_handler.c) */
#define APP_DP_COUNT                  6U

/* ============================================================================
 * Bench test mode (TEMPORARY - MUST be 0 for production)
 * When 1, the safety controller bypasses the grid-voltage and per-channel
 * sensor interlocks so outputs can be toggled from the app while the board
 * runs on USB power only (no 220V AC). Over-current protection stays active.
 * ============================================================================ */
#ifndef APP_BENCH_TEST
#define APP_BENCH_TEST                1
#endif

#ifndef PROJECT_VERSION
#define PROJECT_VERSION               "1.0.0"
#endif

#endif /* APP_CONFIG_H */
