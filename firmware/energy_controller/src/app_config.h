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
 * Must match the DP list defined for the product in the Tuya IoT platform.
 * ============================================================================ */
#define DP_ID_SWITCH                  1U     /* bool  rw  main output (triac) */
#define DP_ID_CUR_VOLTAGE             18U    /* value ro  V, scale 1 */
#define DP_ID_CUR_POWER               19U    /* value ro  W, scale 1 */
#define DP_ID_CUR_CURRENT             20U    /* value ro  mA, scale 0 */
#define DP_ID_SWITCH_AUX              102U   /* bool  rw  aux load relay (GPIO5) */
#define DP_ID_EMERGENCY_TRIP          103U   /* bool  wr  momentary: trip output */
#define DP_ID_CLEAR_FAULTS            104U   /* bool  wr  momentary: clear faults */
#define DP_ID_POWER_FACTOR            105U   /* value ro  0..1000, scale 3 */
#define DP_ID_GRID_STATE              106U   /* enum  ro  0 hold-off / 1 normal / 2 outage / 3 fault */
#define DP_ID_FAULT                   107U   /* bitmap ro bit0 OC / bit1 OV / bit2 UV / bit3 hold-off */

/* DP fault bitmap bits (DP107) */
#define DP_FAULT_BIT_OVERCURRENT      (1U << 0)
#define DP_FAULT_BIT_OVERVOLTAGE      (1U << 1)
#define DP_FAULT_BIT_UNDERVOLTAGE     (1U << 2)
#define DP_FAULT_BIT_HOLDOFF          (1U << 3)

/* DP value ranges (must match the DP schema on the Tuya IoT platform) */
#define DP_CUR_VOLTAGE_MIN            0
#define DP_CUR_VOLTAGE_MAX            5000    /* 0.0 .. 500.0 V (scale 1) */

#define DP_CUR_POWER_MIN              0
#define DP_CUR_POWER_MAX              100000  /* 0.0 .. 10000.0 W (scale 1) */

#define DP_CUR_CURRENT_MIN            0
#define DP_CUR_CURRENT_MAX            100000  /* 0 .. 100000 mA */

#define DP_POWER_FACTOR_MIN           0
#define DP_POWER_FACTOR_MAX           1000    /* 0.000 .. 1.000 (scale 3) */

#define DP_GRID_STATE_MIN             0
#define DP_GRID_STATE_MAX             3

#define DP_FAULT_MIN                  0
#define DP_FAULT_MAX                  15

/* Total number of DPs reported in one object report (see dp_handler.c) */
#define APP_DP_COUNT                  10U

#ifndef PROJECT_VERSION
#define PROJECT_VERSION               "1.0.0"
#endif

#endif /* APP_CONFIG_H */
