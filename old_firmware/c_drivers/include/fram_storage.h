/**
 * @file fram_storage.h
 * @brief Non-Volatile Memory (MB85RS64 FRAM) Sector Map & Persistence Contracts.
 *
 * Wraps the low-level SPI FRAM driver (fram_mb85rs64.h) and defines the
 * deterministic sector layout for configuration, calibration, runtime states,
 * and protection policies to prevent flash wear and power-down data loss.
 */

#ifndef FRAM_STORAGE_H
#define FRAM_STORAGE_H

#include "fram_mb85rs64.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* MB85RS64 8KB FRAM Sector Addresses */
#define FRAM_SECTOR_CONFIG_ADDR     0x0000U  /* Primary DeviceConfig + CRC32 */
#define FRAM_SECTOR_CALIB_ADDR      0x0400U  /* Sensor CalibrationBlock + CRC32 */
#define FRAM_SECTOR_STATE_ADDR      0x0800U  /* RuntimeStateBlock (boot/fault/relay) */
#define FRAM_SECTOR_POLICY_ADDR     0x0C00U  /* VoltagePolicy + Backup SSIDs + P2P Mask */

/* Sector Magic Identifiers */
#define FRAM_MAGIC_CONFIG           0x4652414DU  /* "FRAM" */
#define FRAM_MAGIC_CALIB            0x43414C49U  /* "CALI" */
#define FRAM_MAGIC_STATE            0x53544154U  /* "STAT" */
#define FRAM_MAGIC_POLICY           0x504F4C59U  /* "POLY" */

#ifdef __cplusplus
}
#endif

#endif /* FRAM_STORAGE_H */
