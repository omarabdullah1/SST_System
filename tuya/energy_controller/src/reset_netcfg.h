/**
 * @file reset_netcfg.h
 * @brief Triple-reset network configuration clear (restores pairing mode).
 */

#ifndef __RESET_NETCFG_H__
#define __RESET_NETCFG_H__

#include "tuya_cloud_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Count this boot; the counter is cleared 5 seconds after boot.
 *        Three boot cycles within 5 s of each other trigger a Tuya reset.
 */
int reset_netconfig_start(void);

/**
 * @brief Perform the Tuya reset if the triple-reset condition is met.
 */
int reset_netconfig_check(void);

#ifdef __cplusplus
}
#endif

#endif /* __RESET_NETCFG_H__ */
