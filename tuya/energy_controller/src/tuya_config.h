/**
 * @file tuya_config.h
 * @brief Tuya IoT product configuration (PID + OpenSDK license).
 *
 * Real credentials MUST NOT be committed. Copy
 * tuya_config_secrets.h.example -> tuya_config_secrets.h next to this file
 * and fill in the values from https://iot.tuya.com (product PID) and
 * https://platform.tuya.com/purchase/index?type=6 (OpenSDK license).
 * tuya_config_secrets.h is listed in .gitignore.
 */

#ifndef TUYA_CONFIG_H_
#define TUYA_CONFIG_H_

#if defined(__has_include)
#if __has_include("tuya_config_secrets.h")
#include "tuya_config_secrets.h"
#endif
#endif

/* Placeholders only: replace through tuya_config_secrets.h */
#ifndef TUYA_PRODUCT_ID
#define TUYA_PRODUCT_ID        "your_product_id_here"
#endif

#ifndef TUYA_OPENSDK_UUID
#define TUYA_OPENSDK_UUID      "uuidxxxxxxxxxxxxxxxx"
#endif

#ifndef TUYA_OPENSDK_AUTHKEY
#define TUYA_OPENSDK_AUTHKEY   "keyxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"
#endif

/*
 * Optional PINCODE for Tuya Wi-Fi AP provisioning. The pincode is generated
 * by the Tuya PMS system next to the OpenSDK license. Define it in
 * tuya_config_secrets.h when AP provisioning (instead of BLE) is required.
 */
/* #define TUYA_NETCFG_PINCODE   "xxxxxxxx" */

#endif /* TUYA_CONFIG_H_ */
