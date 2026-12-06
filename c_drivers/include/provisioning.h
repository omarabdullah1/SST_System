/**
 * @file provisioning.h
 * @brief SoftAP Lifecycle, HTTP Provisioning Endpoint, and MAC QR Code Contract.
 *
 * Defines shared constants and C-ABI structures for device onboarding
 * (GET / with SVG QR code of device MAC, POST /provision_config JSON payload,
 * and FRAM commit before station-mode reboot).
 */

#ifndef PROVISIONING_H
#define PROVISIONING_H

#include "platform_config.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROVISION_ENDPOINT_PATH     "/provision_config"
#define PROVISION_QR_URI_PREFIX     "magistrala://provision?mac="
#define PROVISION_HTTP_RX_BUF_SIZE  4096U

typedef enum {
    PROV_STATE_CHECK_STORAGE = 0,
    PROV_STATE_PROVISIONED_READY = 1,
    PROV_STATE_SOFTAP_RUNNING = 2,
    PROV_STATE_VALIDATION_ERROR = 3,
    PROV_STATE_COMMITTED_FRAM = 4,
    PROV_STATE_REBOOT_REQUIRED = 5
} provisioning_state_t;

typedef struct {
    char     wifi_ssid[32];
    char     wifi_password[64];
    char     server_ip[32];
    uint16_t port;
    char     domain_id[48];
    char     client_id[64];
    char     client_secret[128];
    char     channel_id[48];
    char     telemetry_topic[128];
    char     control_topic[128];
    uint8_t  p2p_protocol_mask;
    bool     cooperative_safety;
} provision_payload_t;

#ifdef __cplusplus
}
#endif

#endif /* PROVISIONING_H */
