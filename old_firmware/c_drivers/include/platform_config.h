/**
 * @file platform_config.h
 * @brief Centralized Pin-Outs, System Timing, Network Selection, and Protection Defaults.
 *
 * All board-specific hardware mappings, Wi-Fi multi-AP scan parameters,
 * configurable voltage-stability thresholds, and wireless P2P node settings
 * are consolidated here.
 */

#ifndef PLATFORM_CONFIG_H
#define PLATFORM_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. ESP32 Hardware Pin Mapping
 * ============================================================================ */
#define PIN_SPI_SCK             14U
#define PIN_SPI_MOSI            13U
#define PIN_SPI_MISO            12U
#define PIN_CS_FRAM             15U
#define PIN_CS_METER            16U

#define PIN_I2C_SDA             21U
#define PIN_I2C_SCL             22U

#define PIN_ACTUATOR_TRIAC      2U   /* Fast cut-off Triac / Primary Emergency Output */
#define PIN_ACTUATOR_RELAY_MAIN 4U   /* Main Grid Relay / Inverter Interlock */
#define PIN_ACTUATOR_RELAY_AUX  5U   /* Auxiliary Load Relay */

/* ============================================================================
 * 2. Task Timing & Scheduling Constants (Embassy Async Domains)
 * ============================================================================ */
#define SAFETY_TASK_TICK_MS         10U    /* 100 Hz deterministic protection loop */
#define TELEMETRY_PUBLISH_MS        1000U  /* 1 Hz cloud telemetry cadence */
#define MQTT_KEEPALIVE_SEC          60U
#define P2P_BEACON_INTERVAL_MS      500U   /* Wireless peer discovery/heartbeat */
#define P2P_TELEMETRY_SHARE_MS      1000U  /* Sensor snapshot sharing cadence */
#define P2P_PEER_TIMEOUT_MS         3500U  /* Offline threshold for peer fail-safe */

/* ============================================================================
 * 3. Wi-Fi Multi-SSID & SoftAP Provisioning Parameters
 * ============================================================================ */
#define MAX_SAVED_SSIDS             4U
#define WIFI_SCAN_MAX_APS           16U
#define WIFI_MIN_ACCEPTABLE_RSSI    (-88)  /* dBm floor for candidate APs */

#define SOFTAP_SSID_PREFIX          "IOT_DEVICE"
#define SOFTAP_IP_A                 192U
#define SOFTAP_IP_B                 168U
#define SOFTAP_IP_C                 4U
#define SOFTAP_IP_D                 1U
#define SOFTAP_HTTP_PORT            80U

/* ============================================================================
 * 4. Voltage Stability & Protection Defaults (Runtime Configurable via FRAM/MQTT)
 *    Note: Placeholder nominal defaults; tune at commissioning/runtime without
 *    recompiling safety state machine logic.
 * ============================================================================ */
#define DEFAULT_V_NOMINAL_RMS       220.0f
#define DEFAULT_V_OVER_TRIP_RMS     265.0f
#define DEFAULT_V_UNDER_TRIP_RMS    175.0f
#define DEFAULT_V_OUTAGE_RMS        85.0f
#define DEFAULT_V_FLUCT_MAX_DV      12.0f  /* Max allowed step delta (V_RMS) during stabilization */
#define DEFAULT_V_STABLE_WINDOW_MS  3000U  /* Continuous stable window before relay/inverter enable */
#define DEFAULT_I_OVER_TRIP_RMS     25.0f

/* ============================================================================
 * 5. Wireless Peer-to-Peer (P2P) Multi-Board Configuration (100% Wireless)
 * ============================================================================ */
#define MAX_WIRELESS_PEERS          16U
#define P2P_UDP_PORT                55220U

/* Bitmask for active wireless inter-board protocols */
#define P2P_PROTO_ESPNOW            (1U << 0)
#define P2P_PROTO_WIFI_UDP          (1U << 1)
#define P2P_PROTO_MQTT_PEERS        (1U << 2)
#define P2P_PROTO_BLE_GATT          (1U << 3)

#define DEFAULT_P2P_PROTO_MASK      (P2P_PROTO_ESPNOW | P2P_PROTO_WIFI_UDP | P2P_PROTO_MQTT_PEERS)

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_CONFIG_H */
