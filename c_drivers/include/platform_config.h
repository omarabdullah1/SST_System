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
 * 1. ESP32-S3 Hardware Pin Mapping (Smart Home V1.0 board)
 *
 * Shared SPI bus (3x ACS71020, software chip-selects):
 *   MOSI=GPIO35, SCK=GPIO36, MISO=GPIO37
 *   CS1=GPIO38 (U8), CS2=GPIO45 (U9), CS3=GPIO46 (U10)
 *
 * Outputs (active high, LOW = open / safe):
 *   Channel 1: TRIAC_1  (GPIO6, VOM160RT -> BTA316B)
 *   Channel 2: TRIAC_2  (GPIO7, VOM160RT -> BTA316B)
 *   Channel 3: latching relay ADW1205HLW (2-coil, SET=GPIO5, REST=GPIO4)
 *
 * Inputs:
 *   ZCD = GPIO8 (zero-cross detector, unused: outputs are on/off only)
 * ============================================================================ */
#define PIN_SPI_SCK             36U
#define PIN_SPI_MOSI            35U
#define PIN_SPI_MISO            37U
#define PIN_CS_METER_1          38U   /* U8 ACS71020, channel 1 */
#define PIN_CS_METER_2          45U   /* U9 ACS71020, channel 2 */
#define PIN_CS_METER_3          46U   /* U10 ACS71020, channel 3 */

#define PIN_ACTUATOR_TRIAC_1    6U    /* Channel 1 triac (active high) */
#define PIN_ACTUATOR_TRIAC_2    7U    /* Channel 2 triac (active high) */
#define PIN_ACTUATOR_RELAY_SET  5U    /* Channel 3 latching relay SET coil */
#define PIN_ACTUATOR_RELAY_REST 4U    /* Channel 3 latching relay REST coil */
#define PIN_ZCD_INPUT           8U    /* Zero-cross detector (unused) */

#define BOARD_NUM_CHANNELS      3U
#define ACTUATOR_RELAY_PULSE_MS 50U   /* ADW1205HLW set/reset pulse (>=30 ms) */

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
