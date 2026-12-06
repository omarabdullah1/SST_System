//! # Centralized Platform Configuration & Policy Defaults
//!
//! Mirrors `c_drivers/include/platform_config.h` for Rust subsystems:
//! - ESP32 hardware pin assignments
//! - Multi-SSID Wi-Fi candidate list for RSSI-based AP selection
//! - Runtime-configurable voltage stability & protection thresholds
//! - 100% wireless Peer-to-Peer protocol flags

use heapless::{String, Vec};

pub const MAX_SAVED_SSIDS: usize = 4;
pub const MAX_WIRELESS_PEERS: usize = 16;

/// Hardware GPIO Pin Mapping (ESP32)
#[derive(Debug, Clone, Copy)]
pub struct PinMap {
    pub spi_sck: u8,
    pub spi_mosi: u8,
    pub spi_miso: u8,
    pub cs_fram: u8,
    pub cs_meter: u8,
    pub i2c_sda: u8,
    pub i2c_scl: u8,
    pub actuator_triac: u8,
    pub actuator_relay_main: u8,
    pub actuator_relay_aux: u8,
}

impl Default for PinMap {
    fn default() -> Self {
        Self {
            spi_sck: 14,
            spi_mosi: 13,
            spi_miso: 12,
            cs_fram: 15,
            cs_meter: 16,
            i2c_sda: 21,
            i2c_scl: 22,
            actuator_triac: 2,
            actuator_relay_main: 4,
            actuator_relay_aux: 5,
        }
    }
}

/// Saved Wi-Fi AP credentials candidate
#[derive(Debug, Clone)]
pub struct WifiCredentialSlot {
    pub ssid: String<32>,
    pub password: String<64>,
    pub priority: u8,
}

impl WifiCredentialSlot {
    pub fn new(ssid: &str, password: &str, priority: u8) -> Self {
        let mut s = String::new();
        let _ = s.push_str(ssid);
        let mut p = String::new();
        let _ = p.push_str(password);
        Self {
            ssid: s,
            password: p,
            priority,
        }
    }
}

/// Collection of known Wi-Fi networks evaluated by RSSI during station startup
#[derive(Debug, Clone, Default)]
pub struct WifiNetworkList {
    pub candidates: Vec<WifiCredentialSlot, MAX_SAVED_SSIDS>,
    pub min_acceptable_rssi_dbm: i8,
}

impl WifiNetworkList {
    pub fn new() -> Self {
        Self {
            candidates: Vec::new(),
            min_acceptable_rssi_dbm: -88,
        }
    }

    pub fn add_candidate(&mut self, ssid: &str, password: &str, priority: u8) -> bool {
        if ssid.is_empty() {
            return false;
        }
        if let Some(existing) = self.candidates.iter_mut().find(|c| c.ssid.as_str() == ssid) {
            let mut p = String::new();
            let _ = p.push_str(password);
            existing.password = p;
            existing.priority = priority;
            return true;
        }
        self.candidates
            .push(WifiCredentialSlot::new(ssid, password, priority))
            .is_ok()
    }
}

/// Runtime-configurable voltage stability and protection thresholds.
/// Placeholder defaults are intentionally separated from protection logic so
/// exact thresholds can be provisioned or updated at runtime without code edits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VoltageProtectionPolicy {
    pub v_nominal_rms: f32,
    pub max_voltage_rms: f32,
    pub min_stable_voltage_rms: f32,
    pub outage_voltage_rms: f32,
    pub max_fluctuation_dv: f32,
    pub stability_window_ms: u32,
    pub max_current_rms: f32,
}

impl Default for VoltageProtectionPolicy {
    fn default() -> Self {
        Self {
            v_nominal_rms: 220.0,
            max_voltage_rms: 265.0,
            min_stable_voltage_rms: 175.0,
            outage_voltage_rms: 85.0,
            max_fluctuation_dv: 12.0,
            stability_window_ms: 3000,
            max_current_rms: 25.0,
        }
    }
}

/// Wireless inter-board transport protocol selection bitmask
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct P2pProtocolMask(pub u8);

impl P2pProtocolMask {
    pub const ESPNOW: u8 = 1 << 0;
    pub const WIFI_UDP: u8 = 1 << 1;
    pub const MQTT_PEERS: u8 = 1 << 2;
    pub const BLE_GATT: u8 = 1 << 3;

    pub const fn default_wireless() -> Self {
        Self(Self::ESPNOW | Self::WIFI_UDP | Self::MQTT_PEERS)
    }

    #[inline]
    pub const fn supports(self, flag: u8) -> bool {
        (self.0 & flag) != 0
    }
}

/// Top-level system configuration container
#[derive(Debug, Clone)]
pub struct PlatformConfig {
    pub pins: PinMap,
    pub wifi_networks: WifiNetworkList,
    pub protection: VoltageProtectionPolicy,
    pub p2p_protocols: P2pProtocolMask,
    pub cooperative_safety_enabled: bool,
    pub safety_tick_ms: u32,
    pub telemetry_publish_ms: u32,
    pub p2p_beacon_ms: u32,
    pub p2p_peer_timeout_ms: u32,
    pub softap_ssid_prefix: &'static str,
}

impl Default for PlatformConfig {
    fn default() -> Self {
        Self {
            pins: PinMap::default(),
            wifi_networks: WifiNetworkList::new(),
            protection: VoltageProtectionPolicy::default(),
            p2p_protocols: P2pProtocolMask::default_wireless(),
            cooperative_safety_enabled: true,
            safety_tick_ms: 10,
            telemetry_publish_ms: 1000,
            p2p_beacon_ms: 500,
            p2p_peer_timeout_ms: 3500,
            softap_ssid_prefix: "IOT_DEVICE",
        }
    }
}
