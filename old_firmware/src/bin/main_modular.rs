//! # Production Modular IoT Firmware Entrypoint (Hardware-Mocked Embassy Skeleton)
//!
//! Demonstrates the decoupled architectural pillars with zero hardware dependencies:
//! 1. Injected bus interfaces to standalone C drivers via FFI.
//! 2. FRAM-backed zero-wear state, policy & boot mode validation.
//! 3. Configurable voltage stability hold-off & cooperative P2P Node Manager.
//! 4. Bifurcated execution: High-Priority Safety Loop + Background Telemetry Loop.

#![no_std]
#![no_main]

use bare_metal_iot::drivers::acs71020::{Acs71020Driver, AcsConfig};
use bare_metal_iot::drivers::actuator::{ActuatorDriver, ActuatorType};
use bare_metal_iot::drivers::bus::{create_gpio_interface, create_spi_interface, RawGpioPin, RawSpiDevice};
use bare_metal_iot::drivers::fram::FramDriver;
use bare_metal_iot::net::mqtt_client::{MagistralaMqttClient, MagistralaMqttConfig};
use bare_metal_iot::net::wifi_adapter::WifiNetworkAdapter;
use bare_metal_iot::p2p::{NodeId, P2pNodeManager};
use bare_metal_iot::platform_config::PlatformConfig;
use bare_metal_iot::provisioning::state_machine::ProvisioningEngine;
use bare_metal_iot::state::fram_manager::{cstr_bytes_to_str, FramStateManager};
use bare_metal_iot::tasks::ipc::{ActuatorCommand, LockFreeSnapshotCell};
use bare_metal_iot::tasks::safety_task::{SafetyTaskContext, SafetyTaskLimits};
use bare_metal_iot::tasks::telemetry_task::TelemetryTaskContext;
use heapless::String as HString;

static IPC_CELL: LockFreeSnapshotCell = LockFreeSnapshotCell::new();

struct HardwareSpi;
impl RawSpiDevice for HardwareSpi {
    fn transfer(&mut self, _tx: *const u8, _rx: *mut u8, _len: usize) -> Result<(), ()> {
        Ok(())
    }
    fn set_cs(&mut self, _assert: bool) {}
    fn delay_us(&mut self, _us: u32) {}
}

struct HardwareGpioPin {
    high: bool,
}
impl RawGpioPin for HardwareGpioPin {
    fn set_level(&mut self, high: bool) {
        self.high = high;
    }
    fn get_level(&self) -> bool {
        self.high
    }
}

fn system_reset() -> ! {
    loop {}
}

#[esp_hal::entry]
fn main() -> ! {
    let platform_cfg = PlatformConfig::default();

    let mut raw_spi = HardwareSpi;
    let mut raw_relay_pin = HardwareGpioPin { high: false };

    let spi_bus = create_spi_interface(&mut raw_spi);
    let relay_pin = create_gpio_interface(&mut raw_relay_pin);

    let mut fram = FramDriver::new(spi_bus).expect("FRAM Init Failed");
    let mut acs71020 = Acs71020Driver::new(spi_bus, AcsConfig::default()).expect("ACS71020 Init Failed");
    let mut actuator = ActuatorDriver::new(ActuatorType::TriacFast, relay_pin, None, true)
        .expect("Actuator Init Failed");

    let mut fram_manager = FramStateManager::new(&mut fram);
    let _runtime_state = fram_manager.update_boot_cycle().unwrap_or_default();

    let mut provisioning_engine = ProvisioningEngine::new(&mut fram_manager);
    let (device_config, policy_block) = match provisioning_engine.check_boot_mode() {
        Ok(res) => res,
        Err(_) => {
            system_reset();
        }
    };

    let wifi_adapter = WifiNetworkAdapter::new(
        cstr_bytes_to_str(&device_config.wifi_ssid),
        cstr_bytes_to_str(&device_config.wifi_password),
    );
    let mqtt_cfg = MagistralaMqttConfig {
        server_ip: HString::new(),
        port: device_config.port,
        client_id: HString::new(),
        client_secret: HString::new(),
        domain_id: HString::new(),
        channel_id: HString::new(),
        telemetry_topic: HString::new(),
        control_topic: HString::new(),
        peer_topic: HString::new(),
    };
    let mqtt_client = MagistralaMqttClient::new(wifi_adapter, mqtt_cfg);

    let mut safety_ctx = SafetyTaskContext::new(
        &mut acs71020,
        &mut actuator,
        None,
        &IPC_CELL,
        SafetyTaskLimits {
            policy: policy_block.to_voltage_policy(),
        },
    );

    let mut _telemetry_ctx = TelemetryTaskContext::new(
        mqtt_client,
        &IPC_CELL,
        platform_cfg.telemetry_publish_ms,
    );

    let mut _p2p_mgr = P2pNodeManager::new(
        NodeId::from_mac([0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01]),
        platform_cfg.p2p_protocols,
        platform_cfg.cooperative_safety_enabled,
    );

    let mut timestamp_ms: u64 = 0;
    let mut pending_cmd: Option<ActuatorCommand> = None;

    loop {
        safety_ctx.step(timestamp_ms, pending_cmd.take());
        timestamp_ms = timestamp_ms.wrapping_add(10);
    }
}
