//! # Production ESP32 Emergency Light Controller Firmware
//!
//! Full Embassy Async + C-FFI Modular Architecture:
//! - Centralized `PlatformConfig` + FRAM-persisted `ProtectionPolicyBlock` (no flash wear)
//! - Isolated `SoftApHttpStrategy` (`GET /` MAC QR + `POST /provision_config`)
//! - Automatic Wi-Fi scan during station connect to lock onto strongest RSSI AP
//! - Unified `PowerMeterSensor` (ACS71020/STPM33 over SPI/I2C) + Voltage Stability Hold-Off
//! - Real-time broker alerts (`"Grid voltage unstable, holding activation..."`)
//! - 100% Wireless Peer-to-Peer multi-board clustering (MAC Node IDs, ESP-NOW + Wi-Fi UDP + MQTT Peers)
//! - Bifurcated Embassy Execution: High-Priority `InterruptExecutor` Safety Task + Background Network/P2P Task

#![no_std]
#![no_main]

extern crate alloc;

use bare_metal_iot::drivers::acs71020::{Acs71020Driver, AcsConfig};
use bare_metal_iot::drivers::actuator::{ActuatorDriver, ActuatorType};
use bare_metal_iot::drivers::bus::{create_gpio_interface, create_spi_interface};
use bare_metal_iot::drivers::esp32::{Esp32GpioPin, Esp32SpiDevice};
use bare_metal_iot::drivers::fram::FramDriver;
use bare_metal_iot::drivers::{ActivePowerSensor, BenchFallbackSensor};
use bare_metal_iot::net::mqtt_client::{MagistralaMqttClient, MagistralaMqttConfig};
use bare_metal_iot::net::network_interface::NetworkInterface;
use bare_metal_iot::net::wifi_adapter::{Esp32WifiStationAdapter, StationSocketBuffers};
use bare_metal_iot::p2p::{
    EspNowPeerTransport, MqttPeerCodec, NodeId, P2pNodeManager, WifiUdpPeerTransport,
    WirelessPeerTransport, WirelessProtocolKind, FRAME_MAX_WIRE_LEN, P2P_UDP_PORT,
};
use bare_metal_iot::platform_config::{P2pProtocolMask, PlatformConfig, VoltageProtectionPolicy, WifiNetworkList};
use bare_metal_iot::provisioning::state_machine::{ProvisioningEngine, ProvisioningState};
use bare_metal_iot::provisioning::strategy::SoftApHttpStrategy;
use bare_metal_iot::state::fram_manager::{cstr_bytes_to_str, FramStateManager};
use bare_metal_iot::tasks::ipc::LockFreeSnapshotCell;
use bare_metal_iot::tasks::safety_task::{SafetyTaskContext, SafetyTaskLimits};
use bare_metal_iot::tasks::telemetry_task::TelemetryTaskContext;
use bare_metal_iot::tasks::SAFETY_CMD_CHANNEL;

use embassy_executor::Spawner;
use embassy_time::{Duration, Ticker, Timer};
use esp_backtrace as _;
use esp_hal::{
    gpio::{Level, Output, OutputConfig},
    interrupt::Priority,
    spi::{
        master::{Config as SpiConfig, Spi},
        Mode as SpiMode,
    },
    time::Rate,
};
use esp_println::println;
use esp_radio::wifi::{self, ap::AccessPointConfig, Config as WifiConfig};
use esp_rtos::embassy::InterruptExecutor;
use esp_storage::FlashStorage;
use heapless::String as HString;
use static_cell::StaticCell;

esp_bootloader_esp_idf::esp_app_desc!();

// Global lock-free telemetry snapshot cell (guarantees safety task never blocks)
static IPC_CELL: LockFreeSnapshotCell = LockFreeSnapshotCell::new();

// High-priority interrupt executor dedicated strictly to hardware protection
static HIGH_PRIO_EXEC: StaticCell<InterruptExecutor<1>> = StaticCell::new();

// Static hardware resource cells for `'static` Safety Task ownership
static SPI_CELL: StaticCell<Spi<'static, esp_hal::Blocking>> = StaticCell::new();
static CS_METER_CELL: StaticCell<Output<'static>> = StaticCell::new();
static TRIAC_OUT_CELL: StaticCell<Output<'static>> = StaticCell::new();
static RELAY_OUT_CELL: StaticCell<Output<'static>> = StaticCell::new();
static SOCKET_BUFS_CELL: StaticCell<StationSocketBuffers<'static>> = StaticCell::new();

fn now_ms() -> u64 {
    esp_hal::time::Instant::now()
        .duration_since_epoch()
        .as_millis()
}

/// High-Priority Deterministic Safety Task (preempts all Wi-Fi/MQTT/P2P work)
#[embassy_executor::task]
async fn high_priority_safety_task(
    spi_ref: &'static mut Spi<'static, esp_hal::Blocking>,
    cs_meter_ref: &'static mut Output<'static>,
    triac_out_ref: &'static mut Output<'static>,
    relay_out_ref: &'static mut Output<'static>,
    policy: VoltageProtectionPolicy,
    tick_ms: u32,
) {
    let mut meter_spi_dev = Esp32SpiDevice::new(spi_ref, cs_meter_ref);
    let mut triac_gpio_dev = Esp32GpioPin::new(triac_out_ref);
    let mut relay_gpio_dev = Esp32GpioPin::new(relay_out_ref);

    let meter_bus_iface = create_spi_interface(&mut meter_spi_dev);
    let triac_gpio_iface = create_gpio_interface(&mut triac_gpio_dev);
    let relay_gpio_iface = create_gpio_interface(&mut relay_gpio_dev);

    let mut active_sensor = match Acs71020Driver::new(meter_bus_iface, AcsConfig::default()) {
        Ok(drv) => {
            println!("[SENSOR] ACS71020 Power Metering IC initialized on SPI2.");
            ActivePowerSensor::Acs71020(drv)
        }
        Err(err) => {
            println!(
                "[WARN] ACS71020 not detected ({}). Running with BenchFallbackSensor ({:.1}V nominal).",
                err, policy.v_nominal_rms
            );
            ActivePowerSensor::BenchFallback(BenchFallbackSensor {
                nominal_voltage_rms: policy.v_nominal_rms,
            })
        }
    };
    let mut main_actuator = ActuatorDriver::new(ActuatorType::TriacFast, triac_gpio_iface, None, true)
        .expect("Main Actuator Init failed");
    let mut aux_actuator = ActuatorDriver::new(ActuatorType::RelayStatic, relay_gpio_iface, None, true)
        .expect("Aux Actuator Init failed");

    let mut safety_ctx = SafetyTaskContext::new(
        &mut active_sensor,
        &mut main_actuator,
        Some(&mut aux_actuator),
        &IPC_CELL,
        SafetyTaskLimits { policy },
    );

    let mut ticker = Ticker::every(Duration::from_millis(tick_ms as u64));
    loop {
        let pending_cmd = SAFETY_CMD_CHANNEL.try_receive().ok();
        safety_ctx.step(now_ms(), pending_cmd);
        ticker.next().await;
    }
}

/// Background Wireless Networking, Magistrala MQTT, and P2P Cluster Task
#[embassy_executor::task]
async fn background_network_and_p2p_task(
    mut telemetry_ctx: TelemetryTaskContext<'static, Esp32WifiStationAdapter<'static>>,
    mut esp_now: EspNowPeerTransport<'static>,
    mut p2p_mgr: P2pNodeManager,
    beacon_interval_ms: u32,
    peer_timeout_ms: u32,
) {
    let udp_handle = telemetry_ctx.transport_mut().udp_handle();
    let udp_transport = WifiUdpPeerTransport::new(udp_handle, P2P_UDP_PORT);

    let mut last_beacon_ms: u64 = 0;
    let mut last_maint_ms: u64 = 0;

    let mut tx_frame = [0u8; FRAME_MAX_WIRE_LEN];
    let mut rx_frame = [0u8; FRAME_MAX_WIRE_LEN];
    let mut hex_buf = [0u8; FRAME_MAX_WIRE_LEN * 2];

    loop {
        let now = now_ms();

        // 1. Poll incoming ESP-NOW wireless frames (works even when Wi-Fi AP is offline)
        if p2p_mgr.proto_mask.supports(P2pProtocolMask::ESPNOW) {
            while let Some((_src_mac, n)) = esp_now.try_recv(&mut rx_frame) {
                let (reply_to, maybe_cmd) =
                    p2p_mgr.handle_raw_frame(&rx_frame[..n], now, WirelessProtocolKind::EspNow);
                if let Some(cmd) = maybe_cmd {
                    let _ = SAFETY_CMD_CHANNEL.try_send(cmd);
                }
                if let Some(target) = reply_to {
                    let snap = IPC_CELL.pull_latest();
                    if let Some(slen) = p2p_mgr.build_sensor_frame(&snap, &mut tx_frame) {
                        let _ = esp_now.send_bytes(target, &tx_frame[..slen]).await;
                    }
                }
            }
        }

        // 2. Poll incoming Wi-Fi LAN UDP peer frames when IP stack is up
        if p2p_mgr.proto_mask.supports(P2pProtocolMask::WIFI_UDP)
            && telemetry_ctx.transport_mut().is_connected()
        {
            telemetry_ctx.transport_mut().poll_stack();
            while let Some(n) =
                udp_transport.try_recv(telemetry_ctx.transport_mut().sockets_mut(), &mut rx_frame)
            {
                let (reply_to, maybe_cmd) =
                    p2p_mgr.handle_raw_frame(&rx_frame[..n], now, WirelessProtocolKind::WifiUdp);
                if let Some(cmd) = maybe_cmd {
                    let _ = SAFETY_CMD_CHANNEL.try_send(cmd);
                }
                if reply_to.is_some() {
                    let snap = IPC_CELL.pull_latest();
                    if let Some(slen) = p2p_mgr.build_sensor_frame(&snap, &mut tx_frame) {
                        let _ = udp_transport.send_broadcast(
                            telemetry_ctx.transport_mut().sockets_mut(),
                            &tx_frame[..slen],
                        );
                    }
                }
            }
        }

        // 3. Immediately broadcast cooperative safety transitions across all active wireless protocols
        let snap = IPC_CELL.pull_latest();
        if let Some(slen) = p2p_mgr.build_safety_sync_if_changed(&snap, &mut tx_frame) {
            if p2p_mgr.proto_mask.supports(P2pProtocolMask::ESPNOW) {
                let _ = esp_now.send_bytes(NodeId::BROADCAST, &tx_frame[..slen]).await;
            }
            if p2p_mgr.proto_mask.supports(P2pProtocolMask::WIFI_UDP)
                && telemetry_ctx.transport_mut().is_connected()
            {
                let _ = udp_transport.send_broadcast(
                    telemetry_ctx.transport_mut().sockets_mut(),
                    &tx_frame[..slen],
                );
            }
            if p2p_mgr.proto_mask.supports(P2pProtocolMask::MQTT_PEERS)
                && telemetry_ctx.is_mqtt_connected()
            {
                if let Some(hlen) = MqttPeerCodec::encode_hex(&tx_frame[..slen], &mut hex_buf) {
                    let _ = telemetry_ctx
                        .mqtt_client
                        .publish_peer_payload(&hex_buf[..hlen])
                        .await;
                }
            }
        }

        // 4. Periodic P2P discovery beacon + sensor snapshot sharing
        if now.saturating_sub(last_beacon_ms) >= beacon_interval_ms as u64 {
            last_beacon_ms = now;
            if let Some(blen) = p2p_mgr.build_beacon_frame(&mut tx_frame) {
                if p2p_mgr.proto_mask.supports(P2pProtocolMask::ESPNOW) {
                    let _ = esp_now.send_bytes(NodeId::BROADCAST, &tx_frame[..blen]).await;
                }
                if p2p_mgr.proto_mask.supports(P2pProtocolMask::WIFI_UDP)
                    && telemetry_ctx.transport_mut().is_connected()
                {
                    let _ = udp_transport.send_broadcast(
                        telemetry_ctx.transport_mut().sockets_mut(),
                        &tx_frame[..blen],
                    );
                }
            }
            if let Some(tlen) = p2p_mgr.build_sensor_frame(&snap, &mut tx_frame) {
                if p2p_mgr.proto_mask.supports(P2pProtocolMask::ESPNOW) {
                    let _ = esp_now.send_bytes(NodeId::BROADCAST, &tx_frame[..tlen]).await;
                }
                if p2p_mgr.proto_mask.supports(P2pProtocolMask::WIFI_UDP)
                    && telemetry_ctx.transport_mut().is_connected()
                {
                    let _ = udp_transport.send_broadcast(
                        telemetry_ctx.transport_mut().sockets_mut(),
                        &tx_frame[..tlen],
                    );
                }
                if p2p_mgr.proto_mask.supports(P2pProtocolMask::MQTT_PEERS)
                    && telemetry_ctx.is_mqtt_connected()
                {
                    if let Some(hlen) = MqttPeerCodec::encode_hex(&tx_frame[..tlen], &mut hex_buf) {
                        let _ = telemetry_ctx
                            .mqtt_client
                            .publish_peer_payload(&hex_buf[..hlen])
                            .await;
                    }
                }
            }
        }

        // 5. Expire offline peers & refresh cooperative safety state
        if now.saturating_sub(last_maint_ms) >= 500 {
            last_maint_ms = now;
            let coop_cmd = p2p_mgr.tick_maintenance(now, peer_timeout_ms as u64);
            let _ = SAFETY_CMD_CHANNEL.try_send(coop_cmd);
        }

        // 6. Run Magistrala MQTT telemetry, broker stability alerts, and control commands
        if let Some(cmd) = telemetry_ctx.step_with_p2p(now, Some(&mut p2p_mgr)).await {
            let _ = SAFETY_CMD_CHANNEL.try_send(cmd);
        }

        Timer::after_millis(20).await;
    }
}

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    // ──────────────────────────────────────────────────────────
    // 1. ESP32 Hardware, Heap & Embassy RTOS Initialization
    // ──────────────────────────────────────────────────────────
    esp_alloc::heap_allocator!(size: 128 * 1024);

    let peripherals = esp_hal::init(esp_hal::Config::default());
    let platform_cfg = PlatformConfig::default();

    println!("[BOOT] Emergency Light Controller Starting (Embassy + Wireless P2P)...");

    let timg0 = esp_hal::timer::timg::TimerGroup::new(peripherals.TIMG0);
    let sw_int = esp_hal::interrupt::software::SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_int.software_interrupt0);

    // ──────────────────────────────────────────────────────────
    // 2. SPI2 & FRAM Non-Volatile Boot Validation
    // ──────────────────────────────────────────────────────────
    let spi_config = SpiConfig::default()
        .with_frequency(Rate::from_mhz(10))
        .with_mode(SpiMode::_0);

    let mut spi = Spi::new(peripherals.SPI2, spi_config)
        .expect("SPI2 initialization failed")
        .with_sck(peripherals.GPIO14)
        .with_mosi(peripherals.GPIO13)
        .with_miso(peripherals.GPIO12);

    let mut cs_fram_pin = Output::new(peripherals.GPIO15, Level::High, OutputConfig::default());
    let cs_meter_pin = Output::new(peripherals.GPIO16, Level::High, OutputConfig::default());
    let triac_output = Output::new(peripherals.GPIO2, Level::Low, OutputConfig::default());
    let relay_output = Output::new(peripherals.GPIO4, Level::Low, OutputConfig::default());

    let (device_config, policy_block) = {
        let mut fram_spi_dev = Esp32SpiDevice::new(&mut spi, &mut cs_fram_pin);
        let fram_bus_iface = create_spi_interface(&mut fram_spi_dev);

        let mut fram_opt = match FramDriver::new(fram_bus_iface) {
            Ok(f) => {
                println!("[STORAGE] MB85RS64 SPI FRAM detected and initialized.");
                Some(f)
            }
            Err(err) => {
                println!(
                    "[WARN] MB85RS64 FRAM not detected ({}). Using internal FlashStorage fallback (0x3F0000).",
                    err
                );
                None
            }
        };

        let mut fram_mgr = match fram_opt.as_mut() {
            Some(fram) => FramStateManager::new(fram),
            None => FramStateManager::new_flash_fallback(FlashStorage::new(peripherals.FLASH)),
        };

        let runtime_state = fram_mgr.update_boot_cycle().unwrap_or_default();
        println!(
            "[BOOT] Boot Cycle: {}, Last Fault: 0x{:08X}",
            runtime_state.boot_count, runtime_state.last_fault_code
        );

        let mut prov_engine = ProvisioningEngine::new(&mut fram_mgr);
        match prov_engine.check_boot_mode() {
            Ok((cfg, policy)) => {
                println!("[BOOT] Persistent configuration & protection policy loaded.");
                (cfg, policy)
            }
            Err(ProvisioningState::UnprovisionedRunning) => {
                println!("[PROVISIONING] Unprovisioned! Launching SoftAP HTTP provisioning...");
                let ap_cfg = WifiConfig::AccessPoint(
                    AccessPointConfig::default().with_ssid(platform_cfg.softap_ssid_prefix),
                );
                let ctrl_cfg = esp_radio::wifi::ControllerConfig::default().with_initial_config(ap_cfg);
                let (_ctrl, interfaces) =
                    wifi::new(peripherals.WIFI, ctrl_cfg).expect("SoftAP Wi-Fi init failed");

                let mut softap_strat = SoftApHttpStrategy::new(platform_cfg.softap_ssid_prefix)
                    .with_interface(interfaces.access_point);

                match prov_engine.run_provisioning_sequence(&mut softap_strat).await {
                    Ok(()) => {
                        println!("[PROVISIONING] Saved to NV storage with CRC32. Rebooting...");
                        Timer::after_millis(150).await;
                        esp_hal::system::software_reset();
                    }
                    Err(e) => {
                        println!("[PROVISIONING] Failed: {:?}. Rebooting...", e);
                        Timer::after_millis(500).await;
                        esp_hal::system::software_reset();
                    }
                }
            }
            Err(_) => {
                println!("[FATAL] Unrecoverable provisioning state. Rebooting...");
                esp_hal::system::software_reset();
            }
        }
    };

    // ──────────────────────────────────────────────────────────
    // 3. Spawn High-Priority Safety Task on InterruptExecutor (Priority 3)
    // ──────────────────────────────────────────────────────────
    let spi_ref = SPI_CELL.init(spi);
    let cs_meter_ref = CS_METER_CELL.init(cs_meter_pin);
    let triac_out_ref = TRIAC_OUT_CELL.init(triac_output);
    let relay_out_ref = RELAY_OUT_CELL.init(relay_output);

    let high_exec = HIGH_PRIO_EXEC.init(InterruptExecutor::new(sw_int.software_interrupt1));
    let high_spawner = high_exec.start(Priority::Priority3);
    high_spawner.spawn(
        high_priority_safety_task(
            spi_ref,
            cs_meter_ref,
            triac_out_ref,
            relay_out_ref,
            policy_block.to_voltage_policy(),
            platform_cfg.safety_tick_ms,
        )
        .expect("Failed to spawn High-Priority Safety Task"),
    );

    // ──────────────────────────────────────────────────────────
    // 4. Initialize Wi-Fi RSSI Multi-SSID, Magistrala MQTT & Wireless P2P
    // ──────────────────────────────────────────────────────────
    let (wifi_ctrl, interfaces) =
        wifi::new(peripherals.WIFI, Default::default()).expect("Wi-Fi Station init failed");

    let local_mac = interfaces.station.mac_address();
    let local_node_id = NodeId::from_mac(local_mac);
    println!("[P2P] Automatic Node ID (MAC): {}", local_node_id.to_mac_str().as_str());

    let mut wifi_list = WifiNetworkList::new();
    wifi_list.add_candidate(
        cstr_bytes_to_str(&device_config.wifi_ssid),
        cstr_bytes_to_str(&device_config.wifi_password),
        0,
    );
    policy_block.apply_to_wifi_list(&mut wifi_list);

    let sock_bufs = SOCKET_BUFS_CELL.init(StationSocketBuffers::new());
    let wifi_adapter =
        Esp32WifiStationAdapter::new(wifi_ctrl, interfaces.station, sock_bufs, wifi_list);

    let domain_str = cstr_bytes_to_str(&device_config.domain_id);
    let channel_str = cstr_bytes_to_str(&device_config.channel_id);

    let mut peer_topic = HString::<128>::new();
    if !domain_str.is_empty() && !channel_str.is_empty() {
        let _ = core::fmt::write(
            &mut peer_topic,
            format_args!("m/{}/c/{}/peers", domain_str, channel_str),
        );
    }

    let mqtt_cfg = MagistralaMqttConfig {
        server_ip: str_to_hstring(&device_config.server_ip),
        port: device_config.port,
        client_id: str_to_hstring(&device_config.client_id),
        client_secret: str_to_hstring(&device_config.client_secret),
        domain_id: str_to_hstring(&device_config.domain_id),
        channel_id: str_to_hstring(&device_config.channel_id),
        telemetry_topic: str_to_hstring(&device_config.telemetry_topic),
        control_topic: str_to_hstring(&device_config.control_topic),
        peer_topic,
    };

    let mqtt_client = MagistralaMqttClient::new(wifi_adapter, mqtt_cfg);
    let telemetry_ctx = TelemetryTaskContext::new(
        mqtt_client,
        &IPC_CELL,
        platform_cfg.telemetry_publish_ms,
    );

    let esp_now_transport = EspNowPeerTransport::new(interfaces.esp_now);
    let p2p_mgr = P2pNodeManager::new(
        local_node_id,
        P2pProtocolMask(policy_block.p2p_protocol_mask),
        policy_block.cooperative_safety_enabled != 0,
    );

    spawner.spawn(
        background_network_and_p2p_task(
            telemetry_ctx,
            esp_now_transport,
            p2p_mgr,
            platform_cfg.p2p_beacon_ms,
            platform_cfg.p2p_peer_timeout_ms,
        )
        .expect("Failed to spawn Background Telemetry & P2P Task"),
    );

    println!("[RUNTIME] Embassy bifurcated tasks active (Safety Priority3 + Background Net/P2P).");

    loop {
        Timer::after_secs(60).await;
    }
}

fn str_to_hstring<const N: usize>(bytes: &[u8]) -> HString<N> {
    let mut s = HString::new();
    let _ = s.push_str(cstr_bytes_to_str(bytes));
    s
}
