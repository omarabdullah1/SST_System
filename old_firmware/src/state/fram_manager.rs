//! # Centralized Zero-Wear State Manager (MB85RS64 FRAM)
//!
//! Provides atomic, CRC32-validated persistence for device configuration,
//! calibration constants, and real-time operational states across power cycles.

use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
use esp_storage::FlashStorage;
use crate::drivers::fram::FramDriver;
use crate::platform_config::{P2pProtocolMask, VoltageProtectionPolicy, WifiNetworkList};

pub const FLASH_FALLBACK_BASE_OFFSET: u32 = 0x3F_0000;
pub const FLASH_FALLBACK_SECTOR_SIZE: usize = 4096;

pub const CONFIG_MAGIC: u32 = 0x4652414D;  // "FRAM"
pub const CALIB_MAGIC: u32  = 0x43414C49;  // "CALI"
pub const STATE_MAGIC: u32  = 0x53544154;  // "STAT"
pub const POLICY_MAGIC: u32 = 0x504F4C59;  // "POLY"

pub const CONFIG_SECTOR_ADDR: u16 = 0x0000;
pub const CALIB_SECTOR_ADDR: u16  = 0x0400;
pub const STATE_SECTOR_ADDR: u16  = 0x0800;
pub const POLICY_SECTOR_ADDR: u16 = 0x0C00;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FramStateError {
    DriverError(i32),
    InvalidMagic,
    CrcMismatch,
    BufferTooSmall,
    Unprovisioned,
}

/// Standard IEEE 802.3 CRC-32 (Polynomial 0xEDB88320)
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Persistent Device Configuration Block (Sector 0)
#[repr(C)]
#[derive(Clone)]
pub struct DeviceConfig {
    pub magic: u32,
    pub version: u16,
    pub is_provisioned: u8,
    pub _reserved: u8,
    pub wifi_ssid: [u8; 32],
    pub wifi_password: [u8; 64],
    pub server_ip: [u8; 32],
    pub port: u16,
    pub domain_id: [u8; 48],
    pub client_id: [u8; 64],
    pub client_secret: [u8; 128],
    pub channel_id: [u8; 48],
    pub telemetry_topic: [u8; 128],
    pub control_topic: [u8; 128],
    pub crc32: u32,
}

impl Default for DeviceConfig {
    fn default() -> Self {
        Self {
            magic: 0,
            version: 0,
            is_provisioned: 0,
            _reserved: 0,
            wifi_ssid: [0u8; 32],
            wifi_password: [0u8; 64],
            server_ip: [0u8; 32],
            port: 0,
            domain_id: [0u8; 48],
            client_id: [0u8; 64],
            client_secret: [0u8; 128],
            channel_id: [0u8; 48],
            telemetry_topic: [0u8; 128],
            control_topic: [0u8; 128],
            crc32: 0,
        }
    }
}

/// Calibration Coefficients Block (Sector 1)
#[repr(C)]
#[derive(Clone, Copy)]
pub struct CalibrationBlock {
    pub magic: u32,
    pub v_gain: f32,
    pub v_offset: f32,
    pub i_gain: f32,
    pub i_offset: f32,
    pub phase_correction: f32,
    pub crc32: u32,
}

impl Default for CalibrationBlock {
    fn default() -> Self {
        Self {
            magic: CALIB_MAGIC,
            v_gain: 1.0,
            v_offset: 0.0,
            i_gain: 1.0,
            i_offset: 0.0,
            phase_correction: 0.0,
            crc32: 0,
        }
    }
}

/// Runtime Operating Ledger (Sector 2)
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct RuntimeStateBlock {
    pub magic: u32,
    pub boot_count: u32,
    pub total_energy_kwh: f64,
    pub total_reactive_kvarh: f64,
    pub fault_count: u32,
    pub last_fault_code: u32,
    pub relay_state_mask: u8,
    pub _reserved: [u8; 3],
    pub crc32: u32,
}

/// Backup Wi-Fi SSID slot persisted in FRAM for RSSI-based AP failover
#[repr(C)]
#[derive(Clone, Copy)]
pub struct BackupWifiSlot {
    pub ssid: [u8; 32],
    pub password: [u8; 64],
    pub priority: u8,
    pub active: u8,
    pub _pad: [u8; 2],
}

impl Default for BackupWifiSlot {
    fn default() -> Self {
        Self {
            ssid: [0u8; 32],
            password: [0u8; 64],
            priority: 0,
            active: 0,
            _pad: [0u8; 2],
        }
    }
}

/// Configurable Protection Policy, Backup Wi-Fi List, and Wireless P2P Settings (Sector 3)
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ProtectionPolicyBlock {
    pub magic: u32,
    pub v_nominal_rms: f32,
    pub max_voltage_rms: f32,
    pub min_stable_voltage_rms: f32,
    pub outage_voltage_rms: f32,
    pub max_fluctuation_dv: f32,
    pub stability_window_ms: u32,
    pub max_current_rms: f32,
    pub p2p_protocol_mask: u8,
    pub cooperative_safety_enabled: u8,
    pub _reserved: [u8; 2],
    pub backup_ssids: [BackupWifiSlot; 3],
    pub crc32: u32,
}

impl Default for ProtectionPolicyBlock {
    fn default() -> Self {
        let def = VoltageProtectionPolicy::default();
        Self {
            magic: POLICY_MAGIC,
            v_nominal_rms: def.v_nominal_rms,
            max_voltage_rms: def.max_voltage_rms,
            min_stable_voltage_rms: def.min_stable_voltage_rms,
            outage_voltage_rms: def.outage_voltage_rms,
            max_fluctuation_dv: def.max_fluctuation_dv,
            stability_window_ms: def.stability_window_ms,
            max_current_rms: def.max_current_rms,
            p2p_protocol_mask: P2pProtocolMask::default_wireless().0,
            cooperative_safety_enabled: 1,
            _reserved: [0u8; 2],
            backup_ssids: [BackupWifiSlot::default(); 3],
            crc32: 0,
        }
    }
}

impl ProtectionPolicyBlock {
    pub fn to_voltage_policy(&self) -> VoltageProtectionPolicy {
        VoltageProtectionPolicy {
            v_nominal_rms: self.v_nominal_rms,
            max_voltage_rms: self.max_voltage_rms,
            min_stable_voltage_rms: self.min_stable_voltage_rms,
            outage_voltage_rms: self.outage_voltage_rms,
            max_fluctuation_dv: self.max_fluctuation_dv,
            stability_window_ms: self.stability_window_ms,
            max_current_rms: self.max_current_rms,
        }
    }

    pub fn apply_to_wifi_list(&self, list: &mut WifiNetworkList) {
        for slot in &self.backup_ssids {
            if slot.active != 0 {
                let ssid = cstr_bytes_to_str(&slot.ssid);
                let pwd = cstr_bytes_to_str(&slot.password);
                let _ = list.add_candidate(ssid, pwd, slot.priority);
            }
        }
    }
}

/// Extract UTF-8 string slice up to first NUL byte from fixed FRAM byte array
pub fn cstr_bytes_to_str(bytes: &[u8]) -> &str {
    let len = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    core::str::from_utf8(&bytes[..len]).unwrap_or("")
}

/// Copy a string into a fixed-size NUL-terminated buffer
pub fn str_to_cstr_bytes(src: &str, dst: &mut [u8]) {
    dst.fill(0);
    let bytes = src.as_bytes();
    let n = bytes.len().min(dst.len().saturating_sub(1));
    dst[..n].copy_from_slice(&bytes[..n]);
}

pub enum NvStorageBackend<'a> {
    Fram(&'a mut FramDriver),
    Flash(FlashStorage<'a>),
}

impl<'a> NvStorageBackend<'a> {
    pub fn read(&mut self, addr: u16, buf: &mut [u8]) -> Result<(), FramStateError> {
        match self {
            Self::Fram(fram) => fram.read(addr, buf).map_err(FramStateError::DriverError),
            Self::Flash(flash) => flash
                .read(FLASH_FALLBACK_BASE_OFFSET + addr as u32, buf)
                .map_err(|_| FramStateError::DriverError(-6)),
        }
    }

    pub fn write(&mut self, addr: u16, data: &[u8]) -> Result<(), FramStateError> {
        match self {
            Self::Fram(fram) => fram.write(addr, data).map_err(FramStateError::DriverError),
            Self::Flash(flash) => {
                let start = addr as usize;
                let end = start + data.len();
                if end > FLASH_FALLBACK_SECTOR_SIZE {
                    return Err(FramStateError::BufferTooSmall);
                }
                let mut page = [0xFFu8; FLASH_FALLBACK_SECTOR_SIZE];
                flash
                    .read(FLASH_FALLBACK_BASE_OFFSET, &mut page)
                    .map_err(|_| FramStateError::DriverError(-6))?;
                page[start..end].copy_from_slice(data);
                flash
                    .erase(
                        FLASH_FALLBACK_BASE_OFFSET,
                        FLASH_FALLBACK_BASE_OFFSET + FLASH_FALLBACK_SECTOR_SIZE as u32,
                    )
                    .map_err(|_| FramStateError::DriverError(-6))?;
                flash
                    .write(FLASH_FALLBACK_BASE_OFFSET, &page)
                    .map_err(|_| FramStateError::DriverError(-6))
            }
        }
    }
}

pub struct FramStateManager<'a> {
    store: NvStorageBackend<'a>,
}

impl<'a> FramStateManager<'a> {
    pub fn new(fram: &'a mut FramDriver) -> Self {
        Self {
            store: NvStorageBackend::Fram(fram),
        }
    }

    pub fn new_flash_fallback(flash: FlashStorage<'a>) -> Self {
        Self {
            store: NvStorageBackend::Flash(flash),
        }
    }

    /// Read and validate configuration block
    pub fn load_config(&mut self) -> Result<DeviceConfig, FramStateError> {
        let size = core::mem::size_of::<DeviceConfig>();
        let mut buf = [0u8; 1024];
        if size > buf.len() {
            return Err(FramStateError::BufferTooSmall);
        }

        self.store.read(CONFIG_SECTOR_ADDR, &mut buf[..size])?;

        let config: DeviceConfig = unsafe { core::ptr::read_unaligned(buf.as_ptr() as *const _) };

        if config.magic != CONFIG_MAGIC {
            return Err(FramStateError::InvalidMagic);
        }

        // Verify CRC32 over all bytes except the trailing crc32 field
        let data_len = size - 4;
        let expected_crc = crc32(&buf[..data_len]);
        if config.crc32 != expected_crc {
            return Err(FramStateError::CrcMismatch);
        }

        if config.is_provisioned == 0 {
            return Err(FramStateError::Unprovisioned);
        }

        Ok(config)
    }

    /// Commit configuration block with updated CRC32
    pub fn save_config(&mut self, mut config: DeviceConfig) -> Result<(), FramStateError> {
        config.magic = CONFIG_MAGIC;
        config.is_provisioned = 1;

        let size = core::mem::size_of::<DeviceConfig>();
        let mut buf = [0u8; 1024];
        if size > buf.len() {
            return Err(FramStateError::BufferTooSmall);
        }

        unsafe {
            core::ptr::copy_nonoverlapping(
                &config as *const DeviceConfig as *const u8,
                buf.as_mut_ptr(),
                size - 4,
            );
        }

        let computed_crc = crc32(&buf[..size - 4]);
        config.crc32 = computed_crc;

        unsafe {
            core::ptr::copy_nonoverlapping(
                &config as *const DeviceConfig as *const u8,
                buf.as_mut_ptr(),
                size,
            );
        }

        self.store.write(CONFIG_SECTOR_ADDR, &buf[..size])?;

        Ok(())
    }

    /// Increment boot counter and load runtime state
    pub fn update_boot_cycle(&mut self) -> Result<RuntimeStateBlock, FramStateError> {
        let size = core::mem::size_of::<RuntimeStateBlock>();
        let mut buf = [0u8; 128];

        let _ = self.store.read(STATE_SECTOR_ADDR, &mut buf[..size]);
        let mut state: RuntimeStateBlock = unsafe { core::ptr::read_unaligned(buf.as_ptr() as *const _) };

        if state.magic != STATE_MAGIC || state.crc32 != crc32(&buf[..size - 4]) {
            // First boot or recovered state
            state = RuntimeStateBlock {
                magic: STATE_MAGIC,
                boot_count: 1,
                ..Default::default()
            };
        } else {
            state.boot_count = state.boot_count.wrapping_add(1);
        }

        // Commit updated state with CRC
        unsafe {
            core::ptr::copy_nonoverlapping(
                &state as *const RuntimeStateBlock as *const u8,
                buf.as_mut_ptr(),
                size - 4,
            );
        }
        state.crc32 = crc32(&buf[..size - 4]);

        unsafe {
            core::ptr::copy_nonoverlapping(
                &state as *const RuntimeStateBlock as *const u8,
                buf.as_mut_ptr(),
                size,
            );
        }

        self.store.write(STATE_SECTOR_ADDR, &buf[..size])?;

        Ok(state)
    }

    /// Persist runtime state flags immediately (zero-wear FRAM write for power-down safety)
    pub fn save_runtime_state(&mut self, mut state: RuntimeStateBlock) -> Result<(), FramStateError> {
        state.magic = STATE_MAGIC;
        let size = core::mem::size_of::<RuntimeStateBlock>();
        let mut buf = [0u8; 128];
        if size > buf.len() {
            return Err(FramStateError::BufferTooSmall);
        }

        unsafe {
            core::ptr::copy_nonoverlapping(
                &state as *const RuntimeStateBlock as *const u8,
                buf.as_mut_ptr(),
                size - 4,
            );
        }
        state.crc32 = crc32(&buf[..size - 4]);
        unsafe {
            core::ptr::copy_nonoverlapping(
                &state as *const RuntimeStateBlock as *const u8,
                buf.as_mut_ptr(),
                size,
            );
        }

        self.store.write(STATE_SECTOR_ADDR, &buf[..size])
    }

    /// Load runtime-configurable protection policy and backup Wi-Fi list
    pub fn load_policy(&mut self) -> Result<ProtectionPolicyBlock, FramStateError> {
        let size = core::mem::size_of::<ProtectionPolicyBlock>();
        let mut buf = [0u8; 512];
        if size > buf.len() {
            return Err(FramStateError::BufferTooSmall);
        }

        self.store.read(POLICY_SECTOR_ADDR, &mut buf[..size])?;

        let policy: ProtectionPolicyBlock =
            unsafe { core::ptr::read_unaligned(buf.as_ptr() as *const _) };
        if policy.magic != POLICY_MAGIC {
            return Err(FramStateError::InvalidMagic);
        }
        if policy.crc32 != crc32(&buf[..size - 4]) {
            return Err(FramStateError::CrcMismatch);
        }
        Ok(policy)
    }

    /// Persist protection policy, backup SSIDs, and P2P settings with CRC32
    pub fn save_policy(&mut self, mut policy: ProtectionPolicyBlock) -> Result<(), FramStateError> {
        policy.magic = POLICY_MAGIC;
        let size = core::mem::size_of::<ProtectionPolicyBlock>();
        let mut buf = [0u8; 512];
        if size > buf.len() {
            return Err(FramStateError::BufferTooSmall);
        }

        unsafe {
            core::ptr::copy_nonoverlapping(
                &policy as *const ProtectionPolicyBlock as *const u8,
                buf.as_mut_ptr(),
                size - 4,
            );
        }
        policy.crc32 = crc32(&buf[..size - 4]);
        unsafe {
            core::ptr::copy_nonoverlapping(
                &policy as *const ProtectionPolicyBlock as *const u8,
                buf.as_mut_ptr(),
                size,
            );
        }

        self.store.write(POLICY_SECTOR_ADDR, &buf[..size])
    }
}
