//! # Isolated Provisioning State Machine
//!
//! Enforces strict separation between device provisioning and operational mode.
//!
//! State flow:
//! `Boot` -> `CheckFram` -> `If unprovisioned` -> `RunStrategy` -> `Validate` ->
//! `CommitToFram` -> `CleanReset` -> `Boot (Provisioned)` -> `OperationalMode`

use crate::state::fram_manager::{
    cstr_bytes_to_str, DeviceConfig, FramStateManager, ProtectionPolicyBlock,
};
use super::strategy::{ProvisioningError, ProvisioningStrategy};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProvisioningState {
    CheckPersistentState,
    ProvisionedReady,
    UnprovisionedRunning,
    ValidationFailure,
    CommittedToStorage,
    RebootRequired,
}

pub struct ProvisioningEngine<'a> {
    state_mgr: &'a mut FramStateManager<'a>,
    current_state: ProvisioningState,
}

impl<'a> ProvisioningEngine<'a> {
    pub fn new(state_mgr: &'a mut FramStateManager<'a>) -> Self {
        Self {
            state_mgr,
            current_state: ProvisioningState::CheckPersistentState,
        }
    }

    /// Check if valid configuration exists in FRAM (returns config + optional protection policy)
    pub fn check_boot_mode(&mut self) -> Result<(DeviceConfig, ProtectionPolicyBlock), ProvisioningState> {
        match self.state_mgr.load_config() {
            Ok(config) => {
                let policy = self.state_mgr.load_policy().unwrap_or_default();
                self.current_state = ProvisioningState::ProvisionedReady;
                Ok((config, policy))
            }
            Err(_) => {
                // If invalid magic, unprovisioned flag, or CRC mismatch -> must provision
                self.current_state = ProvisioningState::UnprovisionedRunning;
                Err(self.current_state)
            }
        }
    }

    /// Run isolated provisioning strategy, validate payload, and commit to FRAM
    pub async fn run_provisioning_sequence<S: ProvisioningStrategy>(
        &mut self,
        strategy: &mut S,
    ) -> Result<(), ProvisioningError> {
        self.current_state = ProvisioningState::UnprovisionedRunning;

        // 1. Execute strategy (e.g. SoftAP HTTP server)
        let (new_config, new_policy) = strategy.execute().await?;

        // 2. Validate configuration sanity
        if !Self::validate_config(&new_config) {
            self.current_state = ProvisioningState::ValidationFailure;
            return Err(ProvisioningError::InvalidPayload);
        }

        // 3. Commit atomically to FRAM with CRC32 (config + protection/P2P policy)
        if self.state_mgr.save_config(new_config).is_err() {
            return Err(ProvisioningError::HardwareFault);
        }
        if self.state_mgr.save_policy(new_policy).is_err() {
            return Err(ProvisioningError::HardwareFault);
        }

        self.current_state = ProvisioningState::CommittedToStorage;
        self.current_state = ProvisioningState::RebootRequired;

        Ok(())
    }

    fn validate_config(config: &DeviceConfig) -> bool {
        let wifi = cstr_bytes_to_str(&config.wifi_ssid);
        let server = cstr_bytes_to_str(&config.server_ip);
        let client = cstr_bytes_to_str(&config.client_id);
        !wifi.is_empty() && !server.is_empty() && !client.is_empty() && config.port > 0
    }

    pub fn state(&self) -> ProvisioningState {
        self.current_state
    }
}
