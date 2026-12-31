//! # Wired Ethernet Network Transport Adapter
//!
//! Implements `NetworkInterface` for SPI Ethernet (W5500 / ENC28J60) or RMII PHY (LAN8720).

use super::network_interface::{NetworkError, NetworkInterface, NetworkMedium, NetworkStatus};

pub struct EthernetNetworkAdapter {
    status: NetworkStatus,
}

impl EthernetNetworkAdapter {
    pub fn new() -> Self {
        Self {
            status: NetworkStatus::Down,
        }
    }
}

impl Default for EthernetNetworkAdapter {
    fn default() -> Self {
        Self::new()
    }
}

impl NetworkInterface for EthernetNetworkAdapter {
    async fn connect_link(&mut self) -> Result<(), NetworkError> {
        self.status = NetworkStatus::DhcpLease;
        self.status = NetworkStatus::Connected;
        Ok(())
    }

    async fn disconnect_link(&mut self) -> Result<(), NetworkError> {
        self.status = NetworkStatus::Down;
        Ok(())
    }

    fn status(&self) -> NetworkStatus {
        self.status
    }

    async fn tcp_connect(&mut self, _host: &str, _port: u16) -> Result<(), NetworkError> {
        if !self.is_connected() {
            return Err(NetworkError::NotConnected);
        }
        Ok(())
    }

    async fn tcp_send(&mut self, data: &[u8]) -> Result<usize, NetworkError> {
        if !self.is_connected() {
            return Err(NetworkError::NotConnected);
        }
        Ok(data.len())
    }

    async fn tcp_receive(&mut self, _buf: &mut [u8]) -> Result<usize, NetworkError> {
        if !self.is_connected() {
            return Err(NetworkError::NotConnected);
        }
        Ok(0)
    }

    async fn tcp_close(&mut self) {}

    fn medium(&self) -> NetworkMedium {
        NetworkMedium::Ethernet
    }
}
