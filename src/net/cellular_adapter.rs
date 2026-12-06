//! # Cellular (LTE-M / NB-IoT) Network Transport Adapter
//!
//! Implements `NetworkInterface` for AT command / PPP modems (e.g. Quectel BG96, SIM7080G).

use super::network_interface::{NetworkError, NetworkInterface, NetworkMedium, NetworkStatus};

pub struct CellularNetworkAdapter {
    status: NetworkStatus,
    apn: heapless::String<32>,
}

impl CellularNetworkAdapter {
    pub fn new(apn: &str) -> Self {
        let mut a = heapless::String::new();
        let _ = a.push_str(apn);

        Self {
            status: NetworkStatus::Down,
            apn: a,
        }
    }
}

impl NetworkInterface for CellularNetworkAdapter {
    async fn connect_link(&mut self) -> Result<(), NetworkError> {
        self.status = NetworkStatus::Associating;
        // AT+CGDCONT, AT+CGACT PDP Context activation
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
        NetworkMedium::Cellular
    }
}
