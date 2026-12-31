//! # Protocol-Agnostic Network Abstraction Layer
//!
//! Decouples the application logic and MQTT client from the underlying physical
//! transport layer (Wi-Fi, Ethernet, Cellular modem).

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NetworkMedium {
    WiFi,
    Ethernet,
    Cellular,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NetworkStatus {
    Down,
    Associating,
    DhcpLease,
    Connected,
    LinkLost,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NetworkError {
    NotConnected,
    Timeout,
    DnsLookupFailed,
    ConnectionRefused,
    ConnectionReset,
    BufferOverflow,
    HardwareFault,
}

/// Abstract Network Interface Contract
///
/// Any networking hardware (ESP32 Wi-Fi, W5500 SPI Ethernet, Quectel Cellular AT)
/// implements this trait. Switching transports requires ONLY substituting this trait implementation
/// via dependency injection.
pub trait NetworkInterface {
    /// Establish underlying network link (e.g. Wi-Fi assoc + DHCP, or Cellular PDP context)
    fn connect_link(&mut self) -> impl core::future::Future<Output = Result<(), NetworkError>>;

    /// Disconnect network link cleanly
    fn disconnect_link(&mut self) -> impl core::future::Future<Output = Result<(), NetworkError>>;

    /// Query current link state
    fn status(&self) -> NetworkStatus;

    /// Is IP communication ready
    fn is_connected(&self) -> bool {
        self.status() == NetworkStatus::Connected
    }

    /// Open TCP connection to target endpoint
    fn tcp_connect(&mut self, host: &str, port: u16) -> impl core::future::Future<Output = Result<(), NetworkError>>;

    /// Send bytes over established TCP connection
    fn tcp_send(&mut self, data: &[u8]) -> impl core::future::Future<Output = Result<usize, NetworkError>>;

    /// Receive bytes into buffer (non-blocking async read)
    fn tcp_receive(&mut self, buf: &mut [u8]) -> impl core::future::Future<Output = Result<usize, NetworkError>>;

    /// Close current TCP connection
    fn tcp_close(&mut self) -> impl core::future::Future<Output = ()>;

    /// Report physical transport medium
    fn medium(&self) -> NetworkMedium;
}
