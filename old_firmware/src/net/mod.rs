//! # Protocol-Agnostic Networking Subsystem

pub mod network_interface;
pub mod wifi_adapter;
pub mod cellular_adapter;
pub mod ethernet_adapter;
pub mod mqtt_client;

pub use network_interface::{NetworkError, NetworkInterface, NetworkMedium, NetworkStatus};
pub use wifi_adapter::WifiNetworkAdapter;
pub use cellular_adapter::CellularNetworkAdapter;
pub use ethernet_adapter::EthernetNetworkAdapter;
pub use mqtt_client::{MagistralaMqttClient, MagistralaMqttConfig};
