//! # Transport-Agnostic Magistrala MQTT Client (MQTT v3.1.1)
//!
//! Operates over any `N: NetworkInterface`. Serializes MQTT CONNECT, PUBLISH,
//! SUBSCRIBE, and PINGREQ packets without heap allocations, supports real-time
//! stability/fault alerts, and carries optional MQTT Peer frames.

use heapless::String;
use super::network_interface::{NetworkError, NetworkInterface};

pub struct MagistralaMqttConfig {
    pub server_ip: String<32>,
    pub port: u16,
    pub client_id: String<64>,
    pub client_secret: String<128>,
    pub domain_id: String<48>,
    pub channel_id: String<48>,
    pub telemetry_topic: String<128>,
    pub control_topic: String<128>,
    pub peer_topic: String<128>,
}

/// Incoming MQTT PUBLISH classification
pub enum MqttIncoming<'a> {
    Control(&'a [u8]),
    Peer(&'a [u8]),
    Other,
}

pub struct MagistralaMqttClient<N: NetworkInterface> {
    transport: N,
    config: MagistralaMqttConfig,
    connected: bool,
    connack_received: bool,
    subscribed: bool,
}

impl<N: NetworkInterface> MagistralaMqttClient<N> {
    pub fn new(transport: N, config: MagistralaMqttConfig) -> Self {
        Self {
            transport,
            config,
            connected: false,
            connack_received: false,
            subscribed: false,
        }
    }

    pub fn transport_mut(&mut self) -> &mut N {
        &mut self.transport
    }

    pub fn config(&self) -> &MagistralaMqttConfig {
        &self.config
    }

    /// Establish transport link, TCP socket, and send MQTT v3.1.1 CONNECT packet
    pub async fn connect(&mut self) -> Result<(), NetworkError> {
        self.connected = false;
        self.connack_received = false;
        self.subscribed = false;

        if !self.transport.is_connected() {
            self.transport.connect_link().await?;
        }
        self.transport
            .tcp_connect(self.config.server_ip.as_str(), self.config.port)
            .await?;

        let mut client_sub = String::<72>::new();
        let _ = client_sub.push_str(self.config.client_id.as_str());
        let _ = client_sub.push_str("_SUB");

        let mut pkt = [0u8; 512];
        let n = encode_mqtt_connect(
            &mut pkt,
            client_sub.as_str(),
            self.config.client_id.as_str(),
            self.config.client_secret.as_str(),
        )
        .ok_or(NetworkError::BufferOverflow)?;

        self.transport.tcp_send(&pkt[..n]).await?;
        self.connected = true;
        Ok(())
    }

    /// Publish SenML telemetry or alert JSON payload to Magistrala telemetry topic
    pub async fn publish_senml(&mut self, payload: &[u8]) -> Result<(), NetworkError> {
        Self::publish_with_transport(
            &mut self.transport,
            &mut self.connected,
            self.config.telemetry_topic.as_str(),
            payload,
        )
        .await
    }

    /// Publish peer-to-peer wireless bridge frame on `peer_topic`
    pub async fn publish_peer_payload(&mut self, payload: &[u8]) -> Result<(), NetworkError> {
        if self.config.peer_topic.is_empty() {
            return Ok(());
        }
        Self::publish_with_transport(
            &mut self.transport,
            &mut self.connected,
            self.config.peer_topic.as_str(),
            payload,
        )
        .await
    }

    pub async fn publish_on_topic(&mut self, topic: &str, payload: &[u8]) -> Result<(), NetworkError> {
        Self::publish_with_transport(&mut self.transport, &mut self.connected, topic, payload).await
    }

    async fn publish_with_transport(
        transport: &mut N,
        connected: &mut bool,
        topic: &str,
        payload: &[u8],
    ) -> Result<(), NetworkError> {
        if !*connected {
            return Err(NetworkError::NotConnected);
        }
        let mut pkt = [0u8; 1024];
        let n = encode_mqtt_publish(&mut pkt, topic, payload)
            .ok_or(NetworkError::BufferOverflow)?;
        if let Err(e) = transport.tcp_send(&pkt[..n]).await {
            *connected = false;
            return Err(e);
        }
        Ok(())
    }

    /// Subscribe to control topic (and peer topic if configured)
    pub async fn subscribe_control(&mut self) -> Result<(), NetworkError> {
        if !self.connected {
            return Err(NetworkError::NotConnected);
        }
        let mut pkt = [0u8; 256];
        if !self.config.control_topic.is_empty() {
            let n = encode_mqtt_subscribe(&mut pkt, 1, self.config.control_topic.as_str())
                .ok_or(NetworkError::BufferOverflow)?;
            self.transport.tcp_send(&pkt[..n]).await?;
        }
        if !self.config.peer_topic.is_empty() {
            let n = encode_mqtt_subscribe(&mut pkt, 2, self.config.peer_topic.as_str())
                .ok_or(NetworkError::BufferOverflow)?;
            self.transport.tcp_send(&pkt[..n]).await?;
        }
        self.subscribed = true;
        Ok(())
    }

    /// Send MQTT PINGREQ keepalive
    pub async fn send_ping(&mut self) -> Result<(), NetworkError> {
        if !self.connected {
            return Err(NetworkError::NotConnected);
        }
        let pingreq = [0xC0u8, 0x00u8];
        if let Err(e) = self.transport.tcp_send(&pingreq).await {
            self.connected = false;
            return Err(e);
        }
        Ok(())
    }

    /// Non-blocking poll for incoming MQTT packets (CONNACK/SUBACK/PINGRESP/PUBLISH)
    pub async fn poll_incoming<'a>(
        &mut self,
        rx_buf: &'a mut [u8],
    ) -> Result<Option<MqttIncoming<'a>>, NetworkError> {
        if !self.connected {
            return Err(NetworkError::NotConnected);
        }
        let n = match self.transport.tcp_receive(rx_buf).await {
            Ok(n) => n,
            Err(e) => {
                self.connected = false;
                return Err(e);
            }
        };
        if n == 0 {
            return Ok(None);
        }

        let pkt_type = rx_buf[0] & 0xF0;
        match pkt_type {
            0x20 if n >= 4 => {
                if rx_buf[3] == 0x00 {
                    self.connack_received = true;
                } else {
                    self.connected = false;
                    return Err(NetworkError::ConnectionRefused);
                }
                Ok(Some(MqttIncoming::Other))
            }
            0x90 | 0xD0 => Ok(Some(MqttIncoming::Other)),
            0x30 => {
                if let Some((topic, payload)) = decode_mqtt_publish(&rx_buf[..n]) {
                    if topic == self.config.control_topic.as_bytes() {
                        return Ok(Some(MqttIncoming::Control(payload)));
                    }
                    if !self.config.peer_topic.is_empty()
                        && topic == self.config.peer_topic.as_bytes()
                    {
                        return Ok(Some(MqttIncoming::Peer(payload)));
                    }
                }
                Ok(Some(MqttIncoming::Other))
            }
            _ => Ok(Some(MqttIncoming::Other)),
        }
    }

    /// Backward-compatible helper returning raw control payload length
    pub async fn poll_command(&mut self, buf: &mut [u8]) -> Result<Option<usize>, NetworkError> {
        let mut raw = [0u8; 512];
        match self.poll_incoming(&mut raw).await? {
            Some(MqttIncoming::Control(payload)) => {
                let n = payload.len().min(buf.len());
                buf[..n].copy_from_slice(&payload[..n]);
                Ok(Some(n))
            }
            _ => Ok(None),
        }
    }

    pub fn is_connected(&self) -> bool {
        self.connected && self.transport.is_connected()
    }

    pub fn is_connack_ready(&self) -> bool {
        self.connected && self.connack_received
    }
}

fn encode_remaining_length(mut len: usize, buf: &mut [u8]) -> usize {
    let mut i = 0;
    loop {
        let mut enc = (len % 128) as u8;
        len /= 128;
        if len > 0 {
            enc |= 0x80;
        }
        buf[i] = enc;
        i += 1;
        if len == 0 || i >= 4 {
            break;
        }
    }
    i
}

pub fn encode_mqtt_connect(
    buf: &mut [u8],
    client_id: &str,
    username: &str,
    password: &str,
) -> Option<usize> {
    let proto_name = b"\x00\x04MQTT";
    let has_password = !password.is_empty();
    let mut flags = 0b1000_0010u8; // username + clean session
    if has_password {
        flags |= 0b0100_0000;
    }
    let keep_alive: u16 = 60;
    let var_hdr = [
        proto_name[0],
        proto_name[1],
        proto_name[2],
        proto_name[3],
        proto_name[4],
        proto_name[5],
        0x04,
        flags,
        (keep_alive >> 8) as u8,
        (keep_alive & 0xFF) as u8,
    ];

    let cid = client_id.as_bytes();
    let usr = username.as_bytes();
    let pwd = password.as_bytes();
    let payload_len = 2 + cid.len() + 2 + usr.len() + if has_password { 2 + pwd.len() } else { 0 };
    let remaining = var_hdr.len() + payload_len;

    let mut enc_len = [0u8; 4];
    let enc_n = encode_remaining_length(remaining, &mut enc_len);
    let total = 1 + enc_n + remaining;
    if buf.len() < total {
        return None;
    }

    let mut pos = 0;
    buf[pos] = 0x10;
    pos += 1;
    buf[pos..pos + enc_n].copy_from_slice(&enc_len[..enc_n]);
    pos += enc_n;
    buf[pos..pos + var_hdr.len()].copy_from_slice(&var_hdr);
    pos += var_hdr.len();

    for slice in [cid, usr] {
        buf[pos] = (slice.len() >> 8) as u8;
        buf[pos + 1] = (slice.len() & 0xFF) as u8;
        pos += 2;
        buf[pos..pos + slice.len()].copy_from_slice(slice);
        pos += slice.len();
    }
    if has_password {
        buf[pos] = (pwd.len() >> 8) as u8;
        buf[pos + 1] = (pwd.len() & 0xFF) as u8;
        pos += 2;
        buf[pos..pos + pwd.len()].copy_from_slice(pwd);
    }

    Some(total)
}

pub fn encode_mqtt_publish(buf: &mut [u8], topic: &str, payload: &[u8]) -> Option<usize> {
    let t = topic.as_bytes();
    let remaining = 2 + t.len() + payload.len();
    let mut enc_len = [0u8; 4];
    let enc_n = encode_remaining_length(remaining, &mut enc_len);
    let total = 1 + enc_n + remaining;
    if buf.len() < total {
        return None;
    }

    let mut pos = 0;
    buf[pos] = 0x30;
    pos += 1;
    buf[pos..pos + enc_n].copy_from_slice(&enc_len[..enc_n]);
    pos += enc_n;
    buf[pos] = (t.len() >> 8) as u8;
    buf[pos + 1] = (t.len() & 0xFF) as u8;
    pos += 2;
    buf[pos..pos + t.len()].copy_from_slice(t);
    pos += t.len();
    buf[pos..pos + payload.len()].copy_from_slice(payload);
    Some(total)
}

pub fn encode_mqtt_subscribe(buf: &mut [u8], packet_id: u16, topic: &str) -> Option<usize> {
    let t = topic.as_bytes();
    let remaining = 2 + 2 + t.len() + 1;
    let mut enc_len = [0u8; 4];
    let enc_n = encode_remaining_length(remaining, &mut enc_len);
    let total = 1 + enc_n + remaining;
    if buf.len() < total {
        return None;
    }

    let mut pos = 0;
    buf[pos] = 0x82;
    pos += 1;
    buf[pos..pos + enc_n].copy_from_slice(&enc_len[..enc_n]);
    pos += enc_n;
    buf[pos] = (packet_id >> 8) as u8;
    buf[pos + 1] = (packet_id & 0xFF) as u8;
    pos += 2;
    buf[pos] = (t.len() >> 8) as u8;
    buf[pos + 1] = (t.len() & 0xFF) as u8;
    pos += 2;
    buf[pos..pos + t.len()].copy_from_slice(t);
    pos += t.len();
    buf[pos] = 0x00;
    Some(total)
}

pub fn decode_mqtt_publish(rx_data: &[u8]) -> Option<(&[u8], &[u8])> {
    if rx_data.is_empty() || (rx_data[0] & 0xF0) != 0x30 {
        return None;
    }
    let mut len: usize = 0;
    let mut mult: usize = 1;
    let mut pos = 1;
    loop {
        if pos >= rx_data.len() {
            return None;
        }
        let b = rx_data[pos];
        len += ((b & 0x7F) as usize) * mult;
        mult *= 128;
        pos += 1;
        if (b & 0x80) == 0 {
            break;
        }
    }
    if rx_data.len() < pos + len || pos + 2 > rx_data.len() {
        return None;
    }
    let topic_len = ((rx_data[pos] as usize) << 8) | (rx_data[pos + 1] as usize);
    pos += 2;
    if pos + topic_len > rx_data.len() || len < 2 + topic_len {
        return None;
    }
    let topic = &rx_data[pos..pos + topic_len];
    pos += topic_len;
    let payload_len = len - 2 - topic_len;
    if pos + payload_len > rx_data.len() {
        return None;
    }
    Some((topic, &rx_data[pos..pos + payload_len]))
}
