# Industrial Power Monitor (ESP32 Bare-Metal IoT Firmware)

> **Legacy / reference only.** This is the original bare-metal Rust firmware
> (snapshot of commit `7597c1c`), kept in `old_firmware/` for reference. The
> active firmware for the Smart Home V1.0 board is the TuyaOpen app in
> [`../tuya/`](../tuya/README.md). This Rust firmware uses the old pin map
> (GPIO2/4/5 relays), SoftAP provisioning and Magistrala MQTT — it is **not**
> compatible with the Tuya DP schema or the new board's protection logic.

A production-ready, zero-allocation (`no_std`), bare-metal Rust firmware for an ESP32-based **Industrial Power Monitor** device. 

The firmware implements a two-stage operational lifecycle: **SoftAP Provisioning (Stage 1)** and **Station Mode & MQTT Loop (Stage 2)**, integrating with an MQTT broker using the SenML format for telemetry and control.

---

## 🚀 Key Features
- **Zero-Allocation Rust (`no_std`):** Runs directly on bare metal using `esp-hal` and `esp-radio`, optimized for maximum memory efficiency and reliability.
- **Robust TCP/IP Stack:** Leverages `smoltcp` for manual socket management and TCP connection lifecycle handling.
- **Dynamic SoftAP Provisioning:** Generates an on-board SVG QR code of the MAC address and hosts a local HTTP server to receive Wi-Fi and MQTT credentials.
- **Persistent Storage:** Saves encrypted/serialized credentials to ESP32 Flash memory (`0x3F_0000`) with magic header validation.
- **MQTT Telemetry (SenML):** Periodically publishes raw JSON arrays of sensor data (relays, temperature, and current) conforming to the SenML standard.
- **Flexible MQTT Command Parser:** Subscribes to command messages, supporting both numeric (`v`) and string (`vs` like `"ON"`/`"OFF"`) inputs.

---

## 🛠️ Architecture & Lifecycle

The device operates in two distinct stages:

```mermaid
graph TD
    A[Bootloader] --> B{Flash Credentials?}
    B -- No --> C[Stage 1: SoftAP Provisioning]
    B -- Yes --> D[Stage 2: Station Mode & MQTT]
    C -->|POST /provision_config| E[Save to Flash]
    E -->|Software Reset| A
    D -->|TCP Port 1883| F[MQTT Broker Connection]
    F -->|Subscribe| G[Control Topic]
    F -->|Publish| H[Telemetry Topic]
```

### Stage 1: SoftAP Provisioning Mode
If no credentials are saved in the flash memory, the device enters provisioning mode:
1. Spins up a Wi-Fi Access Point (SSID: `IOT_DEVICE`, open security).
2. Runs an HTTP Server on `192.168.4.1:80`.
3. Serving a `GET /` request displays an HTML page containing the device MAC address and an SVG QR code containing the MAC.
4. Accepts a `POST /provision_config` request containing the provisioning payload:
   ```json
   {
     "wifi_ssid": "Your_SSID",
     "wifi_password": "Your_Password",
     "domain_id": "YOUR_TENANT_ID_UUID",
     "server_ip": "196.221.205.100",
     "client_id": "YOUR_DEVICE_ID_UUID",
     "client_secret": "YOUR_DEVICE_KEY_SHARED_SECRET",
     "channel_id": "YOUR_CHANNEL_ID_UUID",
     "telemetry_topic": "m/{TENANT_ID}/c/{CHANNEL_ID}/telemetry",
     "control_topic": "m/{TENANT_ID}/c/{CHANNEL_ID}/control"
   }
   ```
5. Writes the configuration into Flash storage at offset `0x3F_0000` with the magic header `0xCAFE_B0B2` and triggers a software reset.

### Stage 2: Station Mode & MQTT Operation
Once configured, the device boots directly into Station mode:
1. Connects to the provisioned Wi-Fi network.
2. Connects to the MQTT Broker via plain TCP (`server_ip:1883`).
3. Authenticates with:
   - **Client ID:** `{DEVICE_ID}_SUB`
   - **Username:** `DEVICE_ID` (maps to `client_id`)
   - **Password:** `DEVICE_KEY` (maps to `client_secret`)
4. Enters a non-blocking MQTT loop to publish telemetry and process control commands.

---

## 📡 MQTT Interface Details

### 1. Topics
* **Publish Telemetry:** `m/{TENANT_ID}/c/{CHANNEL_ID}/telemetry`
* **Subscribe Commands:** `m/{TENANT_ID}/c/{CHANNEL_ID}/control`

### 2. Telemetry Payload Format (PUBLISH)
The firmware publishes raw SenML JSON arrays containing dummy relay levels, temperature, and current readings:
```json
[
  {"n": "relay1", "v": 1.0},
  {"n": "relay2", "v": 0.0},
  {"n": "relay3", "v": 0.0},
  {"n": "temp1", "v": 24.50},
  {"n": "current1", "v": 1.20}
]
```

### 3. Command Payload Format (SUBSCRIBE)
The command handler listens to the `/control` topic. The parser supports both numeric (`v`) and string (`vs`) formats:

* **Numeric command (Brief/Standard compatible):**
  ```json
  [ { "n": "relay1", "v": 1.0 } ]
  ```
* **String command (Brief compatible):**
  ```json
  [ { "n": "cmd", "vs": "ON" } ]
  ```
  *(String options like `"ON"`, `"1"`, or `"true"` will set the relay high; any other values turn it off)*

#### Hardware Pin Mapping:
- **`cmd`** or **`relay1`** maps to **GPIO 2** (On-board LED / Relay 1)
- **`relay2`** maps to **GPIO 4** (Relay 2)
- **`relay3`** maps to **GPIO 5** (Relay 3)

---

## 🛠️ Build and Flashing Instructions

All commands below are run from inside the `old_firmware/` folder. The default
Cargo target is `xtensa-esp32s3-none-elf` (see `.cargo/config.toml`), and
`rust-toolchain.toml` pins the `esp` Rust toolchain channel.

### Prerequisites
1. Install the ESP Rust toolchain (the `esp` channel pinned in `rust-toolchain.toml`):
   ```bash
   rustup toolchain install esp
   ```
2. Install the ESP32 flashing tool `espflash`:
   ```bash
   cargo install espflash
   ```

### Compile
Verify compilation in the local workspace:
```bash
cd old_firmware
cargo check --bin bare_metal_iot
```

Build the release binary:
```bash
cargo build --release --bin bare_metal_iot
```

### Flash to ESP32-S3
Connect the board over USB, then flash and open the serial monitor:
```bash
espflash flash --chip esp32s3 --monitor target/xtensa-esp32s3-none-elf/release/bare_metal_iot
```

Or use the runner configured in `.cargo/config.toml` (`espflash.exe` must be on
`PATH` or in this folder):
```bash
cargo run --release --bin bare_metal_iot
```

> **Switching from the Tuya firmware (`../tuya/`):** the partition tables and
> bootloaders differ. Erase the whole flash once before flashing:
> `esptool --chip esp32s3 --port COMx erase_flash`.
