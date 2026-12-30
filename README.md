# ESP32-S3 Energy Controller (TuyaOpen Firmware)

Firmware for an ESP32-S3 based **3-channel Smart Energy Strip** (Smart Home
V1.0 board). Each channel has its own **ACS71020** power meter on a shared SPI
bus; channel 1 and 2 are switched by **BTA316B triacs** (via VOM160RT
optotriacs) and channel 3 by an **ADW1205HLW dual-coil latching relay**
(SET/REST pulse drive). The device connects to the **Tuya / Smart Life** mobile
app via **TuyaOpen** for telemetry and remote control of all three outputs.

> This repository previously contained a Rust (`no_std` / Embassy) firmware
> with SoftAP provisioning, Magistrala MQTT and ESP-NOW/Wi-Fi P2P clustering.
> It has been fully replaced by this TuyaOpen C application. The portable C
> drivers in `c_drivers/` and the protection state machine were kept.

---

## 🏗️ Architecture

```
firmware/energy_controller/        TuyaOpen app (copied into TuyaOpen by setup script)
├── CMakeLists.txt                 App build file (src + c_drivers)
├── app_default.config             Board configuration (ESP32-S3)
└── src/
    ├── tuya_main.c                Entry point, Tuya SDK events, Wi-Fi/netmgr
    ├── tuya_config.h              PID / license placeholders (secrets included optionally)
    ├── tuya_config_secrets.h.example
    ├── app_config.h               DP IDs, scales, task stacks & timing
    ├── board_port.c / .h          TKL SPI2 + GPIO mapping for the c_drivers interfaces
    ├── safety_controller.c / .h   High-priority protection state machine + snapshot IPC
    ├── dp_handler.c / .h          Tuya DP map: commands in, telemetry out
    └── reset_netcfg.c / .h        Triple-reset pairing restore

c_drivers/                         Portable C drivers (single source of truth)
├── include/                       bus_interface.h, platform_config.h, sensor_driver*.h,
│                                  actuator_relay_triac.h, fram_mb85rs64.h, ...
└── src/                           ACS71020, STPM33, actuator implementations (FRAM driver
                                   kept for reference, not used on this board)

scripts/
├── setup_tuyaopen.ps1             Clone TuyaOpen + sync app and c_drivers into it
└── build.ps1                      Build / flash / monitor via tos.py
```

### Runtime tasks

| Task | Priority | Period | Responsibility |
|------|----------|--------|----------------|
| `safety` (`safety_controller.c`) | highest (`THREAD_PRIO_0`) | 10 ms | Reads the 3 ACS71020 meters (50 ms cadence), runs per-channel protection, drives the 3 outputs, pushes a mutex-protected snapshot |
| `tuya_app_main` (`tuya_main.c`) | `THREAD_PRIO_1` | event-driven | Tuya SDK: provisioning, MQTT, incoming DP events, OTA |
| `telemetry` (`dp_handler.c`) | `THREAD_PRIO_2` | 100 ms poll / 1 s heartbeat | Reports DPs on switch state change and as a 1 s heartbeat |

- Cloud commands are posted to the safety task through a **TAL queue** (never blocking the safety loop).
- The safety task is the only owner of the shared SPI bus, the three chip-selects and the output GPIOs.
- The latching relay (channel 3) is driven with a non-blocking 50 ms SET/REST pulse.
- Outputs stay open while any meter is unavailable or the grid voltage is not stable.

---

## 🔌 Hardware & Pin Map (ESP32-S3)

| Function | GPIO | Notes |
|----------|------|-------|
| SPI2 MOSI | 35 | shared bus, mode 0, 10 MHz, MSB first |
| SPI2 SCK  | 36 | |
| SPI2 MISO | 37 | |
| CS1 (U8 ACS71020) | 38 | channel 1 meter, software chip-select, active low, idle high |
| CS2 (U9 ACS71020) | 45 | channel 2 meter, software chip-select, active low, idle high |
| CS3 (U10 ACS71020) | 46 | channel 3 meter, software chip-select, active low, idle high |
| Channel 1 TRIAC_1 | 6 | active high, initial LOW = OPEN (via VOM160RT -> BTA316B) |
| Channel 2 TRIAC_2 | 7 | active high, initial LOW = OPEN (via VOM160RT -> BTA316B) |
| Channel 3 RELAY_1_SET | 5 | active high, 50 ms SET pulse closes latching relay ADW1205HLW |
| Channel 3 RELAY_1_REST | 4 | active high, 50 ms REST pulse opens latching relay |
| ZCD | 8 | zero-cross detector input (unused: outputs are on/off only) |

ACS71020 scaling: `full_scale_voltage = 250.0 V`, `full_scale_current = 30.0 A`, gains = 1.0, offsets = 0.0.

Protection defaults (`c_drivers/include/platform_config.h`):
`V_nominal = 220 V`, over-voltage trip `265 V`, under-voltage `175 V`,
outage `< 85 V`, max step fluctuation `12 V`, stability window `3000 ms`,
over-current trip `25 A`.

### Automatic local protection (no extra DPs)

- **Grid voltage**: the reference voltage is the maximum RMS reading across the
  three ACS71020s. Over-voltage (`> 265 V`), under-voltage (`< 175 V`), outage
  (`< 85 V`), excessive step fluctuation or missing meters force **all three
  channels open**. When voltage is back in band and stays stable for the 3 s
  stability window, channels resume following their DP switches automatically.
- **Per-channel over-current**: if a channel current exceeds 25 A (or the
  ACS71020 over-current flag asserts), that channel is tripped open and retried
  automatically after a 5 s cool-down (fault flags cleared before retry).
- Protections are local and automatic; there are no `fault`, `grid_state` or
  `clear_faults` DPs on the product schema.

---

## 📡 Tuya Data Points (DP)

Define these DPs exactly on the Tuya IoT Platform product schema.

The product uses only the standard DPs of the **Smart Energy Strip** product
(PID `ts1cfxgbmlr5yuhj`):

| DP ID | Code / Name | Type | Access | Scale | Meaning |
|-------|-------------|------|--------|-------|---------|
| 1 | `switch_1` | bool | rw | – | Channel 1 triac (GPIO6). Device reports the **actual** output state |
| 2 | `switch_2` | bool | rw | – | Channel 2 triac (GPIO7). Device reports the **actual** output state |
| 3 | `switch_3` | bool | rw | – | Channel 3 latching relay (SET/REST). Device reports the **actual** state |
| 18 | `cur_current` | value | ro | 0 (0–30000) | **Total** RMS current in mA → e.g. `5000` = 5 A |
| 19 | `cur_power` | value | ro | 1 (0–50000) | **Total** active power × 10 → e.g. `1234` = 123.4 W |
| 20 | `cur_voltage` | value | ro | 1 (0–5000) | Grid RMS voltage × 10 → e.g. `2201` = 220.1 V |

Notes:
- Telemetry is **aggregate** across the 3 channels: `cur_current` and
  `cur_power` are sums of the 3 ACS71020 readings; `cur_voltage` is the grid
  reference voltage (max across the sensors).
- Switch DPs report the actual output state, so a channel blocked by protection
  (hold-off, outage, over-current) or missing meter shows as `false`.
- Telemetry is sent immediately when a switch state changes, plus a full
  heartbeat every 1 s.
- No FRAM is present on this board; protection policy uses the compile-time
  defaults in `platform_config.h`.

---

## ☁️ Tuya IoT Platform Setup

You need three values before the device can pair with the cloud (placeholders exist in `tuya_config.h` until then):

1. **PID (`TUYA_PRODUCT_ID`)**
   - Create an account at <https://iot.tuya.com> (or the Tuya developer platform).
   - Create a product (category such as *Circuit Breaker* / custom), choose **Wi-Fi + Bluetooth** (or Wi-Fi) communication, and add the DPs from the table above with the exact IDs, types, access and scales.
   - Copy the Product ID (PID) from *Product → Basic Information*.
2. **OpenSDK License (`TUYA_OPENSDK_UUID`, `TUYA_OPENSDK_AUTHKEY`)**
   - Claim two free TuyaOpen licenses (or purchase) at <https://platform.tuya.com/purchase/index?type=6>.
   - Copy the UUID and AuthKey to be used for this device.
3. **Optional PINCODE (`TUYA_NETCFG_PINCODE`)**
   - Only needed if you want Wi-Fi **AP** provisioning in addition to BLE provisioning. Generated by Tuya PMS alongside the license.

Store them in `firmware/energy_controller/src/tuya_config_secrets.h` (ignored by git):

```powershell
Copy-Item firmware\energy_controller\src\tuya_config_secrets.h.example `
          firmware\energy_controller\src\tuya_config_secrets.h
notepad firmware\energy_controller\src\tuya_config_secrets.h
```

```c
#define TUYA_PRODUCT_ID        "your_pid"
#define TUYA_OPENSDK_UUID      "uuid..."
#define TUYA_OPENSDK_AUTHKEY   "key..."
// #define TUYA_NETCFG_PINCODE   "8_digit_pincode"
```

---

## 🛠️ Build & Flash (Windows PowerShell)

Prerequisites: Git, PowerShell 5.1+, internet access. TuyaOpen's `export.ps1` bootstraps `uv`, Python 3.12 and the toolchain automatically on first run. Use a path **without spaces**; avoid the root of `C:`.

```powershell
# 1. Clone TuyaOpen (with submodules) into third_party\TuyaOpen and sync this app + c_drivers
.\scripts\setup_tuyaopen.ps1

# 2. Build
.\scripts\build.ps1

# 3. Flash + serial monitor (2.4 GHz Wi-Fi only)
.\scripts\build.ps1 -Port COM5 -Flash -Monitor
```

Manual equivalent inside the synced app:

```powershell
. .\third_party\TuyaOpen\export.ps1
cd .\third_party\TuyaOpen\apps\tuya_cloud\energy_controller
tos.py build
tos.py flash -p COM5 -b 921600
tos.py monitor -p COM5 -b 115200
```

> **Migrating from the old Rust firmware:** the partition table/bootloader differ. Erase the whole flash once (`esptool.py --chip esp32s3 erase_flash`, or the TuyaOpen Flash tool's erase option) before flashing this firmware for the first time.

---

## 📱 Pairing / Provisioning

1. Power the board and open the serial monitor (`115200`). Confirm the log shows `[SAFETY] ACS71020 ch1/ch2/ch3 initialized` (or `All 3 ACS71020 Power Metering ICs initialized`) and the Wi-Fi stack starts.
2. Put the device in pairing mode:
   - On first boot (unactivated) it advertises automatically via BLE and/or starts Tuya AP provisioning.
   - To re-pair later: **reset the board 3 times** with each boot within 5 seconds (the `reset_netcfg` counter clears after 5 s uptime); the device then unregisters and advertises again.
3. In the **Tuya / Smart Life** app, add the device (auto-scan for BLE, or choose Wi-Fi AP mode and enter your 2.4 GHz Wi-Fi network). The firmware also prints a `Tuya Bind URL` in the log when direct MQTT is connected.
4. Wi-Fi must be **2.4 GHz**.

---

## 🧪 Local behaviour without cloud credentials

Without real credentials and internet the firmware still builds and runs:
- Board init, 3× ACS71020 probing and the safety state machine start immediately at boot, before any network activity.
- Telemetry reporting simply fails silently until the device is activated; the safety loop is unaffected.
- The device stays in `hold-off` → `normal` based purely on local measurements.

---

## 📁 Removed from the old firmware

- Rust workspace (`Cargo.toml`, `src/`, `build.rs`, `qrcodegen/`, `.cargo/`, `rust-toolchain.toml`), prebuilt `.bin` files and `espflash`.
- SoftAP HTTP provisioning, Magistrala MQTT client and ESP-NOW/Wi-Fi P2P clustering.
- Peer safety override fields (P2P removed).
- FRAM persistence (no FRAM on the Smart Home V1.0 board) and the old single-channel
  DP map (`switch_aux`, `emergency_trip`, `clear_faults`, `power_factor`,
  `grid_state`, `fault` custom DPs) — protection is now automatic and local.
