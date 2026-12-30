# ESP32-S3 Energy Controller (TuyaOpen Firmware)

Firmware for an ESP32-S3 based **Industrial Power Monitor / Energy Controller**.
The device measures grid voltage/current/power with an **ACS71020** over SPI,
drives a main **TRIAC** cut-off output, an emergency/inverter relay and an
auxiliary load relay, persists its protection policy in an **MB85RS64 FRAM**,
and connects to the **Tuya / Smart Life** mobile app via **TuyaOpen** for
telemetry and remote control.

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
└── src/                           ACS71020, STPM33, actuator, FRAM implementations

scripts/
├── setup_tuyaopen.ps1             Clone TuyaOpen + sync app and c_drivers into it
└── build.ps1                      Build / flash / monitor via tos.py
```

### Runtime tasks

| Task | Priority | Period | Responsibility |
|------|----------|--------|----------------|
| `safety` (`safety_controller.c`) | highest (`THREAD_PRIO_0`) | 10 ms | Reads ACS71020, runs the protection state machine, drives all outputs, pushes a mutex-protected snapshot |
| `tuya_app_main` (`tuya_main.c`) | `THREAD_PRIO_1` | event-driven | Tuya SDK: provisioning, MQTT, incoming DP events, OTA |
| `telemetry` (`dp_handler.c`) | `THREAD_PRIO_2` | 100 ms poll / 1 s heartbeat | Reports DPs on discrete state change and as a 1 s heartbeat |

- Cloud commands are posted to the safety task through a **TAL queue** (never blocking the safety loop).
- The safety task is the only owner of the SPI meter, FRAM and output GPIOs.
- Sensor read failure (or missing ACS71020) latches `FaultTrip` (fail-safe).

---

## 🔌 Hardware & Pin Map (ESP32-S3)

| Function | GPIO | Notes |
|----------|------|-------|
| SPI2 SCK  | 14 | shared bus, mode 0, 10 MHz, MSB first |
| SPI2 MOSI | 13 | |
| SPI2 MISO | 12 | |
| CS FRAM (MB85RS64) | 15 | software chip-select, active low, idle high |
| CS Meter (ACS71020) | 16 | software chip-select, active low, idle high |
| Main output (TRIAC) | 2 | active high, initial LOW = OPEN (safety cut-off) |
| Emergency / inverter relay | 4 | active high, initial LOW = OPEN; CLOSED during `Outage` only |
| Auxiliary load relay | 5 | active high, initial LOW = OPEN; user-controlled via DP102 (only in `Normal`) |

ACS71020 scaling: `full_scale_voltage = 250.0 V`, `full_scale_current = 30.0 A`, gains = 1.0, offsets = 0.0.

Protection defaults (`c_drivers/include/platform_config.h`):
`V_nominal = 220 V`, over-voltage trip `265 V`, under-voltage `175 V`,
outage `< 85 V`, max step fluctuation `12 V`, stability window `3000 ms`,
over-current trip `25 A`.

### Safety state machine (ports the old Rust `SafetyTask`)

States exposed as DP106 `grid_state`:

| Value | State | Behaviour |
|-------|-------|-----------|
| 0 | `hold-off` | Grid present but undervoltage/fluctuating: main open, aux open, accumulates the 3 s stability window |
| 1 | `normal` | Grid stable: main follows DP1 `switch`, aux follows DP102 `switch_aux`, emergency relay open |
| 2 | `outage` | V < 85 V: main open, emergency relay (GPIO4) closed, aux open |
| 3 | `fault` | Over-current / over-voltage / sensor failure / emergency trip: main tripped open, latched until `clear_faults` |

`clear_faults` clears the ACS71020 fault registers and returns a tripped device to `hold-off` (requires a fresh 3 s stable window before main can close).

---

## 📡 Tuya Data Points (DP)

Define these DPs exactly on the Tuya IoT Platform product schema.

| DP ID | Code / Name | Type | Access | Scale | Meaning |
|-------|-------------|------|--------|-------|---------|
| 1 | `switch` | bool | rw | – | Main output request (triac). Device reports the **actual** relay state |
| 18 | `cur_voltage` | value | ro | 1 (0–5000) | RMS voltage × 10 → e.g. `2201` = 220.1 V |
| 19 | `cur_power` | value | ro | 1 (0–100000) | Active power × 10 → e.g. `1234` = 123.4 W |
| 20 | `cur_current` | value | ro | 0 (0–100000) | RMS current in mA → e.g. `5000` = 5 A |
| 102 | `switch_aux` | bool | rw | – | Auxiliary load relay (GPIO5); only closes while state is `normal` |
| 103 | `emergency_trip` | bool | rw | – | Momentary: sending `true` trips the output; device echoes `false` |
| 104 | `clear_faults` | bool | rw | – | Momentary: sending `true` clears faults; device echoes `false` |
| 105 | `power_factor` | value | ro | 3 (0–1000) | \|PF\| × 1000 → `950` = 0.950 |
| 106 | `grid_state` | enum | ro | – | 0 hold-off, 1 normal, 2 outage, 3 fault |
| 107 | `fault` | bitmap | ro | – | bit0 over-current, bit1 over-voltage, bit2 under-voltage/outage, bit3 hold-off |

Notes:
- Standard DPs (bool/value/enum) show on the device card in the Tuya/Smart Life app automatically. The custom bitmap `fault` (and custom IDs generally) can be inspected in the app's **DP debug / device debug** screen; a dedicated MiniApp panel is out of scope.
- Telemetry is sent immediately when the discrete DPs (`switch`, `switch_aux`, `grid_state`, `fault`) change, plus a full heartbeat every 1 s.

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

1. Power the board and open the serial monitor (`115200`). Confirm the log shows `[SAFETY] ACS71020 ... initialized` and the Wi-Fi stack starts.
2. Put the device in pairing mode:
   - On first boot (unactivated) it advertises automatically via BLE and/or starts Tuya AP provisioning.
   - To re-pair later: **reset the board 3 times** with each boot within 5 seconds (the `reset_netcfg` counter clears after 5 s uptime); the device then unregisters and advertises again.
3. In the **Tuya / Smart Life** app, add the device (auto-scan for BLE, or choose Wi-Fi AP mode and enter your 2.4 GHz Wi-Fi network). The firmware also prints a `Tuya Bind URL` in the log when direct MQTT is connected.
4. Wi-Fi must be **2.4 GHz**.

---

## 🧪 Local behaviour without cloud credentials

Without real credentials and internet the firmware still builds and runs:
- Board init, FRAM load, ACS71020 probing and the safety state machine start immediately at boot, before any network activity.
- Telemetry reporting simply fails silently until the device is activated; the safety loop is unaffected.
- The device stays in `hold-off` → `normal` based purely on local measurements.

---

## 📁 Removed from the old firmware

- Rust workspace (`Cargo.toml`, `src/`, `build.rs`, `qrcodegen/`, `.cargo/`, `rust-toolchain.toml`), prebuilt `.bin` files and `espflash`.
- SoftAP HTTP provisioning, Magistrala MQTT client and ESP-NOW/Wi-Fi P2P clustering.
- Peer safety override fields (P2P removed); the local safety state machine is otherwise identical.
