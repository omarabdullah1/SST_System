# ESP32-S3 Smart Energy Strip — Firmware Repository

This repository contains **two firmware implementations** for the ESP32-S3
3-channel energy strip / Smart Home V1.0 board, kept in separate folders:

| Folder | Firmware | Status | Connectivity |
|--------|----------|--------|--------------|
| [`tuya/`](tuya/README.md) | ESP32-S3 C firmware built on **TuyaOpen** | **Active / current** | Tuya IoT Platform + Smart Life app |
| [`old_firmware/`](old_firmware/README.md) | ESP32 bare-metal Rust (`no_std` + Embassy) | Legacy / reference only | SoftAP provisioning + Magistrala MQTT + ESP-NOW/Wi-Fi P2P |

---

## 📁 `tuya/` — TuyaOpen firmware (current)

The production firmware for the **Smart Home V1.0** 3-channel board.

- 3 channels: channel 1 & 2 are **BTA316B triacs** (via VOM160RT), channel 3 is
  an **ADW1205HLW dual-coil latching relay**.
- 3× **ACS71020** power meters (U8/U9/U10) on a shared SPI2 bus.
- Local automatic protection: grid voltage window / outage / fluctuation,
  per-channel over-current trip with auto-retry; outputs are forced open when
  protection is not satisfied.
- Controlled from the **Smart Life / Tuya** app through standard DPs:
  `switch_1` (DP1), `switch_2` (DP2), `switch_3` (DP3), `cur_current` (DP18),
  `cur_power` (DP19), `cur_voltage` (DP20).

```
tuya/
├── README.md                 Full documentation (architecture, pin map, DPs, setup, build)
├── energy_controller/        TuyaOpen application (CMakeLists.txt, app_default.config, src/)
├── c_drivers/                Portable C drivers (ACS71020, actuators, bus interfaces)
└── scripts/
    ├── setup_tuyaopen.ps1    Clone TuyaOpen into third_party/TuyaOpen and sync app + drivers
    └── build.ps1             Build / flash / monitor via tos.py
```

### Compile & upload (Windows PowerShell, from the repository root)

Prerequisites: Git, PowerShell 5.1+, internet access. TuyaOpen's `export.ps1`
bootstraps `uv`, Python 3.12 and the ESP-IDF toolchain automatically on first run.
Credentials (`TUYA_PRODUCT_ID`, `TUYA_OPENSDK_UUID`, `TUYA_OPENSDK_AUTHKEY`) go in
`tuya/energy_controller/src/tuya_config_secrets.h` (git-ignored; copy from
`.example`). See [`tuya/README.md`](tuya/README.md) for details.

```powershell
# 1. Clone TuyaOpen (once) and sync tuya/ app + drivers into it
.\tuya\scripts\setup_tuyaopen.ps1

# 2. Compile
.\tuya\scripts\build.ps1

# 3. Compile + flash + serial monitor (replace COM15 with your port)
.\tuya\scripts\build.ps1 -Port COM15 -Flash -Monitor
```

Manual equivalent inside the synced app:

```powershell
. .\third_party\TuyaOpen\export.ps1
cd .\third_party\TuyaOpen\apps\tuya_cloud\energy_controller
tos.py build
tos.py flash -p COM15 -b 921600
tos.py monitor -p COM15 -b 115200
```

Output binary: `third_party/TuyaOpen/apps/tuya_cloud/energy_controller/.build/bin/energy_controller_QIO_1.0.0.bin`

---

## 📁 `old_firmware/` — legacy bare-metal Rust firmware (reference)

A `no_std`, zero-allocation bare-metal Rust firmware (Embassy + `esp-hal`)
from the original version of this repo (snapshot of commit `7597c1c`). It
implements **SoftAP HTTP provisioning** (SSID `IOT_DEVICE`), **Magistrala MQTT**
telemetry/commands in SenML format, and **ESP-NOW / Wi-Fi P2P** node clustering.
It targets the older single-board pin map (GPIO2/4/5 relays) and is **not**
compatible with the Tuya DP schema or the Smart Home V1.0 protection logic.
Kept for reference only.

```
old_firmware/
├── README.md                 Original firmware documentation + build/flash commands
├── Cargo.toml / Cargo.lock   Rust workspace (default target xtensa-esp32s3-none-elf)
├── .cargo/config.toml        Target + espflash runner configuration
├── rust-toolchain.toml       "esp" Rust toolchain channel
├── build.rs, src/            Rust application sources (bins, drivers, net, p2p, tasks)
├── c_drivers/                Original C drivers snapshot used by the Rust build
└── qrcodegen/                Vendored QR-code crate for the provisioning page
```

### Compile & upload (from the repository root)

Prerequisites: Rust `esp` toolchain (`rustup toolchain install esp` / see
`old_firmware/rust-toolchain.toml`) and `espflash` (`cargo install espflash`).

```powershell
cd .\old_firmware

# Verify compilation
cargo check --bin bare_metal_iot

# Build release binary
cargo build --release --bin bare_metal_iot

# Flash + monitor (ESP32-S3)
espflash flash --chip esp32s3 --monitor target/xtensa-esp32s3-none-elf/release/bare_metal_iot

# Or use the runner configured in .cargo/config.toml
cargo run --release --bin bare_metal_iot
```

The default build target is `xtensa-esp32s3-none-elf` (`old_firmware/.cargo/config.toml`).
See [`old_firmware/README.md`](old_firmware/README.md) for the full protocol and
provisioning documentation.

---

## ⚠️ Switching between the two firmwares

The two firmwares use **different partition tables and bootloaders**, so erase
the whole flash before switching:

```powershell
esptool --chip esp32s3 --port COM15 erase_flash
```

After erasing, the Tuya firmware must be re-paired in the Smart Life app, and
the old firmware must be re-provisioned over `IOT_DEVICE` SoftAP.

> `third_party/TuyaOpen/` is a local checkout created by
> `tuya/scripts/setup_tuyaopen.ps1` and is ignored by git.
