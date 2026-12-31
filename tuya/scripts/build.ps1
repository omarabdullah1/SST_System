<#
.SYNOPSIS
    Build (and optionally flash/monitor) the energy_controller TuyaOpen app.

.DESCRIPTION
    Requires tuya\scripts\setup_tuyaopen.ps1 to have been run at least once.
    Dot-sources TuyaOpen's export.ps1 (which bootstraps uv, Python 3.12 and
    the toolchain on first run) and runs `tos.py build` from the synced app
    directory.

.PARAMETER TuyaOpenDir
    TuyaOpen checkout path (default: <repo>/third_party/TuyaOpen).

.PARAMETER Port
    Serial port for -Flash, e.g. COM5.

.PARAMETER Baud
    Flash baud rate (default 921600).

.PARAMETER Flash
    Flash the built firmware to the board (requires -Port).

.PARAMETER Monitor
    Open the 115200 serial monitor after building/flashing.

.EXAMPLE
    .\tuya\scripts\build.ps1
    .\tuya\scripts\build.ps1 -Flash -Port COM5 -Monitor
#>
[CmdletBinding()]
param(
    [string]$TuyaOpenDir = "",
    [string]$Port = "",
    [int]$Baud = 921600,
    [switch]$Flash,
    [switch]$Monitor
)

$ErrorActionPreference = "Stop"

$TuyaDir  = Split-Path -Parent $PSScriptRoot
$RepoRoot = Split-Path -Parent $TuyaDir
if (-not $TuyaOpenDir) {
    $TuyaOpenDir = Join-Path $RepoRoot "third_party\TuyaOpen"
}

$AppDir  = Join-Path $TuyaOpenDir "apps\tuya_cloud\energy_controller"
$TosPy   = Join-Path $TuyaOpenDir "tos.py"
$Export  = Join-Path $TuyaOpenDir "export.ps1"

if (-not (Test-Path $TosPy)) {
    throw "TuyaOpen not found at $TuyaOpenDir. Run .\tuya\scripts\setup_tuyaopen.ps1 first."
}
if (-not (Test-Path (Join-Path $AppDir "CMakeLists.txt"))) {
    throw "App not synced into TuyaOpen. Run .\tuya\scripts\setup_tuyaopen.ps1 first."
}
if ($Flash -and -not $Port) {
    throw "-Port is required when -Flash is specified (e.g. -Port COM5)."
}

if ($Monitor -and -not $Port) {
    throw "-Port is required when -Monitor is specified."
}

# ESP-IDF's managed components print Unicode box-drawing characters; under the
# default Windows cp1252 console codepage Python raises UnicodeEncodeError.
$env:PYTHONUTF8 = "1"
$env:PYTHONIOENCODING = "utf-8"

# The ESP-IDF compile commands exceed Windows' 32K CreateProcess limit because
# of the many include paths. Force CMake to emit Ninja response (.rsp) files.
# If the ESP-IDF build tree was configured before this was set, delete
# third_party\TuyaOpen\platform\ESP32\tuya_open_sdk\build once to reconfigure.
$env:CMAKE_NINJA_FORCE_RESPONSE_FILE = "1"

# export.ps1 and tos.py write progress/log lines to stderr; Windows PowerShell 5.1
# turns native stderr into a terminating error when ErrorActionPreference is Stop.
# Run external commands with 'Continue' and check $LASTEXITCODE explicitly.
$ErrorActionPreference = "Continue"

Write-Host "[build] Loading TuyaOpen environment from $Export ..."
. $Export

$Python = $env:OPEN_SDK_PYTHON
if (-not $Python) {
    $Python = "python"
}

Push-Location $AppDir
try {
    Write-Host "[build] tos.py build ($AppDir)"
    & $Python $TosPy build
    if ($LASTEXITCODE -ne 0) {
        throw "tos.py build failed (exit $LASTEXITCODE)."
    }

    if ($Flash) {
        Write-Host "[build] tos.py flash -p $Port -b $Baud"
        & $Python $TosPy flash -p $Port -b $Baud
        if ($LASTEXITCODE -ne 0) {
            throw "tos.py flash failed (exit $LASTEXITCODE)."
        }
    }

    if ($Monitor) {
        Write-Host "[build] tos.py monitor -p $Port -b 115200 (Ctrl+C to exit)"
        & $Python $TosPy monitor -p $Port -b 115200
    }
} finally {
    Pop-Location
}

if (-not $Flash) {
    Write-Host ""
    Write-Host "[build] Build finished."
    Write-Host "Flash with:  .\tuya\scripts\build.ps1 -Port COMx -Flash -Monitor"
    Write-Host "NOTE: coming from the old Rust firmware, erase the whole flash once first"
    Write-Host "      (esptool erase_flash or TuyaOpen Flash tool) before flashing."
}
