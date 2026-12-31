<#
.SYNOPSIS
    Clone TuyaOpen (with submodules) into third_party/TuyaOpen and sync the
    energy_controller app plus the portable c_drivers/ sources into it.

.DESCRIPTION
    The tuya/ folder holds the TuyaOpen app sources:
      tuya/energy_controller/   TuyaOpen application (src + CMakeLists + config)
      tuya/c_drivers/           portable C drivers (single source of truth)
    This script copies tuya/energy_controller/* to:
        third_party/TuyaOpen/apps/tuya_cloud/energy_controller/
    and copies tuya/c_drivers/ to:
        third_party/TuyaOpen/apps/tuya_cloud/energy_controller/c_drivers/

.PARAMETER TuyaOpenDir
    Optional TuyaOpen checkout path (default: <repo>/third_party/TuyaOpen).

.PARAMETER Update
    If the TuyaOpen checkout already exists, update submodules and pull the
    pinned master branch before syncing.

.EXAMPLE
    .\tuya\scripts\setup_tuyaopen.ps1
#>
[CmdletBinding()]
param(
    [string]$TuyaOpenDir = "",
    [switch]$Update
)

$ErrorActionPreference = "Stop"

$TuyaDir  = Split-Path -Parent $PSScriptRoot
$RepoRoot = Split-Path -Parent $TuyaDir
if (-not $TuyaOpenDir) {
    $TuyaOpenDir = Join-Path $RepoRoot "third_party\TuyaOpen"
}

$AppSrc  = Join-Path $TuyaDir "energy_controller"
$DrvSrc  = Join-Path $TuyaDir "c_drivers"
$AppDest = Join-Path $TuyaOpenDir "apps\tuya_cloud\energy_controller"

if (-not (Test-Path (Join-Path $AppSrc "CMakeLists.txt"))) {
    throw "App source not found: $AppSrc"
}
if (-not (Test-Path (Join-Path $DrvSrc "include"))) {
    throw "Drivers not found: $DrvSrc"
}

if (-not (Test-Path (Join-Path $TuyaOpenDir "tos.py"))) {
    Write-Host "[setup] Cloning TuyaOpen (with submodules) into $TuyaOpenDir ..."
    $parent = Split-Path -Parent $TuyaOpenDir
    if (-not (Test-Path $parent)) {
        New-Item -ItemType Directory -Force -Path $parent | Out-Null
    }
    if (Test-Path $TuyaOpenDir) {
        Remove-Item -Recurse -Force $TuyaOpenDir
    }
    git clone --recursive -b master https://github.com/tuya/TuyaOpen.git $TuyaOpenDir
    if ($LASTEXITCODE -ne 0) {
        throw "git clone failed (exit $LASTEXITCODE). Check network access to github.com."
    }
} elseif ($Update) {
    Write-Host "[setup] Updating TuyaOpen checkout and submodules ..."
    git -C $TuyaOpenDir -c advice.detachedHead=false checkout master
    git -C $TuyaOpenDir pull --ff-only
    git -C $TuyaOpenDir submodule update --init --recursive
    if ($LASTEXITCODE -ne 0) {
        throw "TuyaOpen update failed (exit $LASTEXITCODE)."
    }
}

Write-Host "[setup] Syncing energy_controller app -> $AppDest"
if (Test-Path $AppDest) {
    Remove-Item -Recurse -Force $AppDest
}
New-Item -ItemType Directory -Force -Path $AppDest | Out-Null
Copy-Item -Path (Join-Path $AppSrc "*") -Destination $AppDest -Recurse -Force
Copy-Item -Path $DrvSrc -Destination (Join-Path $AppDest "c_drivers") -Recurse -Force

if (-not (Test-Path (Join-Path $AppDest "src\tuya_config_secrets.h"))) {
    Write-Warning ("tuya_config_secrets.h not found. The project builds with placeholder " +
        "credentials but cannot activate on Tuya Cloud until you create " +
        "tuya\energy_controller\src\tuya_config_secrets.h from the .example file.")
}

Write-Host ""
Write-Host "[setup] Done."
Write-Host "Next steps:"
Write-Host "  1. (If not done yet) copy src\tuya_config_secrets.h.example -> src\tuya_config_secrets.h"
Write-Host "     and fill in TUYA_PRODUCT_ID, TUYA_OPENSDK_UUID, TUYA_OPENSDK_AUTHKEY."
Write-Host "  2. Run .\tuya\scripts\build.ps1"
