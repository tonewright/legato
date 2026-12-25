# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

param([switch]$Hardware)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot/../../..").Path
$work = New-Item -ItemType Directory -Force -Path "$root/target/gpu-replay"
$vswhere = "${env:ProgramFiles(x86)}/Microsoft Visual Studio/Installer/vswhere.exe"
$vs = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (!$vs) { throw 'Install Visual Studio with the x64 C++ tools.' }
Import-Module "$vs/Common7/Tools/Microsoft.VisualStudio.DevShell.dll"
Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64' | Out-Null
$sdk = Get-ChildItem "${env:ProgramFiles(x86)}/Windows Kits/10/bin" -Directory |
    Where-Object { (Test-Path "$_/x64/fxc.exe") -and (Test-Path "$_/x64/dxc.exe") } |
    Sort-Object Name -Descending | Select-Object -First 1
if (!$sdk) { throw 'A Windows SDK with both FXC and DXC is required.' }
Push-Location $work.FullName
try {
    cargo run --release --locked --offline --manifest-path "$PSScriptRoot/../Cargo.toml" --bin fixtures
    if ($LASTEXITCODE) { throw 'CPU fixture generation failed.' }
    foreach ($kernel in 'soft','cloth') {
        $source = "$PSScriptRoot/$kernel.hlsl"
        & "$sdk/x64/dxc.exe" -T cs_6_0 -WX -E main -I "$root/shaders" -Fo "$kernel.dxil" $source
        if ($LASTEXITCODE) { throw "DXC rejected $kernel" }
        & "$sdk/x64/fxc.exe" /nologo /T cs_5_0 /WX /E main /I "$root/shaders" /Fo "$kernel.cso" $source
        if ($LASTEXITCODE) { throw "FXC rejected $kernel" }
    }
    cl.exe /nologo /EHsc /std:c++20 /O2 "$PSScriptRoot/replay.cpp" d3d11.lib
    if ($LASTEXITCODE) { throw 'D3D11 test runner compilation failed.' }
    & ./replay.exe warp
    if ($LASTEXITCODE) { throw 'WARP replay failed.' }
    if ($Hardware) {
        & ./replay.exe hardware
        if ($LASTEXITCODE) { throw 'Physical device replay failed.' }
    }
} finally {
    Pop-Location
}
