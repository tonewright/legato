# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

param([switch]$Hardware, [switch]$CountWrites)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot/../../..").Path
$work = New-Item -ItemType Directory -Force -Path "$root/target/gpu-replay"
. "$PSScriptRoot/toolchain.ps1"
Push-Location $work.FullName
try {
    cargo run --release --locked --offline --manifest-path "$PSScriptRoot/../Cargo.toml" --bin fixtures
    Assert-Native 'CPU fixture generation failed'
    $shaders = @('soft','cloth' | ForEach-Object { [pscustomobject]@{ Name = $_; Flags = @(); Source = $_ } })
    foreach ($variant in Get-Variants) {
        $shaders += [pscustomobject]@{ Name = $variant.Name; Flags = $variant.Flags + '-D' + 'DRIVEN=1'; Source = 'soft' }
    }
    if ($CountWrites) { foreach ($shader in $shaders) { $shader.Flags += '-D', 'COUNT_HISTORY=1' } }
    # Compile the optional host hooks. The replay does not run these.
    foreach ($shader in @($shaders | Where-Object Source -eq 'soft')) {
        $shaders += [pscustomobject]@{ Name = "hooks_$($shader.Name)"; Flags = $shader.Flags + '-D' + 'CHECK_HOOKS=1'; Source = 'soft' }
    }
    foreach ($shader in $shaders) {
        $kernel = $shader.Name
        $flags = $shader.Flags
        $source = "$PSScriptRoot/$($shader.Source).hlsl"
        & "$sdk/x64/dxc.exe" -T cs_6_0 @flags -WX -E main -I "$root/shaders" -I "$($work.FullName)" -Fo "$kernel.dxil" $source
        Assert-Native "DXC rejected $kernel"
        & "$sdk/x64/fxc.exe" /nologo /T cs_5_0 @flags /WX /E main /I "$root/shaders" /I "$($work.FullName)" /Fo "$kernel.cso" $source
        Assert-Native "FXC rejected $kernel"
    }
    cl.exe /nologo /EHsc /std:c++20 /O2 /I "$($work.FullName)" "$PSScriptRoot/replay.cpp" d3d11.lib
    Assert-Native 'D3D11 test runner compilation failed'
    $options = @()
    if ($CountWrites) { $options += '--count-writes' }
    & ./replay.exe warp @options
    Assert-Native 'WARP replay failed'
    if ($Hardware) {
        & ./replay.exe hardware @options
        Assert-Native 'Physical device replay failed'
    }
} finally {
    Pop-Location
}
