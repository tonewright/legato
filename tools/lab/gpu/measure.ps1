# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

param([switch]$GpuOnly)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot/../../..").Path
$scope = if ($GpuOnly) { 'gpu' } else { 'full' }
$folder = if ($GpuOnly) { 'driven-bench-gpu' } else { 'driven-bench' }
$work = New-Item -ItemType Directory -Force -Path "$root/target/$folder"
. "$PSScriptRoot/toolchain.ps1"

# Redirection in Windows PowerShell writes UTF-16. The reporter reads UTF-8.
function Save-Output([string]$File) {
    $lines = @($input)
    Assert-Native "Measurement failed for $File"
    [IO.File]::WriteAllLines("$($work.FullName)/$File", [string[]]$lines)
}
Push-Location $work.FullName
try {
    $run = "$PSScriptRoot/../driven_run.py"
    $fxc = (Get-Item "$sdk/x64/fxc.exe").VersionInfo.FileVersion
    python -B $run begin $scope "$fxc" "$env:VCToolsVersion"
    Assert-Native 'Recording the build failed'
    cargo build --release --locked --offline --manifest-path "$PSScriptRoot/../Cargo.toml" --bin driven_bench
    Assert-Native 'Benchmark build failed'
    $runner = "$PSScriptRoot/../target/release/driven_bench.exe"
    if ($GpuOnly) {
        & $runner --tables
        Assert-Native 'Table generation failed'
    } else {
        & $runner --setup | Save-Output setup.csv
        & $runner | Save-Output cpu.csv
    }
    $shaders = @('soft','soft_read','driven_read' | ForEach-Object { [pscustomobject]@{ Name = $_; Flags = @() } })
    foreach ($shader in ($shaders + @(Get-Variants))) {
        $kernel = $shader.Name
        $flags = $shader.Flags
        $mode = [int](-not $kernel.StartsWith('soft'))
        $phase = [int]$kernel.EndsWith('_read')
        & "$sdk/x64/fxc.exe" /nologo /T cs_5_0 /D DRIVEN=$mode /D EARLIER=$phase @flags /WX /E main /I "$root/shaders" /I "$($work.FullName)" /Fo "$kernel.cso" "$PSScriptRoot/timing.hlsl"
        Assert-Native "FXC rejected $kernel"
    }
    cl.exe /nologo /EHsc /std:c++20 /O2 /I "$($work.FullName)" "$PSScriptRoot/timing.cpp" d3d11.lib
    Assert-Native 'Timing runner compilation failed'
    & ./timing.exe --compare-kernels | Save-Output kernels.csv
    & ./timing.exe | Save-Output gpu.csv
    python -B $run finish
    Assert-Native 'Sources, files or GPU changed during measurement'
} finally {
    Pop-Location
}
