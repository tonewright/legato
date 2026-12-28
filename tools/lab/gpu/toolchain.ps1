# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

$vswhere = "${env:ProgramFiles(x86)}/Microsoft Visual Studio/Installer/vswhere.exe"
$vs = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (!$vs) { throw 'Install Visual Studio with the x64 C++ tools.' }
Import-Module "$vs/Common7/Tools/Microsoft.VisualStudio.DevShell.dll"
Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64' | Out-Null
$sdk = Get-ChildItem "${env:ProgramFiles(x86)}/Windows Kits/10/bin" -Directory |
    Where-Object { (Test-Path "$($_.FullName)/x64/fxc.exe") -and (Test-Path "$($_.FullName)/x64/dxc.exe") } |
    Sort-Object Name -Descending | Select-Object -First 1 -ExpandProperty FullName
if (!$sdk) { throw 'A Windows SDK with both FXC and DXC is required.' }

# Windows PowerShell does not stop when a native program fails.
function Assert-Native([string]$Failure) {
    if ($LASTEXITCODE) { throw "$Failure (exit code $LASTEXITCODE)" }
}

# Each line of variants.txt names an update shader and the macros it defines.
function Get-Variants {
    foreach ($line in Get-Content -LiteralPath variants.txt) {
        $name, $defines = $line -split ' '
        [pscustomobject]@{ Name = $name; Flags = @($defines | Where-Object { $_ } | ForEach-Object { '-D'; "$_=1" }) }
    }
}
