# Run with PowerShell from any directory. Compiles with MSVC /W4 /WX in a temp folder.
param(
    [int]$SimTrials = 200
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot/../..").Path

$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vsPath = $null
if (Test-Path $vswhere) {
    $vsPath = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
}
if (-not $vsPath) { throw "Visual Studio C++ Build Tools (cl.exe) not found." }
$vcvars = Join-Path $vsPath 'VC\Auxiliary\Build\vcvars64.bat'

$out = New-Item -ItemType Directory -Force -Path (Join-Path $env:TEMP ("car_v33_" + [guid]::NewGuid()))
Write-Output "Host results: $out"

$app = "`"$root\APP\Src\track_sensor.c`" `"$root\APP\Src\track_state.c`" `"$root\APP\Src\track_motor.c`" `"$root\APP\Src\track_controller.c`""
$inc = "/I`"$root\BSP\Inc`" /I`"$root\APP\Inc`""
$flags = "/nologo /std:c11 /utf-8 /O2 /DHOST_TEST /W4 /WX"

$cmd = "`"$vcvars`" >nul && " +
       "cl $flags $inc `"$root\TEST\Host\car_release_test.c`" $app `"$root\APP\Src\app_car.c`" /Fe:`"$out\car_release_test.exe`" /Fo:`"$out\\`" && " +
       "`"$out\car_release_test.exe`" && " +
       "cl $flags $inc `"$root\TEST\Host\sim_2d.c`" $app /Fe:`"$out\sim_2d.exe`" /Fo:`"$out\\`" && " +
       "`"$out\sim_2d.exe`" $SimTrials && " +
       "`"$out\sim_2d.exe`" stress $SimTrials && " +
       "cl $flags $inc `"$root\TEST\Host\golden_replay.c`" $app /Fe:`"$out\golden_replay.exe`" /Fo:`"$out\\`""
cmd /c $cmd
if ($LASTEXITCODE) { throw "Release host tests failed ($LASTEXITCODE)" }
