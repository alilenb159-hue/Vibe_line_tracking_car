# Run with PowerShell from any directory. Only writes to a fresh temp directory.
param([string[]]$Logs=@())
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot/../..").Path
$paths = @($Logs | ForEach-Object { (Resolve-Path -LiteralPath $_).Path })
if (-not (Get-Command cl.exe -ErrorAction SilentlyContinue)) {
    $find = "${env:ProgramFiles(x86)}/Microsoft Visual Studio/Installer/vswhere.exe"
    $vs = & $find -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
    Import-Module "$vs/Common7/Tools/Microsoft.VisualStudio.DevShell.dll"
    Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -no_logo'
}
$out = New-Item -ItemType Directory -Path (Join-Path $env:TEMP ("car_"+[guid]::NewGuid()))
Write-Output "Host results: $out"
Push-Location $out
try {
    $common = @('/nologo','/std:c11','/utf-8','/D__MAIN_H','/W4','/WX',"/I$root/Core/Inc","/I$root/BSP/Inc","/I$root/APP/Inc","/I$root/TEST/Inc")
    foreach ($suite in 'calibration_test','tracking_replay','burst_test') {
        $src = @("$root/TEST/Host/$suite.c")
        if ($suite -ne 'burst_test') {
            $src += @("$root/APP/Src/app_tracking.c","$root/APP/Src/app_ir.c","$root/APP/Src/app_avoidance.c")
        }
        & cl.exe @common @src
        if ($LASTEXITCODE) { throw "$suite compile failed" }
        & "./$suite.exe" > "$suite.txt"
        if ($LASTEXITCODE) { throw "$suite failed" }
        Get-Content "$suite.txt" -Tail 1
    }
    foreach ($log in $paths) {
        $name = [IO.Path]::GetFileNameWithoutExtension($log)
        # Match the first complete settings line before the first TRACE (including acute and boost).
        $tuning = @()
        $settings = $null
        foreach ($line in (Get-Content -LiteralPath $log)) {
            if ($line -match '^TRACE BEGIN ') { break }
            if ($line -match '^START base=') { $settings = $line }
        }
        if ($settings) {
            $tuning = @(($settings -split '\s+') | Where-Object {
                $_ -match '^(base|kp|outer|inner|search|lost|memory|acute|boost)=-?\d+$'
            } | ForEach-Object { $_ -replace '=', '' })
            # Older profiles had no acute timer or boost.
            if ($settings -notmatch '\bacute=') { $tuning += 'acute0' }
            if ($settings -notmatch '\bboost=') { $tuning += 'boost0' }
        }
        & ./tracking_replay.exe $log p @tuning > "$name.csv"
        if ($LASTEXITCODE) { throw "Incomplete replay for $name" }
        $events = Get-Content "$name.csv" | Where-Object { ($_ -split ',')[8] -ne '0' } | Select-Object -First 12
        Write-Output "$name V2.7.7"
        $events
    }
} finally { Pop-Location }
