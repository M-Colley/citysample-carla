<#
.SYNOPSIS
    Build the City Sample editor with CARLA merged in, against the CARLA engine fork.

.DESCRIPTION
    Must be built with the CARLA fork of UE 5.8, not the launcher build: the
    Carla plugin is compiled against the fork's modified engine headers.
    Integrate-CarlaIntoCitySample.ps1 points the .uproject at the fork; this
    script drives that fork's Build.bat directly so the right UBT runs even if
    the file association is wrong.

    Development is tried first. If MSVC throws internal compiler errors
    (C1001), it retries in DebugGame, which compiles project and plugin code
    unoptimised and sidesteps the optimiser backend that trips on some of the
    City Sample plugins.

.PARAMETER Configuration
    Force a configuration instead of trying Development then DebugGame.

.PARAMETER Clean
    Delete Intermediate/Binaries for the project first.

.EXAMPLE
    powershell -File tools\Build-CarlaCity.ps1
    powershell -File tools\Build-CarlaCity.ps1 -Configuration DebugGame
#>
[CmdletBinding()]
param(
    [string] $CitySample = $(if ($env:CITYSAMPLE_DIR) { $env:CITYSAMPLE_DIR }
                       else { Join-Path $env:USERPROFILE "Documents\Unreal Projects\CitySample" }),
    [string] $EnginePath = "",
    [ValidateSet("Development", "DebugGame", "")]
    [string] $Configuration = "",
    [string] $LogDir = "",
    [switch] $Clean
)

$ErrorActionPreference = "Stop"
if (-not $EnginePath) {
    if ($env:CARLA_UE_DIR) { $EnginePath = $env:CARLA_UE_DIR }
    else {
        # Prefer the engine fork Integrate-CarlaIntoCitySample.ps1 wrote into
        # CitySample.uproject BEFORE $env:CARLA_UNREAL_ENGINE_PATH, which CARLA 0.10
        # persists globally in HKCU\Environment and leaves pointing at an older engine.
        $uprojProbe = Join-Path $CitySample "CitySample.uproject"
        if (Test-Path -LiteralPath $uprojProbe) {
            try {
                $assoc = (Get-Content -LiteralPath $uprojProbe -Raw | ConvertFrom-Json).EngineAssociation
                if ($assoc) {
                    $buildsKey = Get-Item -LiteralPath "HKCU:\Software\Epic Games\Unreal Engine\Builds" -ErrorAction SilentlyContinue
                    $regVal = if ($buildsKey) { $buildsKey.GetValue($assoc) } else { $null }
                    if ($regVal -and (Test-Path -LiteralPath $regVal)) {
                        $EnginePath = $regVal
                    }
                }
            } catch { }
        }
        if (-not $EnginePath -and $env:CARLA_UNREAL_ENGINE_PATH) { $EnginePath = $env:CARLA_UNREAL_ENGINE_PATH }
        if (-not $EnginePath) { $EnginePath = "C:\carla-ue58\UnrealEngine5_carla" }
    }
}
if (-not $LogDir) { $LogDir = Join-Path $PSScriptRoot "..\logs" }

$uproject = Join-Path $CitySample "CitySample.uproject"
$buildBat = Join-Path $EnginePath "Engine\Build\BatchFiles\Build.bat"

foreach ($p in @($uproject, $buildBat)) {
    if (-not (Test-Path $p)) { throw "missing: $p" }
}
if (-not (Test-Path (Join-Path $CitySample "Plugins\Carla"))) {
    throw "CARLA is not integrated yet - run tools\Integrate-CarlaIntoCitySample.ps1 first"
}
$carlaPlugin = Join-Path $CitySample "Plugins\Carla\Carla.uplugin"
$carlaVersion = (Get-Content -LiteralPath $carlaPlugin -Raw | ConvertFrom-Json).VersionName
if ($carlaVersion -eq "1.0" -and -not $env:DLSS_SDK) {
    # The release engine accepts this value to build without the optional SDK.
    $env:DLSS_SDK = "disabled"
}
if (-not (Test-Path $LogDir)) { New-Item -ItemType Directory -Path $LogDir -Force | Out-Null }

if ($Clean) {
    Write-Host "cleaning..." -ForegroundColor Cyan
    foreach ($d in @("Intermediate", "Binaries")) {
        $t = Join-Path $CitySample $d
        if (Test-Path $t) { [System.IO.Directory]::Delete($t, $true); Write-Host "  removed $d" -ForegroundColor DarkGray }
    }
}

$configs = if ($Configuration) { @($Configuration) } else { @("Development", "DebugGame") }

# UE 5.8's UnrealBuildAccelerator defaults its 40 GB session/linker scratch area to
# %ProgramData%\Epic\UnrealBuildAccelerator on the system drive. When C: is critically
# low (< 25 GB free) and another local volume has ample room, spill UBA and TEMP/TMP
# there so link.exe does not fail mid-build with LNK1108 / LNK1201 out-of-disk-space.
$extraUbtArgs = @()
$overrideTemp = $null
$sysRoot = if ($env:SystemDrive) { $env:SystemDrive.TrimEnd('\', ':') } else { "C" }
$sysDrive = Get-PSDrive -Name $sysRoot -PSProvider FileSystem -ErrorAction SilentlyContinue
if ($sysDrive -and ($sysDrive.Free -lt 25GB)) {
    $bestDrive = Get-PSDrive -PSProvider FileSystem |
        Where-Object { $_.Free -gt ($sysDrive.Free + 20GB) -and $_.Root -match '^[A-Z]:\\$' } |
        Sort-Object Free -Descending |
        Select-Object -First 1
    if ($bestDrive) {
        $ubaDir = Join-Path $bestDrive.Root "UnrealBuildAcceleratorTemp"
        $overrideTemp = Join-Path $ubaDir "tmp"
        New-Item -ItemType Directory -Path $ubaDir -Force | Out-Null
        New-Item -ItemType Directory -Path $overrideTemp -Force | Out-Null
        $extraUbtArgs += "-UBARootDir=$ubaDir"
        Write-Host ("    uba    : {0} ({1:N0} GB free; {2}: has {3:N1} GB free)" -f `
            $ubaDir, ($bestDrive.Free / 1GB), $sysRoot, ($sysDrive.Free / 1GB)) -ForegroundColor DarkGray
    }
}

foreach ($cfg in $configs) {
    $log = Join-Path $LogDir "build-carlacity-$($cfg.ToLower()).log"
    Write-Host "`n=== building CitySampleEditor | Win64 | $cfg ===" -ForegroundColor Cyan
    Write-Host "    engine : $EnginePath"
    Write-Host "    log    : $log"

    # Invoke Build.bat directly rather than Start-Process -Wait -RedirectStandardOutput:
    # UE 5.8's UnrealBuildAccelerator (UbaServer.exe) inherits redirected handles and
    # lingers ~10 min after compilation succeeds, stalling Start-Process -Wait.
    $sw = [Diagnostics.Stopwatch]::StartNew()
    $prevEap = $ErrorActionPreference
    $prevTemp = $env:TEMP
    $prevTmp  = $env:TMP
    $ErrorActionPreference = "Continue"
    $exitCode = 1
    Push-Location $EnginePath
    try {
        if ($overrideTemp) {
            $env:TEMP = $overrideTemp
            $env:TMP  = $overrideTemp
        }
        & $buildBat "CitySampleEditor" "Win64" $cfg "-Project=$uproject" "-WaitMutex" "-FromMsBuild" @extraUbtArgs 2>&1 |
            Tee-Object -FilePath $log
        $exitCode = $LASTEXITCODE
    } finally {
        $env:TEMP = $prevTemp
        $env:TMP  = $prevTmp
        Pop-Location
        $ErrorActionPreference = $prevEap
    }
    $sw.Stop()

    $text = if (Test-Path $log) { Get-Content $log -Raw } else { "" }
    $ice  = ([regex]::Matches($text, "error C1001")).Count
    $errs = ([regex]::Matches($text, "error [A-Z]+\d+")).Count

    Write-Host ("    exit {0}, {1:N1} min, {2} errors ({3} ICE)" -f $exitCode, $sw.Elapsed.TotalMinutes, $errs, $ice) `
        -ForegroundColor $(if ($exitCode -eq 0) { "Green" } else { "Yellow" })

    if ($exitCode -eq 0) {
        Write-Host "`nbuild succeeded ($cfg)" -ForegroundColor Green
        Write-Host "run it with:  powershell -File tools\Run-CarlaCity.ps1 -Configuration $cfg" -ForegroundColor White
        exit 0
    }

    # Show what actually failed rather than making the caller open the log.
    Write-Host "`n--- first errors ---" -ForegroundColor Yellow
    ($text -split "`r?`n" | Where-Object { $_ -match "error [A-Z]+\d+|Error:|FAILED" } | Select-Object -First 12) |
        ForEach-Object { Write-Host "    $_" -ForegroundColor DarkYellow }

    if ($ice -gt 0 -and $cfg -ne $configs[-1]) {
        Write-Host "`n$ice internal compiler errors - retrying in DebugGame" -ForegroundColor Yellow
        continue
    }
    # An ordinary compile error is terminal. Falling through to DebugGame here
    # would rebuild the same broken source in another configuration, take just
    # as long, fail the same way, and report the SECOND configuration's log -
    # while the script's own documentation says the retry is for ICEs only.
    if ($ice -eq 0) { throw "build failed in $cfg with $errs error(s), no ICE - see $log" }
    if ($cfg -eq $configs[-1]) { throw "build failed in $cfg - see $log" }
}
