param(
    [switch]$Calibrate,
    [switch]$OpenLoop,
    [string]$Config = (Join-Path $PSScriptRoot "arena.robo1_tag21.json"),
    [double]$Speed = 0.35,
    [double]$Pulse = 0.20
)

$ErrorActionPreference = "Stop"
$example = Join-Path $PSScriptRoot "arena.robo1_tag21.example.json"
$fleetRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$python = Join-Path $fleetRoot ".venv\Scripts\python.exe"
if (-not (Test-Path -LiteralPath $python)) { $python = "python" }

if (-not (Test-Path -LiteralPath $Config)) {
    Copy-Item -LiteralPath $example -Destination $Config
    Write-Host "Created $Config from the Robo 1/tag 21 bench template. Set camera.source and robots.1.host before continuing."
    Write-Host "Run this command again with -Calibrate after those values are set."
    return
}

$settings = Get-Content -LiteralPath $Config -Raw | ConvertFrom-Json
if (-not $settings.robots.'1') {
    throw "This bench needs a robot 1 entry in the selected config: $Config"
}
if (-not $OpenLoop -and ($settings.aruco_dictionary -ne "DICT_APRILTAG_36h11" -or [int]$settings.robots.'1'.tag_id -ne 21)) {
    throw "This bench expects DICT_APRILTAG_36h11 with robot 1 assigned tag 21: $Config"
}
if ($Calibrate -and $OpenLoop) { throw "Choose either -Calibrate or -OpenLoop." }

$tool = if ($Calibrate) { "calibrate_tag_plane.py" } elseif ($OpenLoop) { "open_loop_tag21_bench.py" } else { "go_to_point.py" }
if (-not $Calibrate -and -not $OpenLoop -and -not $settings.tag_plane) {
    throw "Tag-plane calibration is missing. First run: .\run_robo1_tag21_bench.ps1 -Calibrate"
}

if ($Calibrate) {
    & $python (Join-Path $PSScriptRoot $tool) --config $Config --tag 21
} elseif ($OpenLoop) {
    Write-Host "Open-loop jog bench: each key tap is a short pulse. No floor calibration is used."
    & $python (Join-Path $PSScriptRoot $tool) --config $Config --speed $Speed --pulse $Pulse
} else {
    Write-Host "Robo 1 / tag 21 go-to-point bench at max speed $Speed m/s. Clear the test area; q stops and exits."
    & $python (Join-Path $PSScriptRoot $tool) --config $Config --robots 1 --speed $Speed
}
if ($LASTEXITCODE -ne 0) { throw "Bench command failed with exit code $LASTEXITCODE" }
