param(
    [switch]$Calibrate,
    [switch]$OpenLoop,
    [double]$Speed = 0.35
)

$ErrorActionPreference = "Stop"
$runner = Join-Path $PSScriptRoot "fleet-coord\hardware\tools\run_robo1_tag21_bench.ps1"
$config = Join-Path $PSScriptRoot "fleet-coord\hardware\tools\arena.robo1_tag21.json"
if ($OpenLoop) {
    $savedCameraConfig = Join-Path $PSScriptRoot "fleet-coord\hardware\tools\arena.json"
    if (Test-Path -LiteralPath $savedCameraConfig) { $config = $savedCameraConfig }
}
if ($Calibrate) {
    & $runner -Config $config -Speed $Speed -Calibrate
} elseif ($OpenLoop) {
    & $runner -Config $config -Speed $Speed -OpenLoop
} else {
    & $runner -Config $config -Speed $Speed
}
