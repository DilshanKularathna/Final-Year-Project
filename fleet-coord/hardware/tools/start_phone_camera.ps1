[CmdletBinding()]
param(
    # Override automatic selection if the laptop has a VPN or several active adapters.
    [string]$HostIP,
    [switch]$OpenLoopBench,
    [double]$Speed = 0.35
)

$ErrorActionPreference = "Stop"
$toolsDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$fleetRoot = (Resolve-Path (Join-Path $toolsDir "..\..")).Path
$serverScript = Join-Path $toolsDir "phone_camera_server.py"
$viewerScript = Join-Path $toolsDir "find_tags.py"
$benchScript = Join-Path $toolsDir "open_loop_tag21_bench.py"
$arenaConfig = Join-Path $toolsDir "arena.json"
$venvPython = Join-Path $fleetRoot ".venv\Scripts\python.exe"

if (Test-Path $venvPython) {
    $python = $venvPython
} else {
    $pythonCommand = Get-Command python -ErrorAction SilentlyContinue
    if (-not $pythonCommand) {
        throw "Python was not found. Create fleet-coord\.venv or activate a Python environment first."
    }
    $python = $pythonCommand.Source
}

if ([string]::IsNullOrWhiteSpace($HostIP)) {
    $defaultRoutes = Get-NetRoute -AddressFamily IPv4 -DestinationPrefix "0.0.0.0/0" -ErrorAction SilentlyContinue |
        Sort-Object RouteMetric

    foreach ($route in $defaultRoutes) {
        $candidate = Get-NetIPAddress -AddressFamily IPv4 -InterfaceIndex $route.InterfaceIndex -ErrorAction SilentlyContinue |
            Where-Object {
                $_.AddressState -eq "Preferred" -and
                $_.IPAddress -notlike "127.*" -and
                $_.IPAddress -notlike "169.254.*"
            } |
            Select-Object -First 1 -ExpandProperty IPAddress
        if ($candidate) {
            $HostIP = $candidate
            break
        }
    }
}

if ([string]::IsNullOrWhiteSpace($HostIP)) {
    throw "Could not find a laptop IPv4 address. Connect to Wi-Fi, then rerun with -HostIP <address>."
}

$parsedIP = $null
if (-not [System.Net.IPAddress]::TryParse($HostIP, [ref]$parsedIP) -or $parsedIP.AddressFamily -ne [System.Net.Sockets.AddressFamily]::InterNetwork) {
    throw "HostIP must be an IPv4 address, got '$HostIP'."
}

$certPath = Join-Path $fleetRoot ".phone_camera_certs\phone-camera-ca.cer"
$hadPreviousCameraIP = Test-Path Env:PHONE_CAMERA_HOST_IP
$previousCameraIP = $env:PHONE_CAMERA_HOST_IP
$serverProcess = $null

try {
    $env:PHONE_CAMERA_HOST_IP = $HostIP
    Write-Host "Laptop LAN address: $env:PHONE_CAMERA_HOST_IP"
    Write-Host "Phone page: https://${env:PHONE_CAMERA_HOST_IP}:8443/"
    Write-Host "Local OpenCV stream: http://127.0.0.1:8765/video"
    Write-Host "Phone CA file (one-time trust setup): $certPath"
    Write-Host "Connect the phone to the same Wi-Fi, open the phone URL, and tap Start camera."
    if ($OpenLoopBench) {
        Write-Host "After you press Enter, the Robo 1 / tag 21 open-loop bench will open."
    } else {
        Write-Host "The live preview opens below. Press q in the preview to stop the test and server."
    }

    $serverOut = Join-Path $env:TEMP "fleet-coord-phone-camera-server.out.log"
    $serverErr = Join-Path $env:TEMP "fleet-coord-phone-camera-server.err.log"
    $serverArgs = '"{0}" --host-ip {1}' -f $serverScript, $env:PHONE_CAMERA_HOST_IP
    $serverProcess = Start-Process -FilePath $python -ArgumentList $serverArgs -WorkingDirectory $fleetRoot `
        -PassThru -WindowStyle Hidden -RedirectStandardOutput $serverOut -RedirectStandardError $serverErr

    $ready = $false
    $deadline = [DateTime]::UtcNow.AddSeconds(20)
    while ([DateTime]::UtcNow -lt $deadline) {
        if ($serverProcess.HasExited) {
            $serverError = if (Test-Path $serverErr) { Get-Content -Raw $serverErr } else { "(no server error output)" }
            throw "Phone camera server exited during startup. $serverError"
        }
        try {
            $null = Invoke-RestMethod -Uri "http://127.0.0.1:8765/status" -TimeoutSec 2
            $ready = $true
            break
        } catch {
            Start-Sleep -Milliseconds 300
        }
    }
    if (-not $ready) {
        throw "Phone camera server did not become ready on port 8765. Check $serverErr"
    }

    Read-Host "On your phone, open the printed URL and tap Start camera; then press Enter here"
    if ($OpenLoopBench) {
        & $python $benchScript --config $arenaConfig --camera-source "http://127.0.0.1:8765/video" --speed $Speed
    } else {
        & $python $viewerScript --source "http://127.0.0.1:8765/video"
    }
    if ($LASTEXITCODE -and $LASTEXITCODE -ne 0) {
        throw "Camera preview exited with code $LASTEXITCODE."
    }
} finally {
    if ($serverProcess -and -not $serverProcess.HasExited) {
        Stop-Process -Id $serverProcess.Id -Force -ErrorAction SilentlyContinue
        Wait-Process -Id $serverProcess.Id -Timeout 5 -ErrorAction SilentlyContinue
    }
    if ($hadPreviousCameraIP) {
        $env:PHONE_CAMERA_HOST_IP = $previousCameraIP
    } else {
        Remove-Item Env:PHONE_CAMERA_HOST_IP -ErrorAction SilentlyContinue
    }
}
