# ==============================================================================
# start_robot_session.ps1 — WSL2 Robot Session Starter
# ==============================================================================
# Purpose: Automates the full setup for driving Smorphi Single robots via WSL2
#          on Windows 10. Handles WSL2 IP resolution, firewall rule, UDP relay,
#          and ROS 2 agent launch.
#
# Usage:   .\start_robot_session.ps1
#          .\start_robot_session.ps1 -Robots "real,sim"   (pass to launch file)
#
# Prerequisites:
#   - WSL2 + Ubuntu 22.04 installed (wsl --install -d Ubuntu-22.04)
#   - ROS 2 Humble + micro-ROS agent built in WSL2
#   - smorphi_single_microros cloned in ~/smorphi_ws
#   - PlatformIO installed at C:\Users\User\miniconda3\Scripts\pio.exe
#   - udp_relay.py in same directory as this script
# ==============================================================================

param(
    [string]$Robots = "real",
    [int]$ListenPort = 8888,
    [int]$AgentPort = 8888,
    [string]$PioExe = "C:\Users\User\miniconda3\Scripts\pio.exe",
    [string]$WslDistro = "Ubuntu-22.04"
)

$ErrorActionPreference = "Stop"
$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$PidFile = Join-Path $ScriptDir "relay.pid"
$RelayScript = Join-Path $ScriptDir "udp_relay.py"

# ==============================================================================
# Step 0: Pre-flight checks
# ==============================================================================
Write-Host "`n=== Pre-flight checks ===" -ForegroundColor Cyan

# Check WSL2 is available
if (-not (Get-Command wsl -ErrorAction SilentlyContinue)) {
    throw "WSL not found. Install with: wsl --install -d Ubuntu-22.04"
}
Write-Host "  [OK] WSL found" -ForegroundColor Green

# Check WSL2 distro exists
$distros = wsl --list --quiet 2>$null
if ($distros -notcontains $WslDistro) {
    throw "WSL distro '$WslDistro' not found. Install with: wsl --install -d $WslDistro"
}
Write-Host "  [OK] WSL distro '$WslDistro' found" -ForegroundColor Green

# Check PlatformIO exists
if (-not (Test-Path $PioExe)) {
    throw "PlatformIO not found at $PioExe. Update -PioExe parameter."
}
Write-Host "  [OK] PlatformIO found at $PioExe" -ForegroundColor Green

# Check udp_relay.py exists
if (-not (Test-Path $RelayScript)) {
    throw "udp_relay.py not found at $RelayScript"
}
Write-Host "  [OK] udp_relay.py found" -ForegroundColor Green

# ==============================================================================
# Step 1: Resolve WSL2 IPv4 address
# ==============================================================================
Write-Host "`n=== Resolving WSL2 IP ===" -ForegroundColor Cyan

# Shutdown WSL2 first to get a fresh IP (optional but recommended)
# wsl --shutdown  # Uncomment if IP is stale

$wslIp = $null
$attempts = 0
$maxAttempts = 3

while (-not $wslIp -and $attempts -lt $maxAttempts) {
    $attempts++
    $rawOutput = wsl -d $WslDistro -e hostname -I 2>$null
    if ($rawOutput) {
        $candidates = $rawOutput.Trim() -split '\s+' | Where-Object {
            $_ -match '^\d{1,3}(\.\d{1,3}){3}$'
        }
        $wslIp = $candidates | Select-Object -First 1
    }
    if (-not $wslIp) {
        Write-Host "  Attempt $attempts failed, retrying in 2s..." -ForegroundColor Yellow
        Start-Sleep -Seconds 2
    }
}

if (-not $wslIp) {
    throw "Could not resolve WSL2 IPv4 address after $maxAttempts attempts. Run 'wsl -d $WslDistro -e hostname -I' manually."
}
Write-Host "  [OK] WSL2 IP: $wslIp" -ForegroundColor Green

# Validate IP format
if ($wslIp -notmatch '^\d{1,3}(\.\d{1,3}){3}$') {
    throw "Invalid IPv4 address resolved: $wslIp"
}

# ==============================================================================
# Step 2: Clean up stale relay process
# ==============================================================================
Write-Host "`n=== Cleaning up stale relay ===" -ForegroundColor Cyan

if (Test-Path $PidFile) {
    $oldPid = Get-Content $PidFile -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($oldPid -and ($oldPid -match '^\d+$')) {
        $proc = Get-Process -Id ([int]$oldPid) -ErrorAction SilentlyContinue
        if ($proc) {
            Write-Host "  Found stale relay (PID $oldPid), stopping..." -ForegroundColor Yellow
            Stop-Process -Id ([int]$oldPid) -Force -ErrorAction SilentlyContinue
            Start-Sleep -Milliseconds 500
        } else {
            Write-Host "  Stale PID file found (process dead), removing..." -ForegroundColor Yellow
        }
    }
    Remove-Item $PidFile -Force -ErrorAction SilentlyContinue
}
Write-Host "  [OK] No stale relay" -ForegroundColor Green

# Also kill any orphaned python udp_relay processes
$orphaned = Get-Process python -ErrorAction SilentlyContinue | Where-Object {
    try { $_.CommandLine -like "*udp_relay*" } catch { $false }
}
if ($orphaned) {
    Write-Host "  Killing $($orphaned.Count) orphaned relay process(es)..." -ForegroundColor Yellow
    $orphaned | Stop-Process -Force -ErrorAction SilentlyContinue
    Start-Sleep -Milliseconds 500
}

# ==============================================================================
# Step 3: Windows Firewall rule (idempotent)
# ==============================================================================
Write-Host "`n=== Firewall rule ===" -ForegroundColor Cyan

$ruleName = "microROS-UDP-8888"
$existingRule = Get-NetFirewallRule -DisplayName $ruleName -ErrorAction SilentlyContinue

if ($existingRule) {
    # Verify it's actually allowing UDP 8888
    $portFilter = Get-NetFirewallPortFilter -AssociatedNetFirewallRule $existingRule -ErrorAction SilentlyContinue
    if ($portFilter -and $portFilter.Protocol -eq "UDP" -and $portFilter.LocalPort -contains $ListenPort) {
        Write-Host "  [OK] Firewall rule exists and correct" -ForegroundColor Green
    } else {
        Write-Host "  Firewall rule exists but wrong config, recreating..." -ForegroundColor Yellow
        Remove-NetFirewallRule -DisplayName $ruleName -ErrorAction SilentlyContinue
        New-NetFirewallRule -DisplayName $ruleName -Direction Inbound -Protocol UDP -LocalPort $ListenPort -Action Allow -Profile Private | Out-Null
        Write-Host "  [OK] Firewall rule recreated" -ForegroundColor Green
    }
} else {
    New-NetFirewallRule -DisplayName $ruleName -Direction Inbound -Protocol UDP -LocalPort $ListenPort -Action Allow -Profile Private | Out-Null
    Write-Host "  [OK] Firewall rule created" -ForegroundColor Green
}

# ==============================================================================
# Step 4: Start UDP relay
# ==============================================================================
Write-Host "`n=== Starting UDP relay ===" -ForegroundColor Cyan

$pythonExe = "C:\Users\User\miniconda3\python.exe"
if (-not (Test-Path $pythonExe)) {
    # Fallback: try to find python
    $pythonExe = (Get-Command python -ErrorAction SilentlyContinue).Source
    if (-not $pythonExe) {
        throw "Python not found. Install Python or update `$pythonExe in this script."
    }
    Write-Host "  Using python at: $pythonExe" -ForegroundColor Yellow
}

$relayProc = Start-Process -FilePath $pythonExe `
    -ArgumentList @($RelayScript, $wslIp, "--listen-port", $ListenPort, "--agent-port", $AgentPort) `
    -WindowStyle Hidden -PassThru

if (-not $relayProc) {
    throw "Failed to start UDP relay process."
}

# Wait for relay to start
Start-Sleep -Milliseconds 1000
if ($relayProc.HasExited) {
    throw "UDP relay process exited immediately. Check udp_relay.py for errors."
}

$relayProc.Id | Out-File $PidFile -Encoding ascii -Force
Write-Host "  [OK] UDP relay started (PID $($relayProc.Id))" -ForegroundColor Green
Write-Host "  Listening on 0.0.0.0:$ListenPort -> $wslIp`:$AgentPort" -ForegroundColor Green

# ==============================================================================
# Step 5: Verify relay is working (optional quick check)
# ==============================================================================
Write-Host "`n=== Quick relay health check ===" -ForegroundColor Cyan

# Send a test UDP packet to verify the relay is listening
$testSock = New-Object System.Net.Sockets.UdpClient
$testSock.Client.ReceiveTimeout = 2000
try {
    $testData = [System.Text.Encoding]::ASCII.GetBytes("PING")
    $testSock.Send($testData, $testData.Length, "127.0.0.1", $ListenPort) | Out-Null
    Write-Host "  [OK] Relay accepted test packet" -ForegroundColor Green
} catch {
    Write-Host "  [WARN] Could not send test packet: $_" -ForegroundColor Yellow
} finally {
    $testSock.Close()
}

# ==============================================================================
# Step 6: Launch ROS 2 + micro-ROS agent in WSL2
# ==============================================================================
Write-Host "`n=== Launching ROS 2 + micro-ROS agent ===" -ForegroundColor Cyan
Write-Host "  Robots: $Robots" -ForegroundColor Yellow
Write-Host "  Press Ctrl+C to stop. Run .\stop_robot_session.ps1 to clean up." -ForegroundColor Yellow
Write-Host ""

# Launch in WSL2
# Note: real.launch.py uses namespace:= (e.g. namespace:=smorphi1).
#       fleet.launch.py uses robots:= (e.g. robots:=smorphi1,smorphi2).
#       Adjust the arg below to match the installed smorphi_bringup package.
wsl -d $WslDistro -e bash -lc "source /opt/ros/humble/setup.bash && source ~/microros_ws/install/local_setup.bash && source ~/smorphi_ws/install/local_setup.bash && ros2 launch smorphi_bringup real.launch.py namespace:=$Robots"

# If we get here, the launch exited
Write-Host "`n=== ROS 2 launch exited ===" -ForegroundColor Yellow
Write-Host "Run .\stop_robot_session.ps1 to clean up the relay." -ForegroundColor Yellow
