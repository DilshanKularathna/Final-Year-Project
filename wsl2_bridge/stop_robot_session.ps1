# ==============================================================================
# stop_robot_session.ps1 — WSL2 Robot Session Teardown
# ==============================================================================
# Purpose: Cleanly stops the UDP relay, micro-ROS agent, and all ROS 2 nodes.
#          Run this after every robot session (or if start_robot_session.ps1
#          exits unexpectedly).
#
# Usage:   .\stop_robot_session.ps1
# ==============================================================================

param(
    [string]$WslDistro = "Ubuntu-22.04",
    [string]$PidFile = ""
)

$ErrorActionPreference = "Continue"  # Don't fail on cleanup errors
$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
if (-not $PidFile) {
    $PidFile = Join-Path $ScriptDir "relay.pid"
}

Write-Host "`n=== Teardown: Stopping robot session ===" -ForegroundColor Cyan

# ==============================================================================
# Step 1: Stop UDP relay
# ==============================================================================
Write-Host "  [1/4] Stopping UDP relay..." -ForegroundColor Yellow

if (Test-Path $PidFile) {
    $pidContent = Get-Content $PidFile -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($pidContent -and ($pidContent -match '^\d+$')) {
        $relayPid = [int]$pidContent
        $proc = Get-Process -Id $relayPid -ErrorAction SilentlyContinue
        if ($proc) {
            Stop-Process -Id $relayPid -Force -ErrorAction SilentlyContinue
            Write-Host "  Stopped relay (PID $relayPid)" -ForegroundColor Green
        } else {
            Write-Host "  Relay process already dead (PID $relayPid)" -ForegroundColor Yellow
        }
    }
    Remove-Item $PidFile -Force -ErrorAction SilentlyContinue
} else {
    Write-Host "  No PID file found" -ForegroundColor Yellow
}

# Kill any orphaned python udp_relay processes
$orphaned = Get-Process python -ErrorAction SilentlyContinue | Where-Object {
    try { $_.CommandLine -like "*udp_relay*" } catch { $false }
}
if ($orphaned) {
    Write-Host "  Killing $($orphaned.Count) orphaned relay process(es)..." -ForegroundColor Yellow
    $orphaned | Stop-Process -Force -ErrorAction SilentlyContinue
}

# ==============================================================================
# Step 2: Stop micro-ROS agent in WSL2
# ==============================================================================
Write-Host "  [2/4] Stopping micro-ROS agent..." -ForegroundColor Yellow
wsl -d $WslDistro -e pkill -f micro_ros_agent 2>$null
Start-Sleep -Milliseconds 500
Write-Host "  Agent stopped" -ForegroundColor Green

# ==============================================================================
# Step 3: Stop ROS 2 nodes
# ==============================================================================
Write-Host "  [3/4] Stopping ROS 2 nodes..." -ForegroundColor Yellow
wsl -d $WslDistro -e pkill -f "ros2 launch" 2>$null
wsl -d $WslDistro -e pkill -f "ros2 run" 2>$null
wsl -d $WslDistro -e pkill -f "smorphi" 2>$null
Start-Sleep -Milliseconds 500
Write-Host "  ROS 2 nodes stopped" -ForegroundColor Green

# ==============================================================================
# Step 4: Verify cleanup
# ==============================================================================
Write-Host "  [4/4] Verifying cleanup..." -ForegroundColor Yellow

# Check for remaining relay processes
$remaining = Get-Process python -ErrorAction SilentlyContinue | Where-Object {
    try { $_.CommandLine -like "*udp_relay*" } catch { $false }
}
if ($remaining) {
    Write-Host "  WARNING: $($remaining.Count) relay process(es) still running!" -ForegroundColor Red
    $remaining | ForEach-Object { Write-Host "    PID $($_.Id)" -ForegroundColor Red }
} else {
    Write-Host "  No relay processes remaining" -ForegroundColor Green
}

# Check PID file removed
if (Test-Path $PidFile) {
    Write-Host "  WARNING: PID file still exists at $PidFile" -ForegroundColor Red
} else {
    Write-Host "  PID file cleaned up" -ForegroundColor Green
}

Write-Host "`n=== Teardown complete ===" -ForegroundColor Cyan
