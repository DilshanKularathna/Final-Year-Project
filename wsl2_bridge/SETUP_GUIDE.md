# WSL2 + ROS 2 Humble + Smorphi Single micro-ROS - Complete Setup Guide

> Target: MSI Bravo 15 B5DD (Windows 10 Home Build 19045, 42.3 GB free on C:, AMD Ryzen 5 5600H, Radeon RX 5500M 4 GB, existing miniconda3)
> Goal: Run deshan0/smorphi_single_microros (ROS 2 Humble + Gazebo Fortress + micro-ROS agent) on WSL2 Ubuntu 22.04 with UDP relay, plus 4-stage overhead vision pipeline.
> Risk level: Zero risk to Windows drive (no partition changes, no dual-boot, no external SSD).
> Commitment: WSL2 is the only path. No fallback, no dual-boot, no external SSD. Burn the boats.

## 1. Pre-Flight Checks

Run these in PowerShell before starting:

    # 1a. Check Windows build (need >= 19041 for WSL2)
    $os = Get-CimInstance Win32_OperatingSystem
    Write-Host "Windows: $($os.Caption) Build $($os.BuildNumber)"
    if ([int]$os.BuildNumber -lt 19041) { Write-Host "WARNING: WSL2 may not be supported" -ForegroundColor Red }

    # 1b. Check free space on C:
    $vol = Get-Volume -DriveLetter C
    $freeGB = [math]::Round($vol.SizeRemaining / 1GB, 1)
    Write-Host "Free on C: ${freeGB} GB"
    if ($freeGB -lt 25) { Write-Host "WARNING: Need at least 25 GB free" -ForegroundColor Red }

    # 1c. Check virtualization in BIOS
    $cpu = Get-CimInstance Win32_Processor | Select-Object -First 1
    Write-Host "Virtualization firmware: $($cpu.VirtualizationFirmwareEnabled)"

    # 1d. Check PlatformIO
    $pio = "C:\Users\User\miniconda3\Scripts\pio.exe"
    if (Test-Path $pio) { Write-Host "PlatformIO: $pio" -ForegroundColor Green } else { Write-Host "PlatformIO NOT FOUND" -ForegroundColor Red }

    # 1e. Check Python
    $py = "C:\Users\User\miniconda3\python.exe"
    if (Test-Path $py) { Write-Host "Python: $py" -ForegroundColor Green } else { Write-Host "Python NOT FOUND" -ForegroundColor Red }

    # 1f. Check Wi-Fi IP
    $ip = (Get-NetIPAddress -AddressFamily IPv4 | Where-Object { $_.InterfaceAlias -eq "Wi-Fi" -and $_.IPAddress -match '^192\.168\.' }) | Select-Object -First 1 | ForEach-Object { $_.IPAddress }
    Write-Host "Wi-Fi IP: $ip (use this in secrets.h with commas)"

## 2. Phase 1: Cap WSL2 Storage and Memory

Disk note: 42.3 GB free on C: will fill fast. Ubuntu 22.04 + ros-humble-desktop + micro_ros_setup + smorphi_ws + ros-humble-ros-gz can eat 20-30 GB inside ext4.vhdx. Trim bloat: run `sudo apt clean` after big installs, delete `~/microros_ws/build` and `~/microros_ws/log` if incremental rebuilds aren't needed, and defer `ros-humble-ros-gz` until after 1-robot hardware works. Note: `.wslconfig` caps RAM/CPU/swap, NOT ext4.vhdx disk growth.

Why: WSL2 ext4.vhdx expands automatically and does not shrink on its own.
When: Before installing Ubuntu 22.04 in WSL2.

    # Create .wslconfig
    @'
    [wsl2]
    memory=6GB
    processors=6
    swap=2GB
    autoMemoryReclaim=gradual
    '@ | Out-File -FilePath "$env:USERPROFILE\.wslconfig" -Encoding ascii -Force

    # Update WSL to latest (ensure modern .wslconfig keys honored on Win 10 Build 19045)
    wsl --update

    # Set WSL2 as default version
    wsl --set-default-version 2

    # Verify
    wsl --status

Contingency: If wsl --set-default-version 2 fails, run DISM commands and reboot.

## 3. Phase 2: Install Ubuntu 22.04 and Isolate Conda

Why: Conda numpy/OpenCV/shared-library ABIs collide with colcon, cv_bridge, and system rclpy.
When: Immediately after .wslconfig is in place. Never run conda activate inside ROS 2 terminals.

### Step 2.1: Install Ubuntu 22.04

    wsl --install -d Ubuntu-22.04

Reboot if prompted.

### Step 2.2: Verify WSL2 (not WSL1)

    wsl.exe -l -v
    # Should show: Ubuntu-22.04  Running  2

### Step 2.2b: Prevent Windows PATH Leakage (optional but recommended)

    # In WSL2, disable Windows PATH appending to prevent miniconda3/Windows tools leaking
    sudo tee /etc/wsl.conf > /dev/null <<'EOF'
    [interop]
    appendWindowsPath = false
    EOF
    # Note: this breaks calling .exe helpers directly from Bash; use full paths if needed.
    # Restart WSL2 after: wsl --shutdown

### Step 2.3: Install ROS 2 Humble

    sudo apt update && sudo apt upgrade -y
    sudo apt install -y software-properties-common
    sudo add-apt-repository universe -y
    sudo apt update
    sudo apt install -y curl
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt update
    sudo apt install -y ros-humble-desktop
    sudo apt install -y python3-colcon-common-extensions python3-rosdep python3-pip
    sudo rosdep init 2>/dev/null; rosdep update

### Step 2.4: Verify Conda Isolation

    source /opt/ros/humble/setup.bash
    which ros2          # Expected: /opt/ros/humble/bin/ros2
    python3 --version   # Expected: Python 3.10.x
    python3 -c "import cv_bridge; print(cv_bridge.__file__)"  # Expected: /opt/ros/humble/...
    env | grep -i conda # Expected: (empty)
    python3 -c "import numpy; print(numpy.__file__)"  # Expected: /usr/lib/python3/dist-packages/...

### Step 2.5: Lock Shell Hygiene

    cat <<'EOF' >> ~/.bashrc
    if [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi
    EOF
    grep -i conda ~/.bashrc ~/.profile 2>/dev/null  # Expected: (empty)

## 4. Phase 3: Build micro-ROS Agent and Workspace

### Step 3.1: Build micro-ROS Agent

    mkdir -p ~/microros_ws/src && cd ~/microros_ws
    git clone -b humble https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
    source /opt/ros/humble/setup.bash
    rosdep install --from-paths src --ignore-src -y
    colcon build && source install/local_setup.bash
    ros2 run micro_ros_setup create_agent_ws.sh
    ros2 run micro_ros_setup build_agent.sh

### Step 3.2: Clone and Build smorphi_single_microros

    mkdir -p ~/smorphi_ws/src && cd ~/smorphi_ws/src
    git clone https://github.com/deshan0/smorphi_single_microros.git
    cd ~/smorphi_ws
    source /opt/ros/humble/setup.bash
    source ~/microros_ws/install/local_setup.bash
    colcon build --symlink-install

### Step 3.3: Add Workspace Overlay to bashrc

    cat <<'EOF' >> ~/.bashrc
    if [ -f ~/microros_ws/install/local_setup.bash ]; then source ~/microros_ws/install/local_setup.bash; fi
    if [ -f ~/smorphi_ws/install/setup.bash ]; then source ~/smorphi_ws/install/setup.bash; fi
    EOF

## 5. Phase 4: PlatformIO and Vision Isolation

### Step 4.1: PlatformIO (Windows Side)

    & "C:\Users\User\miniconda3\Scripts\pio.exe" --version
    & "C:\Users\User\miniconda3\Scripts\pio.exe" platform show espressif32
    # Should show 6.9.0

### Step 4.1b: Firewall Profile Warning

    # Hotspots often assign Public profile, not Private. If relay fails:
    Get-NetConnectionProfile | Select-Object Name, NetworkCategory
    # If Public, either change profile to Private or create rule for both:
    # New-NetFirewallRule -DisplayName "microROS-UDP-8888-Public" -Direction Inbound -Protocol UDP -LocalPort 8888 -Action Allow -Profile Public

### Step 4.2: Configure secrets.h

    $ip = (Get-NetIPAddress -AddressFamily IPv4 | Where-Object { $_.InterfaceAlias -eq "Wi-Fi" -and $_.IPAddress -match '^192\.168\.' }) | Select-Object -First 1 | ForEach-Object { $_.IPAddress }
    Write-Host "Use this IP in secrets.h: $ip"

Edit firmware/smorphi_microros/include/secrets.h:
    #define WIFI_SSID      "your-ssid"
    #define WIFI_PASSWORD  "your-password"
    #define AGENT_IP       192, 168, 32, 146   // Windows Wi-Fi IP with COMMAS
    #define AGENT_PORT     8888

CRITICAL: Use Windows Wi-Fi IP (192.168.32.146), NOT WSL2 IP.
DHCP WARNING: 192.168.32.x looks like a hotspot/subnet lease. Reserve a static DHCP lease for your laptop MAC on your 2.4 GHz router so you don't have to re-flash robots when the IP shifts. If the IP changes, update secrets.h and re-flash.

### Step 4.3: Vision Worker Isolation

The 4-stage vision pipeline runs as a separate process from ROS 2.
ROCm feasibility on RX 5500M: test with python3 -c "import onnxruntime; print(onnxruntime.get_available_providers())"
Fallback chain: ROCm is a confirmed blocker on RX 5500M (gfx1012, RDNA 1) — skip testing entirely. Go straight to Windows-side DirectML (out-of-process over IPC via UDP/ZMQ into ROS 2, NOT in-process). Run yolo26s-pose.onnx and yolo26s.onnx on Windows using onnxruntime-directml (uses 4 GB VRAM cleanly), then send compact detections into WSL2. Keep obstacle detector at every 3-5 frames for 4 GB VRAM.

## 6. Phase 5: UDP Relay, Starter and Teardown

Files in wsl2_bridge/:
- udp_relay.py: Per-robot UDP socket mapping, forwards to WSL2
- start_robot_session.ps1: Automates IP resolution, firewall, relay, ROS 2 launch
- stop_robot_session.ps1: Clean teardown

Usage:
    cd C:\Users\User\Documents\FYP\Codes\Final-Year-Project\wsl2_bridge
    .\start_robot_session.ps1
    .\stop_robot_session.ps1

## 7. Phase 6: Vision Pipeline Integration

### 7.1 Four-Stage Pipeline

Stage 1: Overhead camera -> cv2.undistort -> rectified frame
Stage 2 (parallel, same timestamp):
  - ArUco -> H_robot -> robot pose (x,y,yaw) at tag height
  - yolo26s-pose.onnx -> H_floor -> worker state (x,y,v,s,d,o,g) on z=0
  - yolo26s.onnx every 3-5 frames -> obstacle filter
Stage 3: Activity space A_h(t), Mamdani fuzzy (r_h >= 0.6), T1 responder, T2 occupancy
Stage 4: 0.1m A* grid (0.4s replan) -> /robotN/cmd_vel, /goal_pose

### 7.2 WSL2-Specific Changes

1. Decouple GPU inference from ROS nodes
2. Camera ingestion - prefer RTSP/IP camera
3. tf2 homography rigor - separate floor_plane and tag_plane transforms
4. 0.4s loop isolation - MultiThreadedExecutor
5. Python/Conda hygiene - system Python for ROS 2

## 8. Phase 7: Order of Operations and Rollback

1. Pre-flight checks
2. Phase 1: Cap WSL2 storage
3. Phase 2: Install Ubuntu 22.04 + ROS 2 Humble
4. Phase 3: Build micro-ROS agent + workspace
5. Phase 4: Verify PlatformIO + configure secrets.h
6. Phase 5: Test 1-robot relay + /real/odom at ~19 Hz
7. Phase 5: Test OTA from Windows
8. Phase 5: Install ros-humble-ros-gz
9. Phase 6: Isolated vision IPC + tf2 + 0.4s A* timing
10. Phase 6: Multi-robot + Gazebo
11. Phase 6: Full vision pipeline

Tuning / escalation triggers (stay inside WSL2 + Windows IPC): UDP packet loss >5% (tune QoS/relay), odom latency >100ms (re-verify secrets.h IP), A* loop >0.5s (profile MultiThreadedExecutor), Gazebo FPS <15 (tune rendering), ROCm fails 3x (switch vision worker to CPU/DirectML IPC), multi-robot collisions (re-tune clearance)

## 9. Contingency Matrix

There is no contingency. WSL2 is the only path. If a step fails, fix it in place — do not switch to dual-boot, external SSD, or any alternative. Every problem has a fix within WSL2:

| Problem | Fix (in-place, no fallback) |
| :--- | :--- |
| wsl --install fails | DISM commands + reboot, retry |
| Ubuntu defaults to WSL1 | wsl --set-version Ubuntu-22.04 2 |
| which ros2 shows Conda path | Remove Conda blocks from bashrc, re-source |
| python3 shows 3.11+ | apt install python3.10, update alternatives |
| colcon build ABI errors | PYTHONPATH="" colcon build |
| micro_ros_agent missing symbols | Rebuild with source /opt/ros/humble/setup.bash first |
| ESP32 doesn't connect | Change secrets.h to Windows IP (192, 168, 32, 146) |
| ESP32 on 5GHz | Connect to 2.4GHz network |
| Relay orphaned | Use PID file (already in scripts) |
| Firewall blocks UDP 8888 | Starter creates rule on Private profile |
| WSL2 IP changed | Starter fetches fresh IP |
| Gazebo slow on WSLg | Accept good-enough, tune rendering |
| ROCm not available | CPU fallback or Windows-side DirectML helper (IPC via ROS 2 topic, not inside WSL2 process) |
| ONNX OOM on 4GB VRAM | Run obstacle filter every 3-5 frames |
| Vision latency breaks 0.4s loop | MultiThreadedExecutor, separate process |

## 10. Verification Checklist

### Hardware and Network
- Windows 10 Build >= 19041
- At least 25 GB free on C:
- Virtualization enabled in BIOS
- PlatformIO at C:\Users\User\miniconda3\Scripts\pio.exe
- Python at C:\Users\User\miniconda3\python.exe
- Wi-Fi IP known: 192.168.32.146 (2.4 GHz)

### WSL2 and ROS 2
- WSL2 default version set to 2
- Ubuntu 22.04 installed and running
- wsl -l -v shows version 2
- ROS 2 Humble installed
- Python 3.10.x
- cv_bridge importable
- No Conda in env output
- numpy from /usr/lib/python3/dist-packages/
- micro-ROS agent built and runs
- smorphi_single_microros cloned and built
- Workspace overlay sourced in ~/.bashrc

### PlatformIO and Firmware
- pio --version works
- espressif32 platform is 6.9.0
- secrets.h configured with Windows Wi-Fi IP (commas)
- First USB flash successful
- Serial monitor shows Agent connected

### UDP Relay and Real Robot
- Starter script runs without errors
- WSL2 IP resolved correctly
- Firewall rule created on Private profile
- UDP relay starts (PID file created)
- /real/odom updates at ~19 Hz
- Teardown script cleans up all processes
- No orphaned relay processes after teardown
- PID file removed after teardown

### OTA
- OTA succeeds via firmware/update_wifi.sh (or pio run -e robot1_ota --target upload if using PlatformIO OTA)
- Robot receives firmware update over Wi-Fi

### Vision (when ready)
- Camera type, resolution, FPS identified
- ROCm availability tested on RX 5500M
- Camera calibration done
- tf2 transforms published
- Frame synchronization tested
- End-to-end latency < 0.4 s
- Vision node death fallback tested

### Gazebo (when ready)
- ros-humble-ros-gz installed
- sim.launch.py runs good enough
- Gazebo FPS acceptable (>= 15)

Last updated: 2026-12-25
