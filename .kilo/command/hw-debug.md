---
description: Rapid electrical + firmware + serial/MuJoCo fault isolation
agent: code
model: kilo-auto/free
skills:
  - electrical-hardware-engineer
  - embedded-firmware-rtos
  - mujoco-sim-physics
  - adversarial-verification-gate
---

# /hw-debug — Rapid Electrical + Firmware + Serial/MuJoCo Fault Isolation

Diagnose and isolate faults across electrical, firmware, serial comms, and MuJoCo simulation. Always check power/pinout/boot-strapping traps first.

## Step 1: Power & Pinout Triage (MANDATORY first)
Apply `electrical-hardware-engineer` skill:
- Check 3.3V vs 5V logic-level safety at every interface
- Verify common ground integrity (single star ground point)
- Confirm motor stall/inrush current margins (H-bridge rated 2× stall)
- Check LiPo battery brownout protection (UVLO at 3.0V/cell)
- Verify EMI decoupling near PWM H-bridges (0.1 µF ceramic + 10 µF electrolytic)

## Step 2: Pinout & Boot-Strapping Audit (MANDATORY)
Reproduce pinout table and verify strapping pins:

| GPIO | Function | Pull State | Boot-Strapping Safe? |
|------|----------|------------|----------------------|
| GPIO 0 | — | — | NO (HIGH at boot) |
| GPIO 2 | — | — | NO (HIGH at boot) |
| GPIO 12 | — | — | NO (LOW at boot) |
| GPIO 15 | — | — | NO (LOW at boot) |
| ADC1 pins | — | — | YES (safe with Wi-Fi) |
| ADC2 pins | — | — | NO (Wi-Fi conflict) |

- Confirm strapping pins (0, 2, 12, 15) not driven by peripherals during boot
- Confirm ADC2 not used when Wi-Fi active

## Step 3: Decode Backtraces
- Capture ESP32 panic/backtrace output from serial monitor
- Identify faulting task, PC, and corrupted register
- Map backtrace to source line via `pio device monitor` + `addr2line`
- Check for `malloc`/`new`/`String` in ISRs or FreeRTOS loops (violates embedded-firmware-rtos skill)

## Step 4: Verify Build (MANDATORY)
Apply `embedded-firmware-rtos` skill:
```
pio run                          # 0 errors, 0 warnings
pio test                         # all tests pass (if present)
```
Fix all warnings before proceeding.

## Step 5: MuJoCo Simulation Fault Check (if sim-related)
Apply `mujoco-sim-physics` skill:
```
py -3.13 main.py --duration 60 --seed 7 --allocator auction
```
- Confirm zero NaN states
- Confirm zero penetration explosions
- Confirm matches reference_metrics.json exactly

## Step 6: Cross-Domain Audit (MANDATORY)
Run `@robotics-review` on all modified files to check:
- Serial/Wi-Fi packet structs match sim message fields byte-for-byte
- Safety-stop latency ≤ 200 ms (watchdog) / ≤ 500 ms (Pi pose loss)
- No edge-case race conditions in fault path

## Usage
```
/hw-debug "ESP32 robot2 motors not moving after comms resume"
/hw-debug "MuJoCo robot penetration explosion at t=45s"
/hw-debug "Serial garbled between Pi and ESP32 robot1"
```
