# SafeMotion — Hybrid Arduino Pot Bridge + ESP32-S3 Safety-First Motion Stack

A brand-new, safety-first 2DOF/3DOF motion simulator stack designed from the ground up to eliminate wrong-way runaways, limit over-travel, and motor vibration:

- **Arduino Uno R3 (`arduino-pot-bridge/`)**: Dedicated **ONLY** to reading the analog potentiometers (clean 5V ratiometric AVR ADC, 6x outlier-trimmed oversampling -> native 0..4092 12-bit range) and streaming them at **1000 Hz over wired UART** with CRC-16 to the ESP32-S3.
- **ESP32-S3 (`esp32s3-firmware/`)**: Native ESP-IDF v5.5.4 dual-core controller driving all **IBT-2 H-bridges** (20 kHz center-aligned MCPWM), monitoring **dual limit switches on both sides of every motor**, enforcing **hardware-layer directional interlocks**, running **wrong-way / runaway / stall / pot-link-timeout watchdogs**, executing the **1 kHz Core 1 FPU PD + Butterworth LPF + Derivative HPF loop**, and talking to the PC over **Native USB-C**.
- **Go Webapp (`host/`)**: Dirt Rally 2.0 UDP (`extradata=3`, port 20777) classical washout engine + live HTML5 oscilloscope + **5-Phase Super-Slow Methodical Auto-Calibration Engine**.

---

## Multi-Layer Safety Guarantees

1. **Hardware Directional Limit Interlock**: If a motor's `MIN` or `MAX` limit switch triggers, `mcpwm_drive_set()` physically blocks any PWM in that direction. If both switches trigger simultaneously (broken NC wire), all motors hard-stop.
2. **Automatic Polarity Detection + Wrong-Way Runaway Guard**: Phase 1 of auto-calibration automatically detects inverted motor/pot wiring using ultra-low PWM before closed-loop PD ever engages. During closed-loop operation, Core 1 continuously verifies the pot moves *toward* the commanded direction — if it moves >25 counts the wrong way, all motors cut instantly (`WRONG_WAY_RUNAWAY_STOP`).
3. **20 ms Arduino Pot Link Watchdog + Rail Detection**: If the wired UART stream from the Arduino drops for >20 ms or a pot wire opens/shorts to rail, all motors cut instantly.
4. **1.5 s Host Heartbeat Watchdog + Physical E-Stop + Spacebar E-Stop**: Instant cut from hardware button, UI button, or pressing `Space`/`Esc`.

---

## 5-Phase Super-Slow Methodical Auto-Calibration

1. **Phase 0 — Pre-Flight Safety Check (Zero Motion)**: Verifies Arduino 1 kHz pot link, CRC health, limit switch sanity, and baseline stationary noise floor. Gently backs off if already resting on a limit switch.
2. **Phase 1 — Ultra-Slow Breakaway & Polarity Discovery**: Ramps tiny PWM pulses (starting at 2.8%, capped at 18%) until the motor barely moves, measuring exact stiction (`pwm_min`) and automatically setting `InvertDir` if wired backward.
3. **Phase 2 — Super-Slow Limit Switch Homing (Both Sides)**: Crawls gently toward the `MIN` limit switch, records `hard_min_pot`, backs off cleanly, crawls gently to `MAX`, records `hard_max_pot`, backs off, computes generous safety margins (`soft_min` / `soft_max` / `center`), and smoothly ramps to center.
4. **Phase 3 — Noise Analysis & LPF / HPF Auto-Selection**: Selects 2nd-order Butterworth feedback LPF, derivative smoothing LPF, derivative HPF, and rest deadzone matched to your measured noise floor.
5. **Phase 4 & 5 — Progressive PD Self-Calibration & Verification**: Incrementally sweeps `Kp` and `Kd` with safe inner steps around center, measuring rise time, overshoot, position vibration RMS, and PWM chatter — automatically tightening LPF/HPF if chatter appears — then runs a smooth sine verification and saves all calibrated parameters to ESP32-S3 NVS!

---

## Quick Start

### 1. Build & Test the Go Webapp (Windows + Omarchy/Arch Linux — Try `--sim` Mode First!)
```powershell
cd safemotion
.\build_host.ps1        # Builds BOTH safemotion.exe (Windows) and safemotion (Linux)

# Test the entire UI & 5-phase auto-calibration in software first (no hardware needed!):
.\safemotion.exe --sim
```
On **Omarchy / Arch Linux**:
```bash
cd safemotion
./build_host.sh         # Or use the pre-built ./safemotion binary from build_host.ps1
chmod +x ./safemotion
./safemotion --sim      # Virtual simulator mode
./safemotion            # Real ESP32-S3 hardware (/dev/ttyACM0; ensure user is in 'uucp' group: sudo usermod -aG uucp $USER)
```
Open **`http://127.0.0.1:7090`** and click **Start Auto-Calibration** to watch it auto-detect inverted Motor 2 polarity, home both limit switches, tune LPF/HPF & PD without vibration, and verify!

### 2. Flash Arduino Uno & ESP32-S3
1. Open `arduino-pot-bridge/arduino_pot_bridge.ino` in Arduino IDE and upload to your Arduino Uno R3.
2. Wire Arduino -> 1k/2k divider -> ESP32-S3, IBT-2s, and dual NC limit switches per [`WIRING_GUIDE.md`](WIRING_GUIDE.md).
3. Flash ESP32-S3 over Native USB-C:
   ```powershell
   .\flash_esp32s3.ps1
   ```
4. Launch with real hardware:
   ```powershell
   .\safemotion.exe
   ```
