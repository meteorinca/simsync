# ESP32-S3 Pot Noise Analyzer (No WiFi / No Bluetooth) — Direct ADC vs Arduino Bridge

An ESP-IDF (`idf.py`) benchmark & EMI diagnostic tool for comparing:
1. **Direct ESP32-S3 ADC1** (72 kSPS GDMA, 24x outlier-trimmed + eFuse curve-fitting calibration, WiFi & Bluetooth completely compiled out)
2. **Arduino Uno/Nano 5V Ratiometric Pot Bridge** (`../arduino_ultra_pot_bridge/arduino_ultra_pot_bridge.ino`) streaming 12-bit 25%-trimmed samples over 500,000 baud hardware UART with CRC-16/CCITT-FALSE.

All tests drive your IBT-2 (BTS7960) motors at 20 kHz center-aligned MCPWM with a safe hard-capped PWM (default `50/255`, matching `pot_noise_analyzer.ino`). **Disconnect pots from the motor arms** so pots stay stationary while motors run.

---

## Electrical Safety (READ FIRST!)

- **ESP32-S3 pins are strictly 3.3V MAX — NOT 5V tolerant!**
- When testing **Direct ESP32-S3 ADC1**, power pots from **ESP32-S3 `3V3` and `GND`** — NEVER 5V!
- When testing **Arduino Bridge**, power pots from **Arduino `5V` and `GND`** (true ratiometric AVcc), and **NEVER wire Arduino `D1 (TX)` directly to ESP32-S3 `GPIO18` without the 1kΩ/2kΩ divider or optocoupler!**
- Supply IBT-2 logic `VCC` from ESP32-S3 `3V3` (74HC244 input buffer works cleanly at 3.3V).

---

## Wiring & Best Connection Choice (TX/RX vs Opto-Isolated UART vs SPI/I2C)

### Why Unidirectional 500 kbps CRC-16 UART is the Cleanest Protocol
- **Beats I2C:** I2C is open-drain, sensitive to bus capacitance and motor EMI, and prone to bus lockups.
- **Beats SPI:** SPI needs 4 wires + a continuous high-speed clock line that radiates EMI and requires 3–4 level-shifter channels.
- **UART @ 500,000 baud** has **0.0% baud error** on a 16 MHz ATmega328P, sends a 12-byte frame in just **240 µs** (deterministic 1000 Hz), has **zero clock wire**, and rejects any corrupted frame via **CRC-16/CCITT-FALSE** + rolling sequence counter.

### Connection Option A — Clean Direct Wired UART (2 Resistors)
```
Arduino D1 (TX) ---> [ 1 kΩ ] --+--> ESP32-S3 GPIO18 (RX)
                                |
                             [ 2 kΩ ]
                                |
Arduino GND --------------------+--> ESP32-S3 GND  (twisted pair with TX)
```
- Pots: Outer pins to Arduino `5V` & `GND`; wipers to `A0` (M1), `A1` (M2), `A2` (M3).
- Add a **100 nF (0.1 µF) ceramic capacitor** from each wiper (`A0`, `A1`, `A2`) to Arduino `GND` right at the Arduino pins.

### Connection Option B — ULTIMATE Galvanic Isolation (Zero Ground Loop, Same Firmware!)
If 24V motor currents cause DC mean shifts (ground bounce), insert a **6N137** (or **H11L1** / **ADuM1201**) high-speed optocoupler/isolator between Arduino `D1 (TX)` and ESP32-S3 `GPIO18 (RX)`:
- Power Arduino from its own isolated 5V USB charger/supply.
- **Do NOT connect Arduino GND to ESP32-S3 / motor GND.**
- Zero firmware changes — uses the exact same `arduino_ultra_pot_bridge.ino` and `esp32s3_pot_analyzer`!

---

## Default Pinout (Matches `esp32s3-motion` & `safemotion`)

| Signal | M1 | M2 | M3 | Notes |
| :--- | :---: | :---: | :---: | :--- |
| **IBT-2 RPWM** | GPIO 10 | GPIO 13 | GPIO 39 | 20 kHz center-aligned MCPWM |
| **IBT-2 LPWM** | GPIO 11 | GPIO 14 | GPIO 40 | 20 kHz center-aligned MCPWM |
| **IBT-2 EN (R_EN+L_EN)** | GPIO 12 | GPIO 21 | GPIO 41 | Pulled LOW on boot |
| **Direct Pot (ADC1, 3.3V!)** | GPIO 4 (`CH3`) | GPIO 5 (`CH4`) | GPIO 6 (`CH5`) | 72 kSPS GDMA + 24x trimmed |
| **Arduino UART RX** | GPIO 18 | — | — | 500,000 baud, 1k/2k divider |

Change any pin anytime via `idf.py menuconfig` → **ESP32-S3 Pot Noise Analyzer**.

---

## Build, Flash & Run

1. **Flash the Arduino** with `../arduino_ultra_pot_bridge/arduino_ultra_pot_bridge.ino` (unplug `D1 TX` wire while uploading, then reconnect).
2. **Build & Flash the ESP32-S3** (plugged into the **Native USB** port):
   ```powershell
   .\flash.ps1 -Monitor
   ```
   *(Or manually from an ESP-IDF shell: `idf.py set-target esp32s3`, `idf.py build flash monitor`.)*
3. **Run the A/B Benchmark** in the monitor:
   - `live` — Verify pot readings & Arduino link Hz/CRC before running motors (`s` to stop)
   - `analyze direct` — Run 5-second motor EMI test on Direct ESP32-S3 ADC1
   - `analyze arduino` — Run 5-second motor EMI test on Arduino 5V Bridge
   - `compare` — Print the side-by-side Head-to-Head A/B table (even if you moved your 3 pots between runs!)
   - `analyze both` — Run both simultaneously if you have pots on both
   - `pwm 50` — Change test PWM (hard-capped at `80/255`)
   - `s` / `stop` — Instant motor kill / abort anytime
