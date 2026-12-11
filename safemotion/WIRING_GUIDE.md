# SafeMotion Hardware Wiring Guide (Arduino Uno Pot Bridge + ESP32-S3 + IBT-2 + Dual Limit Switches)

> **CRITICAL 5V -> 3.3V LEVEL-SHIFT WARNING — READ BEFORE WIRING!**
> The Arduino Uno R3 uses **5V logic** on `D1 (TX)`, while the ESP32-S3 `GPIO18 (RX)` is **3.3V MAX (NOT 5V tolerant!)**.
> You **MUST** wire a simple 2-resistor voltage divider (or 5V->3.3V logic level shifter) between Arduino `D1 (TX)` and ESP32-S3 `GPIO18 (RX)`:
> ```text
> Arduino Uno D1 (TX, 5V) ──[ 1 kΩ ]──┬──► ESP32-S3 GPIO 18 (RX, ~3.33V)
>                                     │
>                                 [ 2 kΩ ]
>                                     │
> Arduino Uno GND ────────────────────┴──► ESP32-S3 GND (Common Ground)
> ```
> - Power the Arduino Uno from USB (or 5V) and power all 3 potentiometers from the **Arduino Uno `5V` and `GND`** (so the AVR ADC stays 100% ratiometric and immune to rail sag).
> - Solder/wire a **100 nF (0.1 µF) ceramic capacitor** between each pot wiper (`A0`, `A1`, `A2`) and Arduino `GND`.

---

## 1. Arduino Uno R3 Wiring (Potentiometers ONLY)

| Signal | Arduino Uno Pin | Notes |
| :--- | :--- | :--- |
| **Motor 1 Pot Wiper** | **A0** | Add 100 nF cap to Arduino GND |
| **Motor 2 Pot Wiper** | **A1** | Add 100 nF cap to Arduino GND |
| **Motor 3 Pot Wiper** | **A2** | Optional (3DOF); tie to 2.5V or mid-pot if 2DOF |
| **Pot Outer Pins** | **5V** & **GND** | Clean ratiometric 5V reference |
| **Wired Pot Stream TX** | **D1 (TX)** | Via **1 kΩ / 2 kΩ voltage divider** -> ESP32-S3 **GPIO 18** |
| **Common Ground** | **GND** | Direct wire to ESP32-S3 **GND** |

> **Flashing tip**: Unplug the wire from Arduino `D1 (TX)` while uploading `arduino_pot_bridge.ino` over USB, then plug it back in. Once flashed, the onboard LED blinks at 2 Hz to confirm 1000 Hz CRC-16 streaming!

---

## 2. ESP32-S3 Wiring (IBT-2 Drivers + Dual Limit Switches + Hardware E-Stop + USB-C PC)

All pins are configurable via `idf.py menuconfig` -> `SafeMotion ESP32-S3 Controller`.

### A. IBT-2 (BTS7960) Motor Drivers (20 kHz Center-Aligned MCPWM)

| Signal | Motor 1 (Left) | Motor 2 (Right) | Motor 3 (Optional 3DOF) | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **RPWM** | **GPIO 10** | **GPIO 13** | **GPIO 39** | 20 kHz ultrasonic |
| **LPWM** | **GPIO 11** | **GPIO 14** | **GPIO 40** | 20 kHz ultrasonic |
| **R_EN + L_EN** (tied) | **GPIO 12** | **GPIO 21** | **GPIO 41** | Starts LOW on boot |
| **IBT-2 Logic VCC/GND** | `3V3` & `GND` | `3V3` & `GND` | `3V3` & `GND` | 74HC244 runs cleanly at 3.3V |
| **IBT-2 B+ / B-** | Fused `+24V` / `0V` | Fused `+24V` / `0V` | Fused `+24V` / `0V` | Heavy gauge, star ground |

### B. Dual Physical Limit Switches (BOTH Sides of Every Motor)

> **USE NORMALLY CLOSED (NC) WIRING TO GND (Default & Strongly Recommended)!**
> Wire each microswitch's **COM** terminal to `GND` and its **NC** terminal to the ESP32-S3 GPIO below.
> Why NC? Because if a switch is pressed **OR** a wire breaks / comes unplugged, the ESP32-S3 internal pull-up pulls the pin HIGH and **immediately stops motion in that direction** (fail-safe!).
> If both MIN and MAX switches open at the same time, the firmware latches `BOTH_LIMIT_SWITCHES_FAULT` and cuts all motors.

| Limit Switch | ESP32-S3 GPIO | Direction Blocked When Triggered |
| :--- | :--- | :--- |
| **Motor 1 MIN Switch** | **GPIO 4** | Blocks MIN direction (decreasing pot) |
| **Motor 1 MAX Switch** | **GPIO 5** | Blocks MAX direction (increasing pot) |
| **Motor 2 MIN Switch** | **GPIO 6** | Blocks MIN direction (decreasing pot) |
| **Motor 2 MAX Switch** | **GPIO 7** | Blocks MAX direction (increasing pot) |
| **Motor 3 MIN Switch** | **GPIO 15** | Blocks MIN direction (3DOF only) |
| **Motor 3 MAX Switch** | **GPIO 16** | Blocks MAX direction (3DOF only) |
| **Hardware E-Stop** | **GPIO 42** | NC mushroom button to GND -> nanosecond MCPWM hardware brake |

### C. PC Connection (Dirt Rally 2.0 UDP Computer)
- Connect the ESP32-S3's **native USB-C port** (labeled `USB` / `OTG`, GPIO19/20) to your Dirt Rally 2.0 PC.

---

## 3. Safe First-Time Power-Up Checklist (BEFORE Turning On 24V!)

1. **Keep 24V PSU OFF.**
2. Flash `arduino_pot_bridge.ino` to Arduino Uno and verify onboard LED blinks at 2 Hz.
3. Flash `esp32s3-firmware` to ESP32-S3 (`.\flash_esp32s3.ps1`).
4. Run `.\safemotion.exe` and open `http://127.0.0.1:7090`.
5. **Verify Arduino Pot Link**: Top bar must show `Arduino Pots: ~1000Hz | CRC err: 0 | 1ms` in green.
6. **Verify Every Limit Switch by Hand**: Press each of the 4 (or 6) limit switches with your finger and verify the exact matching `MIN SW: HIT` / `MAX SW: HIT` badge turns red in the webapp!
7. **Turn on 24V power** with your hand near the physical E-Stop (or keyboard `SPACEBAR`), keep the seat clear, and click **Start Auto-Calibration**!
