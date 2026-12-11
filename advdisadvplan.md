# 2DOF Seat Mover — Controller Plan: Pros & Cons

**Rig:** 2× 75 RPM 250 W wheelchair motors, 2× IBT-2 (BTS7960), 2× cheap 10k single-turn pots, good PSU, Dirt Rally over UDP (wired PC).
**Goal:** Cheap, reliable, easy to swap a dead IBT-2 or pot. Simplest wins.

---

## The short answer

**Use only the Arduino over USB (SMC3_IBT2 sketch you already have), and leave the ESP32-S3 out.**
A 75 RPM gearmotor reacts in tens of milliseconds. It can't use anything above roughly 10–20 Hz of motion.
An Uno samples at about 1 kHz with 10-bit resolution, which gives about 0.3° per count on a single-turn pot. That's far beyond what this rig can turn into motion.
The pot jitter you see almost always comes from **wiring and grounding**, not the ADC. Moving to a different microcontroller doesn't fix wiring.

---

## Plan A — Arduino only, USB to the game PC ✅ RECOMMENDED

`Dirt Rally UDP → SimTools / SimHub / simsync → USB → Uno (SMC3) → 2× IBT-2 + 2× pots`

**Advantages**
- One board and one cable. Very little can break.
- It's the standard community setup: SMC3, SimTools/SimHub, and IBT-2 have years of xsimulator.net tuning advice behind them.
- 5V ratiometric pots on the Uno ADC are naturally steady, and you already measured this with `pot_noise_analyzer.ino`.
- Cheap and quick to swap. A clone Uno costs about \$5–10 and an IBT-2 about \$8–12. Keep one spare of each plus a spare pot and you're covered.
- No level shifting, no 3.3V traps, no second firmware to maintain.

**Disadvantages**
- Uno PWM timers are a compromise (the existing sketch uses ~976 Hz, 8 kHz, and 31 kHz). You may hear motor whine, but it doesn't hurt motion quality.
- USB ground ties the PC to the motor ground. If the rig is grounded poorly, USB can drop out under load. A ferrite, short USB cable, and star ground fix this. A ~\$10 USB isolator fixes it for good.
- 10-bit ADC. That doesn't matter at this rig's speed.

---

## Plan B — Arduino feeds ESP32-S3, ESP32 drives motors

`PC → USB → ESP32-S3 (PID, 20 kHz MCPWM) ← UART ← Uno (pots only)`

**Advantages**
- Quiet 20 kHz PWM on both motors.
- Pots keep the clean 5V ratiometric Uno ADC.
- More headroom for fancy filtering, limit switches, and e-stop logic.

**Disadvantages**
- Two boards, two firmwares, a level-shift divider, and a UART link. Each one is another way to fail.
- Debugging gets harder: is it the pot, the Uno, the link, the ESP, or the IBT-2?
- Custom firmware means none of the SMC3/SimTools community support applies directly.
- The motion improvement is basically nothing for 75 RPM wheelchair motors.

---

## Plan C — ESP32-S3 only (pots on ESP32 ADC)

**Advantages**
- One board, 20 kHz PWM, plenty of CPU.

**Disadvantages**
- The ESP32 ADC is noticeably noisier and less linear than the AVR ADC. You saw about 26 counts of jitter before heavy oversampling.
- Everything is 3.3V. One 5V slip kills a pin or the board.
- Custom firmware only, with no SMC3 ecosystem.
- It mostly reproduces what the Uno already does, with more fuss.

---

## Comparison

| | A: Uno only | B: Uno + ESP32 | C: ESP32 only |
|---|---|---|---|
| Parts / cost | Lowest | Highest | Low |
| Failure points | Fewest | Most | Medium |
| Pot signal quality | Good (5V ratiometric) | Good | Worst |
| PWM whine | Some | None | None |
| Easy swap / community help | Best | Poor | Poor |
| Real motion benefit on this rig | — | ~None | ~None |

---

## Spend the effort here instead (cheap, high impact)

1. **Wiring**
   - Twist the 3 pot wires together, or use shielded cable with the shield grounded at the Arduino end only.
   - Route pot wires away from motor leads.
2. **Filtering at the Uno pins**
   - 100 nF ceramic capacitor from each wiper to GND, at the Uno.
3. **Star ground**
   - Motor B− runs straight to the PSU −.
   - One thin logic GND wire runs from the PSU − to the Uno.
   - Isolate motor cases from the frame if they're grounded.
4. **USB link**
   - Ferrite on the USB cable, or a USB isolator if dropouts happen.
5. **Tuning**
   - SMC3: a small deadzone for gearbox backlash, moderate Kp, low Kd.
   - SimTools/SimHub: smooth the Dirt Rally gravel chatter, because the motors can't follow it anyway.
6. **Spares**
   - 1 Uno, 1 IBT-2, 2 pots, and use plugs/connectors so a swap takes 5 minutes.
7. **Upgrade only if pots wear out**
   - A Hall-effect angle sensor fits into the same 3-wire, 0–5V slot.

**When the ESP32 *would* be worth it:** much faster actuators (servo/ballscrew), more than 3 DOF, or wanting native wireless or a fancy safety layer. None of these apply here.
