// =================================================================================================
// arduino_ultra_pot_bridge.ino — Ultimate Clean Analog Potentiometer Bridge (Arduino Uno/Nano -> ESP32-S3)
//
// Purpose:
//   Turns an Arduino Uno R3 / Nano (ATmega328P) into a dedicated, zero-PWM, ultra-low-noise
//   ratiometric 5V analog front-end for 3x feedback potentiometers, streaming 12-bit outlier-trimmed
//   readings to an ESP32-S3 over hardware UART at 500,000 baud with CRC-16/CCITT-FALSE integrity.
//
// Why this beats direct ESP32-S3 ADC:
//   1. True 5V ratiometric AVcc reference (supply drift cancels out 100% with 5V-powered pots).
//   2. Dedicated ATmega328P SAR ADC with ZERO motor PWM, ZERO WiFi/BT, and unused peripherals powered off.
//   3. Digital input buffers disabled on A0..A2 (DIDR0) to stop digital pin switching noise coupling.
//   4. Mux-settle dummy read + 8x oversampling with 25% trimmed mean (drops 2 lowest + 2 highest
//      samples, sums the middle 4 -> native 0..4092 12-bit output with double-spike impulse immunity).
//   5. Deterministic 1000 Hz binary framing with rolling sequence counter + CRC-16/CCITT-FALSE.
//   6. 100% wire-compatible with both esp32s3_pot_analyzer AND safemotion/esp32s3-firmware!
//
// =================================================================================================
// ELECTRICAL SAFETY & WIRING (READ CAREFULLY!)
// =================================================================================================
//   ESP32-S3 GPIO pins are STRICTLY 3.3V MAX (NOT 5V TOLERANT!).
//
//   OPTION A — Standard Clean Wired UART (2 resistors, zero extra ICs):
//     Arduino D1 (TX) ---> [ 1 kOhm ] ---> ESP32-S3 GPIO18 (RX) ---> [ 2 kOhm ] ---> GND
//     Arduino GND     -------------------> ESP32-S3 GND (use twisted pair with TX)
//     Pot outer pins  -------------------> Arduino 5V & Arduino GND (ratiometric!)
//     Pot wipers      -------------------> Arduino A0 (M1), A1 (M2), A2 (M3)
//     (Recommended)   100 nF ceramic cap from each wiper (A0, A1, A2) to Arduino GND right at board.
//
//   OPTION B — ULTIMATE Galvanic Isolation (Zero Ground Loop, exact same firmware!):
//     Insert a high-speed optocoupler (6N137 or H11L1) or digital isolator (ADuM1201 / ISO7721)
//     between Arduino D1 (TX) and ESP32-S3 GPIO18 (RX). Power Arduino from an isolated 5V supply
//     and DO NOT connect Arduino GND to ESP32-S3 / motor GND. Breaks 24V motor ground loops 100%!
//
//   NOTE ON UPLOADING:
//     Because D1 (TX) is shared with the Uno/Nano USB-serial chip, unplug the TX wire to the
//     ESP32-S3 while uploading this sketch from Arduino IDE, then reconnect it afterward.
//
// =================================================================================================
// BINARY FRAME FORMAT (12 bytes, Little-Endian, 500,000 baud 8N1 -> 240 us on wire)
// =================================================================================================
//   [0]      0xAA   Sync byte 0
//   [1]      0x55   Sync byte 1
//   [2]      seq    Rolling sequence counter (0..255, detects any dropped frame)
//   [3]      flags  Bit 0..2 = pot 0..2 valid (not pinned to GND/5V rail); Bit 7 = 1 (heartbeat)
//   [4..5]   pot0   uint16 LE (0..4092, Motor 1 / A0)
//   [6..7]   pot1   uint16 LE (0..4092, Motor 2 / A1)
//   [8..9]   pot2   uint16 LE (0..4092, Motor 3 / A2)
//   [10..11] crc16  uint16 LE CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over bytes [2..9]
// =================================================================================================

#include <Arduino.h>

// ---- Configuration ----
static const uint32_t UART_BAUD          = 500000UL; // 500 kbps (exact 0.0% baud error on 16 MHz AVR!)
static const uint32_t FRAME_PERIOD_US    = 1000UL;   // 1000 Hz deterministic frame rate
static const uint8_t  POT_PINS[3]        = { A0, A1, A2 };
static const bool     INVERT_POT[3]      = { false, false, false }; // Match your rig if M2 is inverted
static const uint8_t  SAMPLES_PER_CH     = 8;        // 8 reads -> drop 2 min & 2 max -> sum middle 4 (0..4092)
static const uint16_t RAIL_MIN_THRESHOLD = 12;       // <12 (~0.3%) suggests open/shorted GND wire
static const uint16_t RAIL_MAX_THRESHOLD = 4080;     // >4080 (~99.7%) suggests open/shorted 5V wire

static uint8_t  g_seq = 0;
static uint32_t g_nextTickUs = 0;
static uint16_t g_ledDivider = 0;

// Fast CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)
static uint16_t crc16_ccitt(const uint8_t *data, uint8_t len) {
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 0; i < len; ++i) {
    crc ^= ((uint16_t)data[i] << 8);
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 0x8000) {
        crc = (crc << 1) ^ 0x1021;
      } else {
        crc <<= 1;
      }
    }
  }
  return crc;
}

// Read one analog channel with:
//   - 1 dummy conversion after mux switch so the 14 pF S/H capacitor settles completely
//   - 8 consecutive conversions
//   - 25% trimmed sum: discards the 2 lowest AND 2 highest samples, summing the middle 4 (0..4092)
//     This completely rejects even double-hit impulse spikes from nearby motor switching!
static uint16_t readUltraCleanPot12(uint8_t pin, bool invert) {
  (void)analogRead(pin); // Mux settle dummy read

  uint16_t sum  = 0;
  uint16_t min1 = 1023, min2 = 1023;
  uint16_t max1 = 0,    max2 = 0;

  for (uint8_t i = 0; i < SAMPLES_PER_CH; ++i) {
    uint16_t v = (uint16_t)analogRead(pin);
    sum += v;

    if (v <= min1) {
      min2 = min1;
      min1 = v;
    } else if (v < min2) {
      min2 = v;
    }

    if (v >= max1) {
      max2 = max1;
      max1 = v;
    } else if (v > max2) {
      max2 = v;
    }
  }

  // Sum of middle 4 samples -> 0..4092 (4x 10-bit resolution, zero quantization loss)
  uint16_t val12 = (uint16_t)(sum - min1 - min2 - max1 - max2);
  if (invert) {
    val12 = (uint16_t)(4092U - val12);
  }
  return val12;
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  // Use default AVcc (5V) ratiometric reference — matches 5V-powered potentiometers
  analogReference(DEFAULT);

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega328PB__)
  // 1. Disable digital input buffers on A0, A1, A2 to eliminate digital pin noise coupling
  DIDR0 |= _BV(ADC0D) | _BV(ADC1D) | _BV(ADC2D);

  // 2. Power down unused internal peripherals (TWI, SPI, Timer1, Timer2) to reduce die noise
  //    Keep ADC, USART0, and Timer0 (micros) powered on.
  PRR |= _BV(PRTWI) | _BV(PRSPI) | _BV(PRTIM1) | _BV(PRTIM2);

  // 3. Set AVR ADC prescaler to 32 (16 MHz / 32 = 500 kHz ADC clock -> ~26 us/conversion).
  //    3 channels * (1 dummy + 8 reads) = 27 conversions * 26 us = ~702 us per 1000 us frame.
  ADCSRA = (ADCSRA & ~0x07) | 0x05; // ADPS2=1, ADPS1=0, ADPS0=1 -> prescaler 32
#elif defined(ADCSRA)
  ADCSRA = (ADCSRA & ~0x07) | 0x05;
#endif

  // Warm up ADC mux and S/H capacitor
  for (uint8_t ch = 0; ch < 3; ++ch) {
    pinMode(POT_PINS[ch], INPUT);
    (void)analogRead(POT_PINS[ch]);
  }

  // Note: 500,000 baud on a 16 MHz ATmega328P uses UBRR=3 (U2X=1) -> 0.0% exact baud error!
  Serial.begin(UART_BAUD);
  g_nextTickUs = micros() + FRAME_PERIOD_US;
}

void loop() {
  uint32_t now = micros();
  if ((int32_t)(now - g_nextTickUs) < 0) {
    return;
  }

  // Deterministic 1 kHz cadence without drift accumulation
  g_nextTickUs += FRAME_PERIOD_US;
  if ((int32_t)(now - g_nextTickUs) > (int32_t)(FRAME_PERIOD_US * 4UL)) {
    g_nextTickUs = now + FRAME_PERIOD_US;
  }

  uint16_t pots[3];
  uint8_t flags = 0x80; // Bit 7 = bridge alive heartbeat
  for (uint8_t ch = 0; ch < 3; ++ch) {
    pots[ch] = readUltraCleanPot12(POT_PINS[ch], INVERT_POT[ch]);
    if (pots[ch] >= RAIL_MIN_THRESHOLD && pots[ch] <= RAIL_MAX_THRESHOLD) {
      flags |= (1U << ch);
    }
  }

  uint8_t frame[12];
  frame[0] = 0xAA;
  frame[1] = 0x55;
  frame[2] = g_seq++;
  frame[3] = flags;
  frame[4] = (uint8_t)(pots[0] & 0xFF);
  frame[5] = (uint8_t)(pots[0] >> 8);
  frame[6] = (uint8_t)(pots[1] & 0xFF);
  frame[7] = (uint8_t)(pots[1] >> 8);
  frame[8] = (uint8_t)(pots[2] & 0xFF);
  frame[9] = (uint8_t)(pots[2] >> 8);

  uint16_t crc = crc16_ccitt(&frame[2], 8);
  frame[10] = (uint8_t)(crc & 0xFF);
  frame[11] = (uint8_t)(crc >> 8);

  // 12 bytes fit inside the 64-byte hardware UART TX buffer -> non-blocking!
  Serial.write(frame, sizeof(frame));

  // Blink onboard LED at 2 Hz as visual heartbeat (toggles every 250 ms)
  if (++g_ledDivider >= 250) {
    g_ledDivider = 0;
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }
}
