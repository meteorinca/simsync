// =================================================================================================
// arduino_pot_bridge.ino — Ultra-Clean Analog Potentiometer Bridge for Arduino Uno R3 -> ESP32-S3
//
// Purpose:
//   Uses the Arduino Uno's clean 5V ratiometric AVR 10-bit SAR ADC ONLY for potentiometer feedback.
//   All IBT-2 motor PWM, dual limit switches, safety interlocks, PD loop, and USB-C PC link live
//   on the ESP32-S3.
//
// Electrical Safety (CRITICAL!):
//   Arduino Uno TX (D1) is 5V logic; ESP32-S3 RX (GPIO18) is 3.3V max (NOT 5V tolerant!).
//   Connect Arduino D1 (TX) -> 1k ohm resistor -> ESP32-S3 GPIO18 (RX) -> 2k ohm resistor -> GND.
//   Connect Arduino GND directly to ESP32-S3 GND (common reference).
//   Power potentiometers from Arduino 5V & GND (ratiometric with AVcc!) with 100nF caps wiper->GND.
//
// Sampling & Noise Rejection:
//   - ADC prescaler = 32 (500 kHz ADC clock -> ~26 us per conversion, clean with <=10k pots)
//   - 6x oversampling per channel with min/max outlier rejection (drops highest & lowest sample,
//     sums the middle 4 samples -> native 12-bit 0..4092 range with impulse spike immunity!)
//   - Deterministic 1000 Hz (1.0 ms) binary UART stream at 500,000 baud with CRC-16/CCITT-FALSE
//
// Binary Packet Layout (12 bytes, Little-Endian):
//   [0]     0xAA  Sync byte 0
//   [1]     0x55  Sync byte 1
//   [2]     seq   Rolling sequence counter (0..255)
//   [3]     flags Bit0..2 = channel 0..2 valid (not pinned to rail); Bit7 = 1 (heartbeat)
//   [4..5]  pot0  uint16 LE (0..4092, Motor 1 / A0)
//   [6..7]  pot1  uint16 LE (0..4092, Motor 2 / A1)
//   [8..9]  pot2  uint16 LE (0..4092, Motor 3 / A2)
//   [10..11] crc  uint16 LE CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over bytes [2..9]
// =================================================================================================

#include <Arduino.h>

// ---- Configuration ----
static const uint32_t UART_BAUD          = 500000UL; // 500 kbps -> 12 bytes = 240 us on wire
static const uint32_t FRAME_PERIOD_US    = 1000UL;   // 1000 Hz deterministic output rate
static const uint8_t  POT_PINS[3]        = { A0, A1, A2 };
static const uint8_t  SAMPLES_PER_CH     = 6;        // Drop min + max, sum remaining 4 -> 0..4092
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

// Read one analog channel with 1 dummy conversion (mux settle) + 6x trimmed sum (0..4092)
static uint16_t readTrimmedPot12(uint8_t pin) {
  // Discard first read after switching ADC multiplexer channel so S/H cap fully settles
  (void)analogRead(pin);

  uint16_t sum  = 0;
  uint16_t sMin = 1023;
  uint16_t sMax = 0;

  for (uint8_t i = 0; i < SAMPLES_PER_CH; ++i) {
    uint16_t v = (uint16_t)analogRead(pin);
    sum += v;
    if (v < sMin) sMin = v;
    if (v > sMax) sMax = v;
  }

  // Subtract the single highest and single lowest sample -> sum of 4 clean 10-bit reads (0..4092)
  return (uint16_t)(sum - sMin - sMax);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  // Use default AVcc (5V) ratiometric reference — matches 5V-powered potentiometers
  analogReference(DEFAULT);

  // Set AVR ADC prescaler to 32 (16 MHz / 32 = 500 kHz ADC clock -> ~26 us/conversion).
  // 3 channels * (1 dummy + 6 reads) = 21 conversions * 26 us = ~546 us total per 1000 us tick.
#if defined(ADCSRA)
  ADCSRA = (ADCSRA & ~0x07) | 0x05; // ADPS2=1, ADPS1=0, ADPS0=1 -> prescaler 32
#endif

  // Warm up ADC
  for (uint8_t ch = 0; ch < 3; ++ch) {
    pinMode(POT_PINS[ch], INPUT);
    (void)analogRead(POT_PINS[ch]);
  }

  Serial.begin(UART_BAUD);
  g_nextTickUs = micros() + FRAME_PERIOD_US;
}

void loop() {
  uint32_t now = micros();
  if ((int32_t)(now - g_nextTickUs) < 0) {
    return;
  }
  // Keep deterministic 1 kHz cadence without drift accumulation
  g_nextTickUs += FRAME_PERIOD_US;
  if ((int32_t)(now - g_nextTickUs) > (int32_t)(FRAME_PERIOD_US * 4UL)) {
    g_nextTickUs = now + FRAME_PERIOD_US;
  }

  uint16_t pots[3];
  uint8_t flags = 0x80; // Bit 7 = bridge alive
  for (uint8_t ch = 0; ch < 3; ++ch) {
    pots[ch] = readTrimmedPot12(POT_PINS[ch]);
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

  Serial.write(frame, sizeof(frame));

  // Blink onboard LED at 2 Hz as a visual heartbeat that streaming is active
  if (++g_ledDivider >= 250) {
    g_ledDivider = 0;
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }
}
