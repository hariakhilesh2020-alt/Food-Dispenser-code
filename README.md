#include <Arduino.h>

// ── Pin assignments ──────────────────────────────────────────
const uint8_t PIN_HX711_DOUT = 3;
const uint8_t PIN_HX711_CLK  = 2;
const uint8_t PIN_DISPENSER  = 7;   // relay coil IN pin

// ── Tunable parameters ───────────────────────────────────────
const uint8_t TARE_SAMPLES        = 20;    // averaged for zero
const uint8_t MEASURE_SAMPLES     = 10;    // averaged per reading
const float   CALIBRATION_FACTOR  = 420.0f;// raw counts per gram
const float   TARGET_WEIGHT_G     = 200.0f;// dispenser stop point
const float   RESTART_BELOW_G     = 5.0f;  // restart if pan empties

// ── Global state ─────────────────────────────────────────────
long  g_tare_offset = 0L;
bool  g_dispensing  = false;

// ================================================================
//  SECTION 1: HX711 LOW-LEVEL DRIVER
//  Bit-bangs the HX711's custom serial protocol.
//  No library dependency — runs on any Arduino-compatible MCU.
// ================================================================

/*
  HOW THE HX711 PROTOCOL WORKS:
  1. HX711 pulls DOUT LOW when a fresh 24-bit conversion is ready.
  2. MCU sends 24 rising CLK edges; reads DOUT after each rising edge.
  3. MCU sends one more CLK pulse (25th total) to select:
       25 pulses = Channel A, Gain 128  ← we use this
       26 pulses = Channel B, Gain 32
       27 pulses = Channel A, Gain 64
  4. Data is MSB-first, two's complement (24-bit signed).
  5. DOUT returns HIGH after the 25th pulse; HX711 starts next conversion.
*/

/**
 * Poll until HX711 DOUT goes LOW = conversion ready.
 * Returns false on 800 ms timeout (wiring fault).
 */
static bool hx711_wait_ready(void) {
  const unsigned long TIMEOUT_MS = 800UL;
  unsigned long t0 = millis();
  while (digitalRead(PIN_HX711_DOUT) == HIGH) {
    if ((millis() - t0) > TIMEOUT_MS) return false;
  }
  return true;
}

/**
 * Read one raw 24-bit signed sample from HX711.
 * Selects Channel A, Gain 128 (25 clock pulses).
 * Returns sign-extended int32_t (0 on timeout error).
 */
static long hx711_read_raw(void) {
  if (!hx711_wait_ready()) {
    Serial.println(F("[HX711] ERROR: DOUT never went LOW. Check wiring."));
    return 0L;
  }

  long value = 0L;

  // ── Read 24 bits (MSB first) ─────────────────────────────
  for (uint8_t i = 0; i < 24; i++) {
    digitalWrite(PIN_HX711_CLK, HIGH);
    delayMicroseconds(1);                     // HX711 data valid after CLK rising
    value = (value << 1) | digitalRead(PIN_HX711_DOUT);
    digitalWrite(PIN_HX711_CLK, LOW);
    delayMicroseconds(1);
  }

  // ── 25th pulse: set next read = Channel A, Gain 128 ─────
  digitalWrite(PIN_HX711_CLK, HIGH);
  delayMicroseconds(1);
  digitalWrite(PIN_HX711_CLK, LOW);
  delayMicroseconds(1);

  // ── Sign-extend 24-bit two's complement to 32-bit ───────
  //    If bit 23 is set, the value is negative.
  if (value & 0x800000L) {
    value |= (~0xFFFFFFL);   // fill upper 8 bits with 1s
  }

  return value;
}

/**
 * Average n raw readings to reduce noise.
 * Discards first sample (HX711 settling after power-on or tare).
 */
static long hx711_average(uint8_t n) {
  hx711_read_raw();             // throwaway — HX711 may have stale data
  long sum = 0L;
  for (uint8_t i = 0; i < n; i++) {
    sum += hx711_read_raw();
    delay(10);                  // ~10 ms between samples at 10 SPS
  }
  return sum / n;
}

// ================================================================
//  SECTION 2: WEIGHT CALCULATION
// ================================================================

/**
 * Perform tare (zero calibration).
 * Call with empty pan. Stores zero-load ADC count in g_tare_offset.
 */
void scale_tare(void) {
  Serial.println(F("[TARE] Remove all weight from pan..."));
  delay(2000);
  g_tare_offset = hx711_average(TARE_SAMPLES);
  Serial.print(F("[TARE] Zero offset stored: "));
  Serial.println(g_tare_offset);
}

/**
 * Convert raw ADC count → grams.
 *
 * Formula derivation:
 *   raw        = ADC reading with load applied
 *   tare_offset= ADC reading with empty pan
 *   net_counts = raw - tare_offset (proportional to applied weight)
 *   CALIBRATION_FACTOR = net_counts / known_grams
 *
 *   Therefore:  grams = net_counts / CALIBRATION_FACTOR
 *
 * How to find YOUR calibration factor (do once):
 *   1. Tare with empty pan.
 *   2. Place a precisely known weight (e.g. 500 g) on pan.
 *   3. Record the raw ADC value from Serial Monitor.
 *   4. CALIBRATION_FACTOR = (raw - tare_offset) / 500.0
 *   5. Update the constant above and re-flash.
 */
float scale_to_grams(long raw) {
  return (float)(raw - g_tare_offset) / CALIBRATION_FACTOR;
}

// ================================================================
//  SECTION 3: DISPENSER CONTROL
// ================================================================

void dispenser_start(void) {
  digitalWrite(PIN_DISPENSER, HIGH);
  g_dispensing = true;
  Serial.println(F("[DISP] START — dispensing food."));
}

void dispenser_stop(void) {
  digitalWrite(PIN_DISPENSER, LOW);
  g_dispensing = false;
  Serial.println(F("[DISP] STOP — target weight reached."));
}

// ================================================================
//  SECTION 4: SETUP
// ================================================================

void setup(void) {
  Serial.begin(115200);
  while (!Serial) {}

  Serial.println(F(""));
  Serial.println(F("=============================================="));
  Serial.println(F("  Food Dispenser Weight System"));
  Serial.println(F("  ADC: HX711 24-bit | Sensor: TAL220B 5 kg"));
  Serial.println(F("=============================================="));

  // Configure GPIO
  pinMode(PIN_HX711_CLK,  OUTPUT);
  pinMode(PIN_HX711_DOUT, INPUT);
  pinMode(PIN_DISPENSER,  OUTPUT);

  digitalWrite(PIN_HX711_CLK, LOW);
  digitalWrite(PIN_DISPENSER, LOW);

  // HX711 power-on settling time (datasheet: typically < 400 ms)
  delay(500);

  // Zero the scale with empty pan
  scale_tare();

  // Print table header
  Serial.println(F(""));
  Serial.print(F("  Target : "));
  Serial.print(TARGET_WEIGHT_G, 1);
  Serial.println(F(" g"));
  Serial.println(F(""));
  Serial.println(F("  n  |  Raw ADC    |  Weight (g)  |  State"));
  Serial.println(F("  ---|-------------|--------------|----------"));
}

// ================================================================
//  SECTION 5: MAIN LOOP — DATA ACQUISITION
// ================================================================

void loop(void) {
  static uint32_t n = 0;

  // ── Acquire weight ─────────────────────────────────────────
  long  raw    = hx711_average(MEASURE_SAMPLES);
  float weight = scale_to_grams(raw);

  // ── Dispenser state machine ────────────────────────────────
  //   START condition: pan is empty (below restart threshold)
  //   STOP  condition: pan has reached target weight
  if (!g_dispensing && weight < RESTART_BELOW_G) {
    dispenser_start();
  }
  if (g_dispensing && weight >= TARGET_WEIGHT_G) {
    dispenser_stop();
  }

  // ── Print formatted serial output ─────────────────────────
  Serial.print(F("  "));
  Serial.print(n++);
  Serial.print(F("\t| "));
  Serial.print(raw);
  Serial.print(F("\t| "));
  Serial.print(weight, 2);
  Serial.print(F(" g\t| "));
  Serial.println(g_dispensing ? F("Dispensing") : F("Idle"));

  // 500 ms between readings (2 Hz update rate)
  // HX711 at 10 SPS can provide up to 10 readings/sec;
  // averaging 10 samples takes ~100 ms, so 500 ms total gives
  // extra time for the mechanical system to settle.
  delay(500);
}
