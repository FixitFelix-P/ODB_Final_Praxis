// Canard servo angle tester (50 Hz PWM, generic Arduino/Teensy).
// Type a canard deflection in degrees into the Serial Monitor and press Enter.
// The script converts the angle to a pulse-width using the bench-calibrated
// mechanical neutral and the servo's linear µs-per-degree response.
//
// Calibration
//   absolute servo travel   : 900..2100 µs (datasheet hard limits)
//   linear position response: 10 µs/°       (-50° = 1000 µs, +50° = 2000 µs)
//   canard mechanical 0°    : NEUTRAL_PULSE_US (bench-measured for this unit)
//   safe mechanical travel  : ±MAX_ANGLE_DEG
//
// Wiring
//   servo signal → SERVO_PIN
//   servo Vcc    → external 5–6 V supply (NOT board 5V — servo current spikes
//                  will brown out the MCU)
//   servo GND    → tied to board GND AND to the external supply GND
//
// Input format
//   "5"     → +5°
//   "-3"    → -3°
//   "9"     → +9°  (clamped to ±MAX_ANGLE_DEG)
//   "0"     → return to mechanical neutral
//   blank line or non-numeric → ignored (logged as such)

#include <Servo.h>

// ─── Edit to match your wiring / linkage ──────────────────────
#define SERVO_PIN            6
#define NEUTRAL_PULSE_US   980    // bench-calibrated canard mechanical 0°
#define US_PER_DEG          10    // linear servo response (10 µs per degree)
#define MAX_ANGLE_DEG        9    // ± mechanical travel limit
#define MIN_PULSE_US       900    // servo hardware floor
#define MAX_PULSE_US      2100    // servo hardware ceiling
// ──────────────────────────────────────────────────────────────

Servo    servo;
float    currentDeg = 0.0f;
uint16_t currentUs  = NEUTRAL_PULSE_US;

static void apply(float angleDeg) {
  float clampedDeg = constrain(angleDeg,
                               (float)-MAX_ANGLE_DEG,
                               (float)MAX_ANGLE_DEG);
  long  reqUs = (long)NEUTRAL_PULSE_US
              + (long)(clampedDeg * (float)US_PER_DEG);
  uint16_t us = (uint16_t)constrain(reqUs,
                                    (long)MIN_PULSE_US,
                                    (long)MAX_PULSE_US);
  servo.writeMicroseconds(us);
  currentDeg = clampedDeg;
  currentUs  = us;

  Serial.print(F("# canard @ "));
  Serial.print(clampedDeg, 2);
  Serial.print(F("°  (pulse "));
  Serial.print(us);
  Serial.print(F(" µs)"));
  if (clampedDeg != angleDeg) {
    Serial.print(F("   [angle clamped from "));
    Serial.print(angleDeg, 2);
    Serial.print(F("° → ±"));
    Serial.print(MAX_ANGLE_DEG);
    Serial.print(F("°]"));
  }
  if ((long)us != reqUs) {
    // Asymmetric note: -MAX_ANGLE_DEG = 890 µs falls below the 900 µs floor,
    // so the negative side may report a pulse clamp even at the angle limit.
    Serial.print(F("   [pulse clamped: "));
    Serial.print(reqUs);
    Serial.print(F(" → "));
    Serial.print(us);
    Serial.print(F(" µs]"));
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  servo.attach(SERVO_PIN, MIN_PULSE_US, MAX_PULSE_US);
  apply(0.0f);   // park at calibrated neutral

  Serial.println(F("# servo_pulse_test — type a canard angle in degrees and press Enter"));
  Serial.print  (F("# pin="));         Serial.print(SERVO_PIN);
  Serial.print  (F("  neutral="));     Serial.print(NEUTRAL_PULSE_US);
  Serial.print  (F(" µs  range=±"));   Serial.print(MAX_ANGLE_DEG);
  Serial.print  (F("°  ("));           Serial.print(US_PER_DEG);
  Serial.println(F(" µs/°)"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  // Accept "5", "-3", "+2", "9.5", ".5", etc. Reject anything else.
  char c0 = line.charAt(0);
  if (c0 != '-' && c0 != '+' && c0 != '.' && !isdigit(c0)) {
    Serial.print(F("# ignored (not a number): "));
    Serial.println(line);
    return;
  }
  apply(line.toFloat());
}
