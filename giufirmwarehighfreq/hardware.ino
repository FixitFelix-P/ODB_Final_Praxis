#include "config.h"

bool cam1On   = false;
bool cam2On   = false;
bool buzzerOn = false;

const uint8_t LED_PINS[] = {29, 30, 31, 32};
const uint8_t LED_COUNT  = 4;

// ── Servo ─────────────────────────────────────────────────────
// Non-static so canard.ino and airbrake.ino can call it directly.
void servoWriteUs(uint8_t pin, uint16_t pulseUs) {
  pulseUs = constrain(pulseUs, SERVO_PULSE_MIN, SERVO_PULSE_MAX);
  float    periodUs = 1000000.0f / SERVO_FREQ_HZ;
  uint16_t duty     = (uint16_t)(pulseUs / periodUs * 65535.0f);
  analogWrite(pin, duty);
}

// ── Camera ────────────────────────────────────────────────────
static void cameraPulse(uint8_t pin) {
  // Refuse to fire during active flight phases.
  // A 200 ms delay() here would freeze 8 control cycles — not acceptable in flight.
  if (flightState == FS_FLIGHT || flightState == FS_PARACHUTE) return;
  digitalWrite(pin, LOW);
  delay(CAM_PULSE_MS);
  digitalWrite(pin, HIGH);
}

// ── SD dump helpers (post-flight data extraction) ────────────
static void cmdSDSize() {
  if (!sdOK && !logFile.isOpen()) { Serial.println("ERROR: SD not ready"); return; }
  if (logFile.isOpen()) {
    // Read size directly from the open write handle — no second open needed.
    logFile.sync();
    Serial.println(logFile.curPosition());
  } else {
    SdFile f;
    if (!f.open(logName, O_RDONLY)) { Serial.println("ERROR: open failed"); return; }
    Serial.println(f.fileSize());
    f.close();
  }
}

static void cmdSDDump() {
  // DUMP closes the log to avoid opening a second handle on the same file
  // (undefined behaviour in SdFat v1).  Only allow post-flight so we don't
  // accidentally halt the control loop mid-flight.
  if (flightState == FS_FLIGHT || flightState == FS_PARACHUTE) {
    Serial.println("ERROR: DUMP blocked during active flight");
    return;
  }
  if (!sdOK && !logFile.isOpen()) { Serial.println("ERROR: SD not ready"); return; }

  // Close the write handle cleanly (sync + truncate + close).
  sdShutdown();

  SdFile f;
  if (!f.open(logName, O_RDONLY)) { Serial.println("ERROR: open failed"); return; }

  Serial.print("START ");
  Serial.println(f.fileSize());

  uint8_t buf[512];
  int n;
  while ((n = f.read(buf, sizeof(buf))) > 0)
    Serial.write(buf, n);
  f.close();

  Serial.print("\nEND\n");
}

static void cmdSDList() {
  if (!sdOK) { Serial.println("ERROR: SD not ready"); return; }
  SdFile root, file;
  if (!root.open("/")) { Serial.println("ERROR: root open failed"); return; }
  while (file.openNext(&root, O_RDONLY)) {
    char name[64];
    file.getName(name, sizeof(name));
    Serial.print(name); Serial.print("  "); Serial.println(file.fileSize());
    file.close();
  }
  root.close();
  Serial.println("OK");
}

// ── Serial command handler ────────────────────────────────────
void handleSerial() {
  static char    buf[16];
  static uint8_t idx = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      buf[idx] = '\0';
      if      (strcmp(buf, "c1")   == 0) { cam1On   = !cam1On;   cameraPulse(CAM1_PIN); }
      else if (strcmp(buf, "c2")   == 0) { cam2On   = !cam2On;   cameraPulse(CAM2_PIN); }
      else if (strcmp(buf, "bz")   == 0) { buzzerOn = !buzzerOn; digitalWrite(BUZZER_PIN, buzzerOn ? HIGH : LOW); }
      else if (strcmp(buf, "SIZE") == 0) cmdSDSize();
      else if (strcmp(buf, "DUMP") == 0) cmdSDDump();
      else if (strcmp(buf, "LIST") == 0) cmdSDList();
      idx = 0;
    } else if (idx < sizeof(buf) - 1) {
      buf[idx++] = c;
    }
  }
}

// ── Init ──────────────────────────────────────────────────────
void initHardware() {
  analogWriteResolution(16);
  analogWriteFrequency(SERVO1_PIN, SERVO_FREQ_HZ);
  analogWriteFrequency(SERVO2_PIN, SERVO_FREQ_HZ);
  // Park both servos before any control loop starts: canard at mechanical
  // neutral, airbrake fully closed.
  servoWriteUs(SERVO1_PIN, CANARD_PULSE_NEUTRAL);
  servoWriteUs(SERVO2_PIN, AIRBRAKE_PULSE_CLOSED);

  for (uint8_t i = 0; i < LED_COUNT; i++) {
    pinMode(LED_PINS[i], OUTPUT);
    digitalWrite(LED_PINS[i], HIGH);
  }
  pinMode(CAM1_PIN,   OUTPUT); digitalWrite(CAM1_PIN,   HIGH);
  pinMode(CAM2_PIN,   OUTPUT); digitalWrite(CAM2_PIN,   HIGH);
  pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, LOW);
  pinMode(OPTO_PIN,   INPUT_PULLUP);
}

// LED cascade + 3 s buzzer tone — call at end of setup()
void ledStartupSequence() {
  for (uint8_t i = 0; i < LED_COUNT; i++) {
    digitalWrite(LED_PINS[i], LOW);
    delay(LED_STEP_MS);
  }
  // Hold for the remainder of LED_ON_MS. Guard the subtraction: if the cascade
  // already exceeds LED_ON_MS the unsigned result would wrap to a ~49-day delay.
  uint32_t cascadeMs = (uint32_t)LED_COUNT * LED_STEP_MS;
  if (LED_ON_MS > cascadeMs) delay(LED_ON_MS - cascadeMs);
  for (uint8_t i = 0; i < LED_COUNT; i++) {
    digitalWrite(LED_PINS[i], HIGH);
    delay(LED_STEP_MS);
  }
  digitalWrite(BUZZER_PIN, HIGH);
  delay(3000);
  digitalWrite(BUZZER_PIN, LOW);
}
