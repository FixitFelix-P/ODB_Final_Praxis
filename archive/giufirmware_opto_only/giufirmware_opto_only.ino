// Teensy 4.1 — Opto-only test sketch (stripped from giufirmwarehighfreq)
// No I2C, no INA3221, no BMP390, no LoRa, no SD, no VN-200, no servos.
// Just reads the optocoupler pin, runs the debounced flight state machine,
// and prints state changes + a 1 Hz heartbeat to the USB serial monitor.

#define OPTO_PIN              41
#define LOOP_TICK_MS          25
#define OPTO_DEBOUNCE_TICKS    3   // 3 × 25 ms = 75 ms debounce

enum FlightState : uint8_t {
  FS_UNARMED   = 0,
  FS_ARMED     = 1,
  FS_FLIGHT    = 2,
  FS_PARACHUTE = 3
};

static const char* stateName(FlightState s) {
  switch (s) {
    case FS_UNARMED:   return "UNARMED";
    case FS_ARMED:     return "ARMED";
    case FS_FLIGHT:    return "FLIGHT";
    case FS_PARACHUTE: return "PARACHUTE";
  }
  return "?";
}

static FlightState flightState = FS_UNARMED;

// Returns true if the state changed on this tick.
static bool flightSMUpdate(bool optoHigh) {
  static uint8_t cntArm    = 0;
  static uint8_t cntLaunch = 0;
  static uint8_t cntChute  = 0;

  FlightState before = flightState;

  switch (flightState) {
    case FS_UNARMED:
      if (optoHigh) { if (++cntArm    >= OPTO_DEBOUNCE_TICKS) { flightState = FS_ARMED;     cntArm = 0; } }
      else            cntArm    = 0;
      break;
    case FS_ARMED:
      if (!optoHigh){ if (++cntLaunch >= OPTO_DEBOUNCE_TICKS) { flightState = FS_FLIGHT;    cntLaunch = 0; } }
      else            cntLaunch = 0;
      break;
    case FS_FLIGHT:
      if (optoHigh) { if (++cntChute  >= OPTO_DEBOUNCE_TICKS) { flightState = FS_PARACHUTE; cntChute = 0; } }
      else            cntChute  = 0;
      break;
    case FS_PARACHUTE:
      break;
  }
  return flightState != before;
}

void setup() {
  pinMode(OPTO_PIN, INPUT_PULLUP);

  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  Serial.println(F("# giufirmware_opto_only — opto reading test"));
  Serial.print  (F("# OPTO_PIN=")); Serial.print(OPTO_PIN);
  Serial.print  (F("  debounce=")); Serial.print(OPTO_DEBOUNCE_TICKS);
  Serial.print  (F(" ticks ("));    Serial.print(OPTO_DEBOUNCE_TICKS * LOOP_TICK_MS);
  Serial.println(F(" ms)"));
  Serial.println(F("# columns: t_ms  opto  state"));
}

void loop() {
  static uint32_t tLoop = 0;
  static uint32_t tHeartbeat = 0;
  uint32_t now = millis();
  if (now - tLoop < LOOP_TICK_MS) return;
  tLoop = now;

  bool optoHigh = (digitalRead(OPTO_PIN) == HIGH);
  bool changed  = flightSMUpdate(optoHigh);

  // Print on every state change, and a 1 Hz heartbeat otherwise.
  if (changed || now - tHeartbeat >= 1000) {
    tHeartbeat = now;
    Serial.print(now);                            Serial.print('\t');
    Serial.print(optoHigh ? "HIGH" : "LOW ");     Serial.print('\t');
    Serial.println(stateName(flightState));
  }
}
