// Teensy 4.1 — GPS test (VN-200 GNSS only)
// Serial1: TX=pin1 → VN-200 RX  |  RX=pin0 ← VN-200 TX (3.3V)
// Buzzer : pin 40 (active HIGH) — beeps when GPS fix acquired
// LEDs   : pins 29,30,31,32 (open-drain, active LOW) — blink while waiting

// ── Buzzer ────────────────────────────────────────────────────
#define BUZZER_PIN  40

// ── LEDs ──────────────────────────────────────────────────────
const uint8_t LED_PINS[]   = {29, 30, 31, 32};
const uint8_t LED_COUNT    = 4;
#define LED_BLINK_MS  250      // toggle interval while waiting

// ── Buzzer beep pattern on fix ────────────────────────────────
#define BEEP_ON_MS   150
#define BEEP_OFF_MS  350

// ── VN-200 UART ──────────────────────────────────────────────
#define VN_TX_PIN   1
#define VN_RX_PIN   0
#define VN_BAUD     115200
#define VN_BOOT_MS  2500

// ── GPS state (updated via $VNGPS) ───────────────────────────
// GpsFix: 0=noFix, 1=timeOnly, 2=2D, 3=3D
volatile uint8_t vnGnssFix = 0;
volatile uint8_t vnNumSats = 0;
double   vnLat = 0, vnLon = 0, vnAlt = 0;
uint32_t vnLastRx = 0;

// ── ASCII RX buffer ───────────────────────────────────────────
#define VN_RX_BUF  256
static char     vnRxBuf[VN_RX_BUF];
static uint16_t vnRxIdx = 0;

// ── XOR checksum (ICD §1.4.2) ────────────────────────────────
static uint8_t vnXorCs(const char* s, uint16_t len) {
  uint8_t cs = 0;
  for (uint16_t i = 0; i < len; i++) cs ^= (uint8_t)s[i];
  return cs;
}

static void vnSendCmd(const char* payload) {
  char buf[128];
  snprintf(buf, sizeof(buf), "$%s*%02X\r\n", payload,
           vnXorCs(payload, strlen(payload)));
  Serial1.print(buf);
}

// ── Parse $VNGPS ─────────────────────────────────────────────
// $VNGPS,Time,Week,GpsFix,NumSats,Lat,Lon,Alt,VelN,VelE,VelD,
//        NorthAcc,EastAcc,VertAcc,SpeedAcc,TimeAcc*CS
static void vnParseGPS(const char* sentence) {
  char work[VN_RX_BUF];
  strncpy(work, sentence, sizeof(work) - 1);
  work[sizeof(work) - 1] = '\0';
  char* star = strchr(work, '*');
  if (star) *star = '\0';

  double t; int week;
  unsigned fix, sats;
  double lat, lon, alt, vN, vE, vD;
  int n = sscanf(work,
                 "$VNGPS,%lf,%d,%u,%u,%lf,%lf,%lf,%lf,%lf,%lf",
                 &t, &week, &fix, &sats, &lat, &lon, &alt, &vN, &vE, &vD);
  if (n >= 7) {
    vnGnssFix = (uint8_t)fix;
    vnNumSats = (uint8_t)sats;
    vnLat     = lat;
    vnLon     = lon;
    vnAlt     = alt;
    vnLastRx  = millis();
  }
}

static void vnDispatch(const char* sentence) {
  if (strncmp(sentence, "$VNGPS", 6) == 0) vnParseGPS(sentence);
}

static void vnReadSerial() {
  while (Serial1.available()) {
    char c = (char)Serial1.read();
    if (c == '$') vnRxIdx = 0;
    if (vnRxIdx < VN_RX_BUF - 1) vnRxBuf[vnRxIdx++] = c;
    if (c == '\n' || c == '\r') {
      if (vnRxIdx > 2) {
        vnRxBuf[vnRxIdx] = '\0';
        while (vnRxIdx > 0 &&
               (vnRxBuf[vnRxIdx-1] == '\r' || vnRxBuf[vnRxIdx-1] == '\n'))
          vnRxBuf[--vnRxIdx] = '\0';
        if (vnRxBuf[0] == '$') vnDispatch(vnRxBuf);
      }
      vnRxIdx = 0;
    }
  }
}

// Configure VN-200 for 1 Hz ASCII VNGPS output
static void vnConfigure() {
  vnSendCmd("VNASY,0");          // pause async output
  delay(100);
  while (Serial1.available()) Serial1.read();

  vnSendCmd("VNWRG,06,20");      // async type = VNGPS (Reg 6, value 20)
  delay(100);
  while (Serial1.available()) Serial1.read();

  vnSendCmd("VNWRG,07,1");       // async rate = 1 Hz
  delay(100);
  while (Serial1.available()) Serial1.read();

  vnSendCmd("VNASY,1");          // resume async output
  delay(100);
  while (Serial1.available()) Serial1.read();
}

// ── LED helpers ───────────────────────────────────────────────
static void ledsAllOff() {
  for (uint8_t i = 0; i < LED_COUNT; i++) digitalWrite(LED_PINS[i], HIGH);
}
static void ledsAllOn() {
  for (uint8_t i = 0; i < LED_COUNT; i++) digitalWrite(LED_PINS[i], LOW);
}

// ── Setup ────────────────────────────────────────────────────
void setup() {
  for (uint8_t i = 0; i < LED_COUNT; i++) {
    pinMode(LED_PINS[i], OUTPUT);
    digitalWrite(LED_PINS[i], HIGH);   // off
  }
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  Serial.begin(115200);
  while (!Serial && millis() < 2000);
  Serial.println("GPS test — waiting for VN-200 fix...");

  Serial1.setTX(VN_TX_PIN);
  Serial1.setRX(VN_RX_PIN);
  Serial1.begin(VN_BAUD);

  delay(VN_BOOT_MS);
  while (Serial1.available()) Serial1.read();

  vnConfigure();
}

// ── Loop ─────────────────────────────────────────────────────
void loop() {
  vnReadSerial();

  bool hasFix = (vnGnssFix >= 2);   // 2D or 3D

  static uint32_t lastBlink = 0;
  static bool     ledState  = false;
  static uint32_t beepStart = 0;
  static bool     beepOn    = false;

  if (hasFix) {
    // Steady LEDs on + beep pattern on buzzer
    ledsAllOn();

    uint32_t now = millis();
    uint32_t phase = now - beepStart;
    if (!beepOn && phase >= BEEP_OFF_MS) {
      digitalWrite(BUZZER_PIN, HIGH);
      beepOn = true;
      beepStart = now;
    } else if (beepOn && phase >= BEEP_ON_MS) {
      digitalWrite(BUZZER_PIN, LOW);
      beepOn = false;
      beepStart = now;
    }
  } else {
    // No fix: LEDs blink, buzzer silent
    digitalWrite(BUZZER_PIN, LOW);
    beepOn = false;

    if (millis() - lastBlink >= LED_BLINK_MS) {
      lastBlink = millis();
      ledState = !ledState;
      if (ledState) ledsAllOn(); else ledsAllOff();
    }
  }

  // Status print at 1 Hz
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.print("fix=");    Serial.print(vnGnssFix);
    Serial.print("  sats="); Serial.print(vnNumSats);
    Serial.print("  lat=");  Serial.print(vnLat, 6);
    Serial.print("  lon=");  Serial.print(vnLon, 6);
    Serial.print("  alt=");  Serial.print(vnAlt, 1);
    Serial.print("  age=");  Serial.print(vnLastRx ? (millis() - vnLastRx) : 0);
    Serial.println("ms");
  }
}
