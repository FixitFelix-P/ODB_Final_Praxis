// Teensy 4.1 — INA3221 + BMP390 + Cameras + Buzzer + SD + LoRa + VN-200 INS
// Wire  (I2C0): SDA=18, SCL=19 → INA3221 (0x40)
// Wire1 (I2C1): SDA=17, SCL=16 → BMP390  (0x77)
// Pin 23 → Camera 1  |  Pin 22 → Camera 2  (active LOW pulse 200ms)
// Pin 40 → Buzzer (active HIGH)  |  Pin 41 → Optocoupler input (pull-up)
// SPI0 : MOSI=11, MISO=12, SCK=13, CS=10, RST=9, DIO0=25 → RFM95W LoRa
// SPI1 : MISO=39, MOSI=26, SCK=27, CS=38 → SD module
// Serial1: TX=pin1, RX=pin0 → VN-200 UART-2 (3.3V)  |  SyncOut=2, GPS_PPS=3, SyncIn=4
// No Serial output — all telemetry via LoRa (54 B binary) + SD (CSV)

#include <Wire.h>
#include <Adafruit_BMP3XX.h>
#include <SPI.h>
#include <SdFat.h>
#include <RH_RF95.h>

// ── Addresses ────────────────────────────────────────────────
#define INA3221_ADDR  0x40
#define BMP390_ADDR   0x77

// ── INA3221 registers ────────────────────────────────────────
#define INA3221_REG_CONFIG     0x00
#define INA3221_REG_CH1_SHUNT  0x01   // channels follow: +2 per channel
#define INA3221_REG_CH1_BUS    0x02

// Adjust this to match your shunt resistor value (Ohms)
#define SHUNT_OHMS  0.1f

// ── Camera pins ──────────────────────────────────────────────
#define CAM1_PIN  23
#define CAM2_PIN  22
#define CAM_PULSE_MS  200   // LOW pulse duration (ms)

// ── Optocoupler input ─────────────────────────────────────────
#define OPTO_PIN  41        // phototransistor side, pull-up enabled

// ── Buzzer ────────────────────────────────────────────────────
#define BUZZER_PIN  40      // active HIGH

// ── LEDs (open-drain, active LOW) ────────────────────────────
// LOW = LED on, HIGH = LED off
const uint8_t LED_PINS[]   = {29, 30, 31, 32};
const uint8_t LED_COUNT    = 4;
#define LED_ON_MS    3000   // each LED stays on this long
#define LED_STEP_MS   500   // stagger between turn-ons

// ── Servos (PWM, pins 37 & 36) ───────────────────────────────
#define SERVO1_PIN  37
#define SERVO2_PIN  36

// ── Servo RF parameters ───────────────────────────────────────
// Refresh rate: 50 Hz nominal, up to 333 Hz max for this servo.
// Increase SERVO_FREQ_HZ to reduce latency at the cost of CPU load.
#define SERVO_FREQ_HZ     50      // ▲ adjustable: 50 Hz … 333 Hz

// Pulse widths (µs) — from servo datasheet
#define SERVO_PULSE_MIN   900     // hardware travel limit
#define SERVO_PULSE_MAX  2100     // hardware travel limit
#define SERVO_PULSE_N50  1000     // -50°
#define SERVO_PULSE_0    1500     //   0°  (neutral)
#define SERVO_PULSE_P50  2000     // +50°

// Ping-pong sequence positions (°) — steps of 50° at 1 Hz
static const int16_t SERVO_SEQ[]  = {-50, 0, 50, 0};
static const uint8_t SERVO_SEQ_LEN = 4;

// ── LoRa RFM95W (SPI0) ───────────────────────────────────────
// SPI0 default pins on Teensy 4.1: MOSI=11, MISO=12, SCK=13
#define LORA_CS    10
#define LORA_RST    9
#define LORA_DIO0  25

// ── LoRa RF parameters — adjust here to increase range ────────
#define LORA_FREQ_MHZ     868.0    // European ISM band (MHz)
#define LORA_TX_POWER_DBM  20      // 20 dBm = 100 mW — maximum for RFM95W PA_BOOST

// Modem preset — trade-off between range and data rate:
//   Bw125Cr45Sf128  → SF7,  BW=125 kHz, CR=4/5 — fastest, shortest range  ← test mode
//   Bw125Cr48Sf4096 → SF12, BW=125 kHz, CR=4/8 — slowest, maximum range
#define LORA_MODEM_CONFIG  RH_RF95::Bw125Cr45Sf128

RH_RF95 rf95(LORA_CS, LORA_DIO0);
bool loraOK = false;

// ── LoRa binary frame (51 bytes) ─────────────────────────────
// All integers little-endian (native ARM). Scale factors chosen
// to maximise precision while fitting each field in its type.
#pragma pack(1)
struct LoRaFrame {
  // ── Housekeeping (8 bytes)
  uint32_t t_ms;          // timestamp ms
  uint8_t  flags;         // bit0=CAM1 bit1=CAM2 bit2=BZ bit3=OPTO
                          // bit4=inaOK bit5=bmpOK bit6=sdOK bit7=vnOK
  int8_t   servo_deg;     // servo angle (-50..+50°)
  uint16_t insStatus;     // VN-200 INS status bitfield (mode, errors)

  // ── BMP390 (4 bytes)
  int16_t  bmp_temp_c100; // °C × 100   → ±327.67 °C  (0.01 °C res)
  uint16_t bmp_pres_h10;  // hPa × 10   → 0..6553 hPa (0.1 hPa res)

  // ── INA3221 — 3 channels (12 bytes)
  uint16_t bus_mV[3];     // bus voltage mV  → 0..65 V   (1 mV res)
  int16_t  cur_mA10[3];   // current mA × 10 → ±3276 mA  (0.1 mA res)

  // ── VN-200 attitude (6 bytes)
  int16_t  yaw_d10;       // deg × 10   → ±3276°  (0.1° res)
  int16_t  pit_d10;       // deg × 10
  int16_t  rol_d10;       // deg × 10

  // ── VN-200 angular rates (6 bytes)
  int16_t  gx_mrad;       // rad/s × 1000 → ±32.7 rad/s (1 mrad/s res)
  int16_t  gy_mrad;
  int16_t  gz_mrad;

  // ── VN-200 GNSS (2 bytes)
  uint8_t  gnssFix;       // 0=noFix 2=2D 3=3D 4=SBAS 7=RtkF 8=RtkFix
  uint8_t  numSats;

  // ── VN-200 position (10 bytes)
  int32_t  lat_e6;        // deg × 1e6  → ±2147° (sub-metre res)
  int32_t  lon_e6;        // deg × 1e6
  int16_t  alt_dm;        // m × 10     → ±3276 m (0.1 m res)

  // ── VN-200 velocity NED (6 bytes)
  int16_t  velN_dm;       // m/s × 10   → ±3276 m/s (0.1 m/s res)
  int16_t  velE_dm;
  int16_t  velD_dm;
};                        // TOTAL = 54 bytes  (RadioHead limit = 251 bytes)
#pragma pack()

// ── SD module (SPI1) ─────────────────────────────────────────
#define SD_CS    38
#define SD_MOSI  26
#define SD_MISO  39
#define SD_SCK   27

SdFat  SD_card;
SdFile logFile;
bool   sdOK    = false;
char   logName[] = "LOG.CSV";
#define SD_FREQ  SD_SCK_MHZ(16)   // ◀ FIX: 16 MHz safe with level shifter

// ── VN-200 GNSS/INS (UART, Serial1) — ASCII Async Protocol ──
// Teensy 4.1 Serial1 : TX = pin 1 → VN-200 RX
//                      RX = pin 0 ← VN-200 TX   (3.3V logic)
#define VN_TX_PIN   1
#define VN_RX_PIN   0
#define VN_BAUD     115200
#define VN_BOOT_MS  2500   // ms to wait for VN-200 startup

// ── Parsed state (updated via VNYMR at 1 Hz) ─────────────────
bool     vnOK = false;
uint16_t vnInsStatus = 0;
float    vnYaw = 0, vnPitch = 0, vnRoll = 0;
float    vnGyroX = 0, vnGyroY = 0, vnGyroZ = 0;
double   vnLat = 0, vnLon = 0, vnAlt = 0;
float    vnVelN = 0, vnVelE = 0, vnVelD = 0;
uint8_t  vnGnssFix = 0, vnNumSats = 0;
uint32_t vnLastRx = 0;
uint32_t vnPktCount = 0;

// ── ASCII RX buffer ───────────────────────────────────────────
#define VN_RX_BUF  256
static char     vnRxBuf[VN_RX_BUF];
static uint16_t vnRxIdx = 0;

Adafruit_BMP3XX bmp;
bool bmpOK    = false;
bool inaOK    = false;
bool cam1On   = false;
bool cam2On   = false;
bool buzzerOn = false;

// ── XOR checksum (ICD §1.4.2) ────────────────────────────────
static uint8_t vnXorCs(const char* s, uint16_t len) {
  uint8_t cs = 0;
  for (uint16_t i = 0; i < len; i++) cs ^= (uint8_t)s[i];
  return cs;
}

// ── Send ASCII command with checksum ─────────────────────────
static void vnSendCmd(const char* payload) {
  char buf[128];
  snprintf(buf, sizeof(buf), "$%s*%02X\r\n", payload,
           vnXorCs(payload, strlen(payload)));
  Serial1.print(buf);
}

// ── Parse VNYMR → update attitude + gyro globals ─────────────
static void vnParseYMR(const char* sentence) {
  char work[VN_RX_BUF];
  strncpy(work, sentence, sizeof(work) - 1);
  work[sizeof(work) - 1] = '\0';
  char* star = strchr(work, '*');
  if (star) *star = '\0';

  float mx, my, mz, ax, ay, az;
  int n = sscanf(work, "$VNYMR,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f",
                 &vnYaw, &vnPitch, &vnRoll,
                 &mx, &my, &mz,
                 &ax, &ay, &az,
                 &vnGyroX, &vnGyroY, &vnGyroZ);
  if (n == 12) {
    vnOK     = true;
    vnLastRx = millis();
    vnPktCount++;
  }
}

// ── Dispatch a complete $ sentence ───────────────────────────
static void vnDispatch(const char* sentence) {
  if (strncmp(sentence, "$VNYMR", 6) == 0) vnParseYMR(sentence);
}

// ── Read Serial1, fire on complete lines ─────────────────────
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

// ── Configure VN-200 for 1 Hz ASCII VNYMR output ─────────────
static void vnConfigure() {
  vnSendCmd("VNASY,0");          // pause async output
  delay(100);
  while (Serial1.available()) Serial1.read();

  vnSendCmd("VNWRG,06,14");     // async type = VNYMR (Register 27)
  delay(100);
  while (Serial1.available()) Serial1.read();

  vnSendCmd("VNWRG,07,1");      // async rate = 1 Hz
  delay(100);
  while (Serial1.available()) Serial1.read();

  vnSendCmd("VNASY,1");         // resume async output
  delay(100);
  while (Serial1.available()) Serial1.read();
}

// ── Servo helper ─────────────────────────────────────────────
// Writes a pulse width (µs) as a 16-bit PWM duty cycle.
static void servoWriteUs(uint8_t pin, uint16_t pulseUs) {
  pulseUs = constrain(pulseUs, SERVO_PULSE_MIN, SERVO_PULSE_MAX);
  // duty / 65535 = pulseUs / period_us
  float periodUs = 1000000.0f / SERVO_FREQ_HZ;
  uint16_t duty  = (uint16_t)(pulseUs / periodUs * 65535.0f);
  analogWrite(pin, duty);
}

// Maps an angle (°) to a pulse width (µs) using the 3 datasheet points
static uint16_t angleToPulse(int16_t deg) {
  return (uint16_t)map(deg, -50, 50, SERVO_PULSE_N50, SERVO_PULSE_P50);
}

// ── Camera helper ────────────────────────────────────────────
static void cameraPulse(uint8_t pin) {
  digitalWrite(pin, LOW);
  delay(CAM_PULSE_MS);
  digitalWrite(pin, HIGH);
}

// ── INA3221 helpers ──────────────────────────────────────────
static int16_t inaReadReg(uint8_t reg) {
  Wire.beginTransmission(INA3221_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0;
  Wire.requestFrom((uint8_t)INA3221_ADDR, (uint8_t)2);
  if (Wire.available() < 2) return 0;
  return (int16_t)((Wire.read() << 8) | Wire.read());
}

static bool inaPresent() {
  Wire.beginTransmission(INA3221_ADDR);
  return Wire.endTransmission() == 0;
}

// ── Setup ────────────────────────────────────────────────────
void setup() {
  // ── Servo PWM init ───────────────────────────────────────
  // 16-bit resolution for fine pulse accuracy (~0.3 µs step at 50 Hz)
  analogWriteResolution(16);
  analogWriteFrequency(SERVO1_PIN, SERVO_FREQ_HZ);
  analogWriteFrequency(SERVO2_PIN, SERVO_FREQ_HZ);
  // Park both servos at neutral (0°)
  servoWriteUs(SERVO1_PIN, SERVO_PULSE_0);
  servoWriteUs(SERVO2_PIN, SERVO_PULSE_0);

  // ── LED pins init (default HIGH = off, open-drain active LOW)
  for (uint8_t i = 0; i < LED_COUNT; i++) {
    pinMode(LED_PINS[i], OUTPUT);
    digitalWrite(LED_PINS[i], HIGH);
  }

  // ── Camera pins init (default HIGH = off) ────────────────
  pinMode(CAM1_PIN, OUTPUT); digitalWrite(CAM1_PIN, HIGH);
  pinMode(CAM2_PIN, OUTPUT); digitalWrite(CAM2_PIN, HIGH);

  // ── Buzzer init (default LOW = off) ──────────────────────
  pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, LOW);

  // ── Optocoupler input with pull-up ────────────────────────
  pinMode(OPTO_PIN, INPUT_PULLUP);

  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  // ── VN-200 UART init (Serial1: TX=pin1 → VN RX | RX=pin0 ← VN TX) ──
  Serial1.setTX(VN_TX_PIN);
  Serial1.setRX(VN_RX_PIN);
  Serial1.begin(VN_BAUD);

  // Wait for VN-200 to boot, draining any startup messages
  delay(VN_BOOT_MS);
  while (Serial1.available()) Serial1.read();

  // Configure 1 Hz ASCII VNYMR output
  vnConfigure();

  // Bus 0: INA3221
  Wire.begin();
  Wire.setClock(400000);

  // Bus 1: BMP390
  Wire1.setSDA(17);
  Wire1.setSCL(16);
  Wire1.begin();
  Wire1.setClock(400000);

  // ── INA3221 init ─────────────────────────────────────────
  inaOK = inaPresent();
  if (inaOK) {
    Wire.beginTransmission(INA3221_ADDR);
    Wire.write(INA3221_REG_CONFIG);
    Wire.write(0x72);
    Wire.write(0x27);
    Wire.endTransmission();
  }

  // ── BMP390 init ──────────────────────────────────────────
  bmpOK = bmp.begin_I2C(BMP390_ADDR, &Wire1);
  if (bmpOK) {
    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);
  }

  // ── LoRa RFM95W init (SPI0) ──────────────────────────────
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);   // hardware reset pulse
  delay(10);
  digitalWrite(LORA_RST, HIGH);
  delay(10);

  if (rf95.init()) {
    rf95.setModemConfig(LORA_MODEM_CONFIG);
    rf95.setFrequency(LORA_FREQ_MHZ);
    rf95.setTxPower(LORA_TX_POWER_DBM, false);
    loraOK = true;
  }

  // ── SD init (SPI1 via SdFat) ──────────────────────────────
  // Pin 39 is an ALTERNATE SPI1 MISO — must be set explicitly
  // before sd.begin() calls SPI1.begin() internally.
  SPI1.setMOSI(SD_MOSI);
  SPI1.setMISO(SD_MISO);
  SPI1.setSCK(SD_SCK);
  sdOK = SD_card.begin(SdSpiConfig(SD_CS, DEDICATED_SPI, SD_FREQ, &SPI1));  // ◀ FIX: DEDICATED_SPI
  if (sdOK) {
    bool isNew = !SD_card.exists(logName);
    if (logFile.open(logName, O_WRONLY | O_CREAT | O_APPEND)) {
      if (isNew) {
        logFile.println("t_ms,CAM1,CAM2,BUZZER,OPTO,servo_deg,"
                        "CH1_bus_V,CH1_cur_mA,"
                        "CH2_bus_V,CH2_cur_mA,"
                        "CH3_bus_V,CH3_cur_mA,"
                        "temp_C,pressure_hPa,altitude_m,"
                        "ins_mode,yaw,pitch,roll,"
                        "gyroX,gyroY,gyroZ,"
                        "gnssFix,numSats,"
                        "vn_lat,vn_lon,vn_alt,"
                        "velN,velE,velD");
      }
      logFile.close();
    }
  }

  // ── LED startup sequence ──────────────────────────────────
  for (uint8_t i = 0; i < LED_COUNT; i++) {
    digitalWrite(LED_PINS[i], LOW);
    delay(LED_STEP_MS);
  }
  delay(LED_ON_MS - (uint32_t)(LED_COUNT * LED_STEP_MS));
  for (uint8_t i = 0; i < LED_COUNT; i++) {
    digitalWrite(LED_PINS[i], HIGH);
    delay(LED_STEP_MS);
  }

  // ── Buzzer startup beep (3s) ──────────────────────────────
  digitalWrite(BUZZER_PIN, HIGH);
  delay(3000);
  digitalWrite(BUZZER_PIN, LOW);
}

// ── Serial command handler ────────────────────────────────────
static void handleSerial() {
  static String buf = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      buf.trim();
      if (buf == "c1") { cam1On = !cam1On; cameraPulse(CAM1_PIN); }
      else if (buf == "c2") { cam2On = !cam2On; cameraPulse(CAM2_PIN); }
      else if (buf == "bz") { buzzerOn = !buzzerOn; digitalWrite(BUZZER_PIN, buzzerOn ? HIGH : LOW); }
      buf = "";
    } else {
      buf += c;
    }
  }
}

// ── Loop (1 Hz) ──────────────────────────────────────────────
void loop() {
  // Drain VN-200 ASCII bytes every iteration (non-blocking).
  vnReadSerial();

  handleSerial();

  static uint32_t t = 0;
  if (millis() - t < 100) return;
  t = millis();

  // ── Servo ping-pong ──────────────────────────────────────
  static uint8_t servoIdx = 0;
  int16_t  angle   = SERVO_SEQ[servoIdx];
  servoWriteUs(SERVO1_PIN, angleToPulse(angle));
  servoWriteUs(SERVO2_PIN, angleToPulse(angle));
  servoIdx = (servoIdx + 1) % SERVO_SEQ_LEN;

  // ── Optocoupler ──────────────────────────────────────────
  bool opto = (digitalRead(OPTO_PIN) == LOW);

  // ── INA3221 ───────────────────────────────────────────────
  float ina_busV[3] = {0}, ina_curMA[3] = {0};
  if (inaOK) {
    for (uint8_t ch = 0; ch < 3; ch++) {
      int16_t shuntRaw = inaReadReg(INA3221_REG_CH1_SHUNT + ch * 2);
      int16_t busRaw   = inaReadReg(INA3221_REG_CH1_BUS   + ch * 2);
      float shuntV  = (shuntRaw >> 3) * 40e-6f;
      ina_busV[ch]  = (busRaw   >> 3) *  8e-3f;
      ina_curMA[ch] = (shuntV / SHUNT_OHMS) * 1e3f;
    }
  }

  // ── BMP390 ────────────────────────────────────────────────
  float bmpTemp = 0, bmpPres = 0, bmpAlt = 0;
  if (bmpOK && bmp.performReading()) {
    bmpTemp = bmp.temperature;
    bmpPres = bmp.pressure / 100.0f;
    bmpAlt  = bmp.readAltitude(1013.25f);
  }

  // ── SD log ────────────────────────────────────────────────
  if (sdOK) {
    if (!logFile.open(logName, O_WRONLY | O_CREAT | O_APPEND)) return;
    logFile.print(t);                logFile.print(',');
    logFile.print(cam1On);           logFile.print(',');
    logFile.print(cam2On);           logFile.print(',');
    logFile.print(buzzerOn);         logFile.print(',');
    logFile.print(opto);             logFile.print(',');
    logFile.print(angle);            logFile.print(',');
    logFile.print(ina_busV[0], 3);   logFile.print(',');
    logFile.print(ina_curMA[0], 2);  logFile.print(',');
    logFile.print(ina_busV[1], 3);   logFile.print(',');
    logFile.print(ina_curMA[1], 2);  logFile.print(',');
    logFile.print(ina_busV[2], 3);   logFile.print(',');
    logFile.print(ina_curMA[2], 2);  logFile.print(',');
    logFile.print(bmpTemp, 2);  logFile.print(',');
    logFile.print(bmpPres, 2);  logFile.print(',');
    logFile.print(bmpAlt, 1);          logFile.print(',');
    // VN-200 fields
    logFile.print(vnInsStatus & 0x03); logFile.print(',');
    logFile.print(vnYaw, 2);           logFile.print(',');
    logFile.print(vnPitch, 2);         logFile.print(',');
    logFile.print(vnRoll, 2);          logFile.print(',');
    logFile.print(vnGyroX, 4);         logFile.print(',');
    logFile.print(vnGyroY, 4);         logFile.print(',');
    logFile.print(vnGyroZ, 4);         logFile.print(',');
    logFile.print(vnGnssFix);          logFile.print(',');
    logFile.print(vnNumSats);          logFile.print(',');
    logFile.print(vnLat, 8);           logFile.print(',');
    logFile.print(vnLon, 8);           logFile.print(',');
    logFile.print(vnAlt, 2);           logFile.print(',');
    logFile.print(vnVelN, 3);          logFile.print(',');
    logFile.print(vnVelE, 3);          logFile.print(',');
    logFile.println(vnVelD, 3);
    logFile.close();
  }

  // ── LoRa TX — 54-byte binary frame ───────────────────────
  if (loraOK) {
    LoRaFrame frame;
    frame.t_ms        = (uint32_t)t;
    frame.flags       = ((cam1On   ? 1 : 0)                           )
                      | ((cam2On   ? 1 : 0)                      << 1 )
                      | ((buzzerOn ? 1 : 0)                      << 2 )
                      | (((digitalRead(OPTO_PIN) == LOW) ? 1 : 0) << 3)
                      | ((inaOK    ? 1 : 0)                      << 4 )
                      | ((bmpOK    ? 1 : 0)                      << 5 )
                      | ((sdOK     ? 1 : 0)                      << 6 )
                      | ((vnOK     ? 1 : 0)                      << 7 );
    frame.servo_deg     = (int8_t)angle;
    frame.insStatus     = vnInsStatus;
    frame.bmp_temp_c100 = (int16_t)(bmpTemp * 100.0f);
    frame.bmp_pres_h10  = (uint16_t)(bmpPres * 10.0f);
    for (uint8_t ch = 0; ch < 3; ch++) {
      frame.bus_mV[ch]   = (uint16_t)(ina_busV[ch] * 1000.0f);
      frame.cur_mA10[ch] = (int16_t)(ina_curMA[ch] * 10.0f);
    }
    frame.yaw_d10  = (int16_t)(vnYaw   * 10.0f);
    frame.pit_d10  = (int16_t)(vnPitch * 10.0f);
    frame.rol_d10  = (int16_t)(vnRoll  * 10.0f);
    frame.gx_mrad  = (int16_t)(vnGyroX * 1000.0f);
    frame.gy_mrad  = (int16_t)(vnGyroY * 1000.0f);
    frame.gz_mrad  = (int16_t)(vnGyroZ * 1000.0f);
    frame.gnssFix  = vnGnssFix;
    frame.numSats  = vnNumSats;
    frame.lat_e6   = (int32_t)(vnLat * 1e6);
    frame.lon_e6   = (int32_t)(vnLon * 1e6);
    frame.alt_dm   = (int16_t)(vnAlt  * 10.0);
    frame.velN_dm  = (int16_t)(vnVelN * 10.0f);
    frame.velE_dm  = (int16_t)(vnVelE * 10.0f);
    frame.velD_dm  = (int16_t)(vnVelD * 10.0f);

    rf95.send((uint8_t*)&frame, sizeof(LoRaFrame));
    rf95.waitPacketSent();
  }
}
