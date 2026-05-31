// LilyGO TTGO T-Beam v1.2 — LoRa receiver for GIU_firmware LoRaFrame (56 B)
//
// ┌─ Board pinout (T-Beam v1.2, verified) ───────────────────────────┐
// │  SX1276 LoRa   : CS=18  RST=23  DIO0=26  SCK=5  MISO=19  MOSI=27 │
// │  AXP192 PMU    : I2C SDA=21 SCL=22  (addr 0x34)                  │
// │  OLED SSD1306  : same I2C bus       (addr 0x3C)                  │
// │  GPS NEO-6M    : TX=12 (to ESP32 RX) / RX=34 (ESP32-only output) │
// │  User button   : GPIO 38                                         │
// │  Onboard LED   : GPIO 4                                          │
// └──────────────────────────────────────────────────────────────────┘
//
// IMPORTANT (T-Beam v1.x): the LoRa radio is powered through AXP192 LDO2.
// Without enabling LDO2 first, `rf95.init()` WILL fail silently.

#include <Wire.h>
#include <SPI.h>
#include <RH_RF95.h>

// ── LoRa pins (T-Beam v1.2) ───────────────────────────────────
#define LORA_CS    18
#define LORA_RST   23
#define LORA_DIO0  26
#define LORA_SCK    5
#define LORA_MISO  19
#define LORA_MOSI  27

// ── Must match transmitter (giufirmwarehighfreq.ino) ──────────
// 869.525 MHz, BW500/CR4-5/SF7 (controlled-site config; ~500 kHz wide channel).
#define LORA_FREQ_MHZ      869.525
#define LORA_TX_POWER_DBM  20
// SX1276 RegModemConfig1/2/3 for BW500 / CR4-5 / SF7 (RadioHead has no preset).
#define LORA_MODEM_REG_1D  0x92
#define LORA_MODEM_REG_1E  0x74
#define LORA_MODEM_REG_26  0x04

// ── AXP192 PMU (I2C) ──────────────────────────────────────────
#define AXP192_ADDR        0x34
#define AXP192_REG_DCDC13_LDO23_CTRL  0x12
#define AXP192_REG_LDO23_VOLT         0x28
// Bit map of reg 0x12:
//   bit0=DCDC1 (3.3V rail, feeds OLED + logic)
//   bit1=DCDC3
//   bit2=LDO2  (3.3V  → LoRa SX1276)        ◀ mandatory
//   bit3=LDO3  (3.0V  → GPS NEO-6M)         ◀ not needed here but harmless
//   bit4=DCDC2
//   bit6=EXTEN

#define LED_PIN  4

// ── Receiver frame (must be identical to config.h LoRaFrame, 56 B) ───
#pragma pack(1)
struct LoRaFrame {
  uint8_t  flags;        // b0=cam1 b1=cam2 b2=buz b3=opto b4=inaOK b5=bmpOK b6=sdOK b7=vnOK
  uint8_t  flightFlags;  // b0=unarmed b1=armed b2=flight b3=parachute b4=touchdown b5=seqSynced
  uint16_t insStatus;    // b0-1 Mode b2=GnssFix b4=ImuErr b5=MagPresErr b6=GnssErr
  int16_t  bmp_temp_c100;
  uint16_t bmp_pres_h10;
  uint16_t bus_mV[3];
  int16_t  cur_mA10[3];
  int16_t  yaw_d10;
  int16_t  pit_d10;
  int16_t  rol_d10;
  int16_t  gx_mrad;
  int16_t  gy_mrad;
  int16_t  gz_mrad;
  int16_t  ax_cms2;      // body accel X (longitudinal), cm/s²
  int16_t  ay_cms2;      // body accel Y, cm/s²
  int16_t  az_cms2;      // body accel Z, cm/s²
  uint8_t  gnssFix;
  uint8_t  numSats;
  int32_t  lat_e6;
  int32_t  lon_e6;
  int16_t  alt_dm;
  int16_t  velN_dm;
  int16_t  velE_dm;
  int16_t  velD_dm;
};
#pragma pack()

RH_RF95 rf95(LORA_CS, LORA_DIO0);

// ════════════════════════════════════════════════════════════
//  AXP192 helpers — minimal manual I2C, no external library
// ════════════════════════════════════════════════════════════
static bool axpWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(AXP192_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
static uint8_t axpRead(uint8_t reg) {
  Wire.beginTransmission(AXP192_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  Wire.requestFrom((int)AXP192_ADDR, 1);
  return Wire.available() ? Wire.read() : 0xFF;
}

// Enable LDO2 (LoRa), LDO3 (GPS), DCDC1 (3V3 rail) with safe voltages.
static bool axpPowerUpPeripherals() {
  // Probe chip
  Wire.beginTransmission(AXP192_ADDR);
  if (Wire.endTransmission() != 0) return false;

  // Voltages — LDO23 register: high nibble=LDO2, low nibble=LDO3
  //   value = (V − 1.8) / 0.1  → 3.3 V = 0xF, 3.0 V = 0xC
  axpWrite(AXP192_REG_LDO23_VOLT, 0xFC);   // LDO2=3.3V, LDO3=3.0V

  // Enable outputs
  uint8_t v = axpRead(AXP192_REG_DCDC13_LDO23_CTRL);
  v |= (1 << 0)   // DCDC1 (3V3 periph)
     | (1 << 2)   // LDO2  (LoRa) ◀ the one that matters here
     | (1 << 3);  // LDO3  (GPS)
  axpWrite(AXP192_REG_DCDC13_LDO23_CTRL, v);
  delay(20);
  return true;
}

// ════════════════════════════════════════════════════════════
//  Setup
// ════════════════════════════════════════════════════════════
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000);
  Serial.println();
  Serial.println("T-Beam v1.2 LoRa receiver — GIU frame @ 868 MHz");

  // I2C for AXP192 (shared with OLED if you add one later)
  Wire.begin(21, 22, 400000);
  if (!axpPowerUpPeripherals()) {
    Serial.println("ERROR: AXP192 not responding — aborting.");
    while (true) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); }
  }
  Serial.println("AXP192 OK — LDO2 (LoRa) powered.");

  // SPI with T-Beam pin assignments (ESP32 style)
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);

  // Hardware reset pulse (needed after cold start)
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);  delay(10);
  digitalWrite(LORA_RST, HIGH); delay(10);

  if (!rf95.init()) {
    Serial.println("ERROR: rf95.init() failed — check LoRa wiring.");
    while (true) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(250); }
  }
  RH_RF95::ModemConfig cfg = { LORA_MODEM_REG_1D, LORA_MODEM_REG_1E, LORA_MODEM_REG_26 };
  rf95.setModemRegisters(&cfg);
  rf95.setFrequency(LORA_FREQ_MHZ);
  rf95.setTxPower(LORA_TX_POWER_DBM, false);   // PA_BOOST
  Serial.printf("RFM95 ready — %.3f MHz, BW500/CR4-5/SF7, listening...\n",
                LORA_FREQ_MHZ);
}

// ════════════════════════════════════════════════════════════
//  Decode + print frame
// ════════════════════════════════════════════════════════════
static const char* fixName(uint8_t f) {
  switch (f) {
    case 0: return "NoFix";
    case 1: return "TimeOnly";
    case 2: return "2D";
    case 3: return "3D";
    case 4: return "SBAS";
    case 7: return "RTKFloat";
    case 8: return "RTKFixed";
    default: return "?";
  }
}

// VN-200 INS Status mode (bits 0-1 of insStatus)
static const char* insModeName(uint8_t m) {
  switch (m) {
    case 0: return "NotTracking";
    case 1: return "Aligning";
    case 2: return "Tracking";
    case 3: return "GnssLost";
    default: return "?";
  }
}

static void printFrame(const LoRaFrame& f, int16_t rssi, int16_t snr) {
  Serial.printf("--- frame  RSSI=%d dBm  SNR=%d dB ---\n", rssi, snr);
  Serial.printf(" flags=0x%02X  flightFlags=0x%02X\n", f.flags, f.flightFlags);
  Serial.printf(" INS   status=0x%04X  mode=%s%s%s%s\n",
                f.insStatus, insModeName(f.insStatus & 0x03),
                (f.insStatus & (1u << 4)) ? " IMU_ERR"     : "",
                (f.insStatus & (1u << 5)) ? " MAGPRES_ERR" : "",
                (f.insStatus & (1u << 6)) ? " GNSS_ERR"    : "");
  Serial.printf(" BMP   temp=%.2f°C  pres=%.1f hPa\n",
                f.bmp_temp_c100 / 100.0f, f.bmp_pres_h10 / 10.0f);
  for (uint8_t ch = 0; ch < 3; ch++) {
    Serial.printf(" INA ch%u  %.3f V  %.1f mA\n",
                  ch + 1, f.bus_mV[ch] / 1000.0f, f.cur_mA10[ch] / 10.0f);
  }
  Serial.printf(" ATT   Y=%.1f  P=%.1f  R=%.1f (°)\n",
                f.yaw_d10 / 10.0f, f.pit_d10 / 10.0f, f.rol_d10 / 10.0f);
  Serial.printf(" GYRO  %.3f / %.3f / %.3f rad/s\n",
                f.gx_mrad / 1000.0f, f.gy_mrad / 1000.0f, f.gz_mrad / 1000.0f);
  Serial.printf(" ACCEL X=%.2f Y=%.2f Z=%.2f m/s2\n",
                f.ax_cms2 / 100.0f, f.ay_cms2 / 100.0f, f.az_cms2 / 100.0f);
  Serial.printf(" GNSS  fix=%s(%u)  sats=%u  lat=%.6f  lon=%.6f  alt=%.1f m\n",
                fixName(f.gnssFix), f.gnssFix, f.numSats,
                f.lat_e6 / 1e6, f.lon_e6 / 1e6, f.alt_dm / 10.0f);
  Serial.printf(" VEL   N=%.2f  E=%.2f  D=%.2f m/s\n",
                f.velN_dm / 10.0f, f.velE_dm / 10.0f, f.velD_dm / 10.0f);
}

// ════════════════════════════════════════════════════════════
//  Loop
// ════════════════════════════════════════════════════════════
void loop() {
  if (!rf95.available()) return;

  uint8_t  buf[RH_RF95_MAX_MESSAGE_LEN];
  uint8_t  len = sizeof(buf);
  if (!rf95.recv(buf, &len)) return;

  // Visible heartbeat
  digitalWrite(LED_PIN, HIGH);

  int16_t rssi = rf95.lastRssi();
  int16_t snr  = rf95.lastSNR();

  if (len == sizeof(LoRaFrame)) {
    LoRaFrame f;
    memcpy(&f, buf, sizeof(f));
    printFrame(f, rssi, snr);
  } else {
    Serial.printf("Unexpected length %u (expected %u)\n",
                  (unsigned)len, (unsigned)sizeof(LoRaFrame));
  }

  // Simple rate-meter: frames per second
  static uint32_t winStart = 0;
  static uint32_t winCount = 0;
  winCount++;
  uint32_t now = millis();
  if (now - winStart >= 1000) {
    Serial.printf("[rate] %lu frames/s\n", (unsigned long)winCount);
    winCount = 0;
    winStart = now;
  }

  digitalWrite(LED_PIN, LOW);
}
