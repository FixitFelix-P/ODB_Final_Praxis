#include "config.h"

bool     vnOK        = false;
uint16_t vnInsStatus = 0;
float    vnYaw = 0,   vnPitch = 0, vnRoll  = 0;
float    vnGyroX = 0, vnGyroY = 0, vnGyroZ = 0;
float    vnAccX  = 0, vnAccY  = 0, vnAccZ  = 0;
double   vnLat   = 0, vnLon   = 0, vnAlt   = 0;
float    vnVelN  = 0, vnVelE  = 0, vnVelD  = 0;
uint8_t  vnGnssFix = 0, vnNumSats = 0;
uint32_t vnLastRx  = 0;
uint32_t vnAsciiCount = 0, vnBinCount = 0;
uint32_t vnAsciiHz    = 0, vnBinHz    = 0;

static uint8_t  vnRxExtra[VN_RX_EXTRA_BUF];
static uint8_t  binBuf[BIN2_LEN];
static uint16_t binIdx       = 0;
static bool     binInProgress = false;
static char     vnRxBuf[VN_RX_BUF];
static uint16_t vnRxIdx       = 0;
static bool     asciiInProgress = false;

// ── Low-level command helpers ─────────────────────────────────
static uint8_t vnXorCs(const char* s, uint16_t len) {
  uint8_t cs = 0;
  for (uint16_t i = 0; i < len; i++) cs ^= (uint8_t)s[i];
  return cs;
}

static void vnSendCmd(const char* payload) {
  char buf[160];
  snprintf(buf, sizeof(buf), "$%s*%02X\r\n", payload,
           vnXorCs(payload, strlen(payload)));
  Serial1.print(buf);
}

// CRC-16-CCITT (poly 0x1021, init 0) — VN-200 ICD reference implementation
static uint16_t vnBinCrc(const uint8_t* data, uint16_t len) {
  uint16_t crc = 0;
  for (uint16_t i = 0; i < len; i++) {
    crc = (uint16_t)(((crc >> 8) & 0xFF) | (crc << 8));
    crc ^= data[i];
    crc ^= (uint16_t)((crc & 0xFF) >> 4);
    crc ^= (uint16_t)(crc << 12);
    crc ^= (uint16_t)((crc & 0xFF) << 5);
  }
  return crc;
}

// ── ASCII checksum verification ───────────────────────────────
// NMEA-style: XOR of all bytes between '$' and '*' (exclusive).
// Returns true only if the two-hex-digit suffix matches.
// Corrupted frames are silently dropped; stale globals keep their
// last good values — much safer than accepting garbage into the LQR.
static bool vnVerifyAsciiCs(const char* sentence) {
  const char* p    = sentence + 1;          // skip leading '$'
  const char* star = strchr(p, '*');
  if (!star || (star - sentence) < 2) return false;
  uint8_t computed = vnXorCs(p, (uint16_t)(star - p));
  uint8_t received = (uint8_t)strtol(star + 1, nullptr, 16);
  return computed == received;
}

// ── ASCII / binary parsers ────────────────────────────────────
static void vnParseYMR(const char* sentence) {
  char work[VN_RX_BUF];
  strncpy(work, sentence, sizeof(work) - 1);
  work[sizeof(work) - 1] = '\0';
  char* star = strchr(work, '*');
  if (star) *star = '\0';
  float mx, my, mz;
  unsigned int status = 0;
  // Trailing ",S%x" matches the INS Status word appended by Reg 30
  // (AsciiAppendStatus=Ins) — format "$VNYMR,...,S<4hex>*CS". It is OPTIONAL:
  // if the firmware doesn't append it, sscanf returns 12 and attitude still
  // parses. NEVER gate the control data (accel/gyro) on the status field.
  int n = sscanf(work, "$VNYMR,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,S%x",
                 &vnYaw, &vnPitch, &vnRoll,
                 &mx, &my, &mz,
                 &vnAccX, &vnAccY, &vnAccZ,
                 &vnGyroX, &vnGyroY, &vnGyroZ,
                 &status);
  if (n >= 12) {
    vnOK     = true;
    vnLastRx = millis();
    vnAsciiCount++;
    if (n >= 13) vnInsStatus = (uint16_t)status;   // INS status when appended
  }
}

static void vnDispatchAscii(const char* sentence) {
  if (!vnVerifyAsciiCs(sentence)) return;   // drop corrupt frames
  if (strncmp(sentence, "$VNYMR", 6) == 0) vnParseYMR(sentence);
}

static void vnDispatchBin2() {
  if (vnBinCrc(&binBuf[1], BIN2_LEN - 1) != 0) return;
  if (binBuf[1] != 0x08 || binBuf[2] != 0xB8 || binBuf[3] != 0x00) return;

  // Message layout (VN-200 ICD, GNSS group 0x08, field selector 0x00B8):
  //   [0] 0xFA  [1] group 0x08  [2-3] fields 0x00B8 (NumSats,Fix,PosLla,VelNed)
  //   [4] NumSats u8   [5] GnssFix u8
  //   [6-13] lat f64   [14-21] lon f64   [22-29] alt f64
  //   [30-33] velN f32 [34-37] velE f32  [38-41] velD f32   [42-43] CRC-16
  double lat, lon, alt;
  float  vN, vE, vD;
  memcpy(&lat, &binBuf[6],  8);
  memcpy(&lon, &binBuf[14], 8);
  memcpy(&alt, &binBuf[22], 8);
  memcpy(&vN,  &binBuf[30], 4);
  memcpy(&vE,  &binBuf[34], 4);
  memcpy(&vD,  &binBuf[38], 4);

  vnNumSats = binBuf[4];
  vnGnssFix = binBuf[5];
  vnLat = lat;  vnLon = lon;  vnAlt = alt;
  vnVelN = vN;  vnVelE = vE;  vnVelD = vD;
  vnLastRx = millis();
  vnBinCount++;
}

// Unified demultiplexer: ASCII ($...\r\n) + Binary (0xFA ...) on Serial1
void vnReadSerial() {
  while (Serial1.available()) {
    uint8_t b = (uint8_t)Serial1.read();

    if (binInProgress) {
      binBuf[binIdx++] = b;
      if (binIdx >= BIN2_LEN) {
        vnDispatchBin2();
        binInProgress = false;
        binIdx = 0;
      }
      continue;
    }

    if (asciiInProgress) {
      if (vnRxIdx < VN_RX_BUF - 1) vnRxBuf[vnRxIdx++] = (char)b;
      if (b == '\n' || b == '\r') {
        vnRxBuf[vnRxIdx] = '\0';
        while (vnRxIdx > 0 &&
               (vnRxBuf[vnRxIdx-1] == '\r' || vnRxBuf[vnRxIdx-1] == '\n'))
          vnRxBuf[--vnRxIdx] = '\0';
        if (vnRxIdx > 2 && vnRxBuf[0] == '$') vnDispatchAscii(vnRxBuf);
        vnRxIdx = 0;
        asciiInProgress = false;
      }
      continue;
    }

    if (b == 0xFA) {
      binInProgress = true;
      binIdx = 0;
      binBuf[binIdx++] = b;
    } else if (b == '$') {
      asciiInProgress = true;
      vnRxIdx = 0;
      vnRxBuf[vnRxIdx++] = (char)b;
    }
  }
}

// ── Config ────────────────────────────────────────────────────
static void vnDrain(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { while (Serial1.available()) Serial1.read(); }
}

static void vnConfigureHighFreq() {
  char buf[32];
  snprintf(buf, sizeof(buf), "VNWRG,05,%u", (unsigned)VN_BAUD_FAST);
  vnSendCmd(buf);
  delay(100);
  Serial1.flush();
  Serial1.end();
  Serial1.addMemoryForRead(vnRxExtra, sizeof(vnRxExtra));
  Serial1.setTX(VN_TX_PIN);
  Serial1.setRX(VN_RX_PIN);
  Serial1.begin(VN_BAUD_FAST);
  vnDrain(150);

  vnSendCmd("VNASY,0");
  delay(50); vnDrain(50);

  vnSendCmd("VNWRG,06,14");
  delay(50); vnDrain(50);
  snprintf(buf, sizeof(buf), "VNWRG,07,%u", (unsigned)VN_ASCII_HZ);
  vnSendCmd(buf);
  delay(50); vnDrain(50);

  // Reg 30 (Communication Protocol Control): append the INS Status word to all
  // ASCII messages. Fields: AsciiAppendCount=0, AsciiAppendStatus=2 (Ins),
  // SpiAppendCount=0, SpiAppendStatus=0, AsciiChecksum=1 (8-bit XOR, what the
  // parser uses), SpiChecksum=3, ErrorMode=1 — all ICD defaults except field 1.
  // VNYMR then reads "$VNYMR,<...>,S<4hex>*CS"; parsed in vnParseYMR.
  vnSendCmd("VNWRG,30,0,2,0,0,1,3,1");
  delay(50); vnDrain(50);

  snprintf(buf, sizeof(buf), "VNWRG,76,1,%u,08,00B8", (unsigned)VN_BIN_GPS_DIV);
  vnSendCmd(buf);
  delay(50); vnDrain(50);

  vnSendCmd("VNWRG,75,0,0,00");
  delay(50); vnDrain(50);
  vnSendCmd("VNWRG,77,0,0,00");
  delay(50); vnDrain(50);

  vnSendCmd("VNASY,1");
  delay(50); vnDrain(50);
}

void vnInitSerial() {
  Serial1.addMemoryForRead(vnRxExtra, sizeof(vnRxExtra));
  Serial1.setTX(VN_TX_PIN);
  Serial1.setRX(VN_RX_PIN);
  Serial1.begin(VN_BAUD_DEFAULT);
  delay(VN_BOOT_MS);
  while (Serial1.available()) Serial1.read();
  vnConfigureHighFreq();
}

// ── Per-second rate counter (call once per loop tick) ─────────
void vnRateUpdate(uint32_t now) {
  // Freshness watchdog: if the INS has gone quiet, drop vnOK so consumers
  // (canard controller) fail safe instead of acting on frozen attitude/rate.
  // vnOK is re-asserted by the parser as soon as a valid frame arrives again.
  if (vnOK && vnLastRx != 0 && (now - vnLastRx) > VN_STALE_MS) vnOK = false;

  static uint32_t tRate = 0, lastAscii = 0, lastBin = 0;
  if (now - tRate >= 1000) {
    vnAsciiHz = vnAsciiCount - lastAscii;
    vnBinHz   = vnBinCount   - lastBin;
    lastAscii = vnAsciiCount;
    lastBin   = vnBinCount;
    tRate     = now;
  }
}
