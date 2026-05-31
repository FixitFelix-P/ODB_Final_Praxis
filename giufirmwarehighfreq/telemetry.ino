#include "config.h"

RH_RF95 rf95(LORA_CS, LORA_DIO0);
bool    loraOK  = false;
SdFat   SD_card;
SdFile  logFile;
bool    sdOK    = false;
char    logName[] = "LOG.CSV";

// ── SD ────────────────────────────────────────────────────────
void initSD() {
  SPI1.setMOSI(SD_MOSI);
  SPI1.setMISO(SD_MISO);
  SPI1.setSCK(SD_SCK);
  sdOK = SD_card.begin(SdSpiConfig(SD_CS, DEDICATED_SPI, SD_FREQ, &SPI1));
  if (!sdOK) return;

  bool isNew = !SD_card.exists(logName);

  // New file: open at position 0 so preAllocate() can claim a contiguous
  // FAT chain before any data is written.
  // Existing file: open with O_APPEND and skip preAllocate (chain already set).
  uint8_t flags = isNew ? (O_WRONLY | O_CREAT) : (O_WRONLY | O_APPEND);
  if (!logFile.open(logName, flags)) { sdOK = false; return; }

  if (isNew) {
    // ── Pre-allocate the FAT chain ───────────────────────────
    // Writing the entire FAT chain once at boot means a mid-flight
    // power cut can never corrupt the FAT itself — only the directory
    // entry (file size) can be stale, which is recoverable.
    if (!logFile.preAllocate(SD_PREALLOC_BYTES)) {
      // SD card is full or too fragmented for a contiguous allocation.
      // FAT chain will grow dynamically — power-fail protection is reduced
      // but logging continues.  Free space or use a fresh card before flight.
      Serial.println("WARN: SD preAllocate failed — FAT not pre-allocated");
    }

    // opto_high: raw OPTO_PIN level (1 = HIGH = sequencer armed or deployed,
    //            0 = LOW = sequencer unarmed or in flight).
    // seq_synced: 1 once the OBC's flight SM has handshaken with the sequencer.
    logFile.println("t_ms,CAM1,CAM2,BUZZER,opto_high,"
                    "canard_deg,airbrake_deg,"
                    "CH1_bus_V,CH1_cur_mA,CH2_bus_V,CH2_cur_mA,"
                    "CH3_bus_V,CH3_cur_mA,temp_C,pressure_hPa,altitude_m,"
                    "ins_mode,yaw,pitch,roll,gyroX,gyroY,gyroZ,"
                    "gnssFix,numSats,vn_lat,vn_lon,vn_alt,velN,velE,velD,"
                    "vnAsciiHz,vnBinHz,"
                    "fs_unarmed,fs_armed,fs_flight,fs_parachute,fs_touchdown,seq_synced");
  }
  // logFile stays open for the session — sdLog() writes directly into it.
}

// Flush, fix the file size, and close cleanly.
// Call this on low-voltage detection or from DUMP/LIST commands.
void sdShutdown() {
  if (!sdOK || !logFile.isOpen()) return;
  logFile.sync();
  // truncate() corrects the directory entry so the file shows actual bytes
  // written, not the full pre-allocated size.
  logFile.truncate(logFile.curPosition());
  logFile.close();
  sdOK = false;
}

void sdLog(uint32_t now, bool optoHigh,
           float* busV, float* curMA,
           float bmpTemp, float bmpPres, float bmpAlt) {
  if (!sdOK) return;

  // ── Low-voltage protection (EMA-filtered) ───────────────────
  // Raw voltage is low-pass filtered (τ ≈ 390 ms) so servo-load
  // transients — which last 50–200 ms and can sag 0.5–1 V on a
  // 2S Li-ion — bleed through by only ~22% and never trip the
  // threshold.  A genuine battery drain taking several seconds
  // passes through fully and triggers a clean shutdown.
  if (inaOK && busV[0] > 0.5f) {
    static float filtVbat = -1.0f;
    if (filtVbat < 0.0f) filtVbat = busV[0];   // seed on first valid reading
    filtVbat += (busV[0] - filtVbat) * (1.0f / LOW_BATT_EMA_K);
    if (filtVbat < LOW_BATT_SHUTDOWN_V) {
      sdShutdown();
      return;
    }
  }

  uint8_t ff = flightStateFlags();

  logFile.print(now);                    logFile.print(',');
  logFile.print(cam1On);                 logFile.print(',');
  logFile.print(cam2On);                 logFile.print(',');
  logFile.print(buzzerOn);               logFile.print(',');
  logFile.print(optoHigh ? 1 : 0);      logFile.print(',');
  logFile.print(canardAngleDeg, 2);      logFile.print(',');
  logFile.print(airbrakeAngleDeg, 2);    logFile.print(',');
  logFile.print(busV[0], 3);             logFile.print(',');
  logFile.print(curMA[0], 2);            logFile.print(',');
  logFile.print(busV[1], 3);             logFile.print(',');
  logFile.print(curMA[1], 2);            logFile.print(',');
  logFile.print(busV[2], 3);             logFile.print(',');
  logFile.print(curMA[2], 2);            logFile.print(',');
  logFile.print(bmpTemp, 2);             logFile.print(',');
  logFile.print(bmpPres, 2);             logFile.print(',');
  logFile.print(bmpAlt, 1);              logFile.print(',');
  logFile.print(vnInsStatus & 0x03);     logFile.print(',');
  logFile.print(vnYaw, 2);               logFile.print(',');
  logFile.print(vnPitch, 2);             logFile.print(',');
  logFile.print(vnRoll, 2);              logFile.print(',');
  logFile.print(vnGyroX, 4);             logFile.print(',');
  logFile.print(vnGyroY, 4);             logFile.print(',');
  logFile.print(vnGyroZ, 4);             logFile.print(',');
  logFile.print(vnGnssFix);              logFile.print(',');
  logFile.print(vnNumSats);              logFile.print(',');
  logFile.print(vnLat, 8);              logFile.print(',');
  logFile.print(vnLon, 8);              logFile.print(',');
  logFile.print(vnAlt, 2);              logFile.print(',');
  logFile.print(vnVelN, 3);             logFile.print(',');
  logFile.print(vnVelE, 3);             logFile.print(',');
  logFile.print(vnVelD, 3);             logFile.print(',');
  logFile.print(vnAsciiHz);             logFile.print(',');
  logFile.print(vnBinHz);               logFile.print(',');
  logFile.print((ff >> 0) & 1);         logFile.print(',');
  logFile.print((ff >> 1) & 1);         logFile.print(',');
  logFile.print((ff >> 2) & 1);         logFile.print(',');
  logFile.print((ff >> 3) & 1);         logFile.print(',');
  logFile.print((ff >> 4) & 1);         logFile.print(',');
  logFile.println((ff >> 5) & 1);

  // ── Periodic directory-entry sync ───────────────────────────
  // sync() updates the file-size field so at most SD_SYNC_ROWS × LOOP_TICK_MS
  // of *metadata* is lost if power dies between syncs. Data sectors written
  // since the last sync are protected by the pre-allocated FAT chain.
  static uint32_t rowsSinceSync = 0;
  if (++rowsSinceSync >= SD_SYNC_ROWS) {
    logFile.sync();
    rowsSinceSync = 0;
  }
}

// ── LoRa ─────────────────────────────────────────────────────
void initLoRa() {
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);  delay(10);
  digitalWrite(LORA_RST, HIGH); delay(10);
  if (rf95.init()) {
    // BW250/CR4-5/SF7 (custom — RadioHead has no BW250 preset) so the occupied
    // bandwidth fits inside the 869.4–869.65 MHz high-power sub-band.
    RH_RF95::ModemConfig cfg = { LORA_MODEM_REG_1D, LORA_MODEM_REG_1E, LORA_MODEM_REG_26 };
    rf95.setModemRegisters(&cfg);
    rf95.setFrequency(LORA_FREQ_MHZ);
    rf95.setTxPower(LORA_TX_POWER_DBM, false);   // PA_BOOST → 100 mW
    loraOK = true;
  }
}

void loraTransmit(uint32_t now, bool optoHigh,
                  float* busV, float* curMA,
                  float bmpTemp, float bmpPres, float bmpAlt) {
  // Permanent shut-off: TELEM_OFF_AFTER_TD_MS after a confirmed touchdown, sleep
  // the radio (real power-down) and stop transmitting to save battery for the
  // recovery search. FS_TOUCHDOWN is terminal, so this never un-latches in flight.
  if (TELEM_OFF_AFTER_TD_MS && flightState == FS_TOUCHDOWN && touchdownMs != 0 &&
      (now - touchdownMs) >= TELEM_OFF_AFTER_TD_MS) {
    static bool radioSlept = false;
    if (loraOK && !radioSlept) { rf95.sleep(); radioSlept = true; }
    return;
  }

  static uint32_t tLora = 0;
  // Two cadences, one frame: a slow health heartbeat while UNARMED (on the pad —
  // lets you watch battery, GPS fix/sat count and baro at ~0.5 Hz without
  // hammering the channel), then full rate once ARMED and through the rest of the
  // flight. Only the interval changes, so the receiver is unaffected.
  uint32_t interval = (flightState == FS_UNARMED) ? LORA_TX_MS_IDLE : LORA_TX_MS;
  if (!loraOK || (now - tLora < interval)) return;
  tLora = now;

  LoRaFrame f;
  f.flags       = ((cam1On    ? 1 : 0)      )
                | ((cam2On    ? 1 : 0) << 1 )
                | ((buzzerOn  ? 1 : 0) << 2 )
                | ((optoHigh  ? 1 : 0) << 3 )
                | ((inaOK     ? 1 : 0) << 4 )
                | ((bmpOK     ? 1 : 0) << 5 )
                | ((sdOK      ? 1 : 0) << 6 )
                | ((vnOK      ? 1 : 0) << 7 );
  f.flightFlags  = flightStateFlags();
  f.insStatus     = vnInsStatus;
  f.bmp_temp_c100 = (int16_t)(bmpTemp * 100.0f);
  f.bmp_pres_h10  = (uint16_t)(bmpPres * 10.0f);
  for (uint8_t ch = 0; ch < 3; ch++) {
    f.bus_mV[ch]   = (uint16_t)(busV[ch] * 1000.0f);
    f.cur_mA10[ch] = (int16_t)(curMA[ch] * 10.0f);
  }
  f.yaw_d10  = (int16_t)(vnYaw   * 10.0f);
  f.pit_d10  = (int16_t)(vnPitch * 10.0f);
  f.rol_d10  = (int16_t)(vnRoll  * 10.0f);
  f.gx_mrad  = (int16_t)(vnGyroX * 1000.0f);
  f.gy_mrad  = (int16_t)(vnGyroY * 1000.0f);
  f.gz_mrad  = (int16_t)(vnGyroZ * 1000.0f);
  f.ax_cms2  = (int16_t)(vnAccX * 100.0f);   // body accel, cm/s²
  f.ay_cms2  = (int16_t)(vnAccY * 100.0f);
  f.az_cms2  = (int16_t)(vnAccZ * 100.0f);
  f.gnssFix  = vnGnssFix;
  f.numSats  = vnNumSats;
  f.lat_e6   = (int32_t)(vnLat * 1e6);
  f.lon_e6   = (int32_t)(vnLon * 1e6);
  f.alt_dm   = (int16_t)(vnAlt  * 10.0);
  f.velN_dm  = (int16_t)(vnVelN * 10.0f);
  f.velE_dm  = (int16_t)(vnVelE * 10.0f);
  f.velD_dm  = (int16_t)(vnVelD * 10.0f);
  rf95.send((uint8_t*)&f, sizeof(LoRaFrame));
  // No waitPacketSent() — TX runs in background at this cadence
}
