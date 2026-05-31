// Teensy 4.1 — GIU firmware HIGH-FREQ variant
// Fixes the "VN-200 stuck at a few Hz" problem.
//
// Root causes addressed (VN-200 ICD):
//  • Register 7 (ADOF) accepts ONLY: 1, 2, 4, 5, 10, 20, 25, 40, 50, 100, 200 Hz.
//    Any other integer is silently rejected → unit stays at previous rate.
//  • A single ASCII async stream can't deliver GPS @ 5 Hz + attitude @ 40 Hz.
//    Solution: use Binary Output (Register 76) alongside the ASCII stream.
//      divisor 20  → 40 Hz   (attitude/IMU ASCII via VNYMR)
//      divisor 160 → 5 Hz    (GPS binary)
//  • 115200 baud is too tight at 40 Hz → bumped to 230400 (Reg 5).
//
// File layout:
//   config.h       — #defines, LoRaFrame struct, FlightState enum, externs
//   vn200.ino      — VN-200 UART protocol, parser, high-freq config
//   sensors.ino    — INA3221 + BMP390
//   hardware.ino   — servos, cameras, LEDs, buzzer, serial command handler
//   flight_sm.ino  — optocoupler-driven flight state machine
//   canard.ino     — LQR + integral controller with 3-set gain scheduling
//   airbrake.ino   — time-table airbrake deployment sequence
//   telemetry.ino  — SD CSV logger + LoRa transmitter

#include "config.h"

// ════════════════════════════════════════════════════════════
void setup() {
  initHardware();

  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  vnInitSerial();   // Serial1 @ default baud → configure VN-200 high-freq
  initSensors();    // Wire + INA3221 + BMP390
  initLoRa();       // RFM95W reset + configure
  initSD();         // SPI1 + open/create LOG.CSV

  ledStartupSequence();  // LED cascade, then 3 s buzzer
}

// ════════════════════════════════════════════════════════════
void loop() {
  vnReadSerial();   // drain Serial1 every iteration (not just on tick)
  handleSerial();   // USB command handler

  static uint32_t tLoop = 0;
  uint32_t now = millis();
  if (now - tLoop < LOOP_TICK_MS) return;
  // Fixed-rate scheduling: advance by exactly one tick so the control loop holds
  // ~40 Hz instead of drifting with the body's execution time. If a long stall
  // (SD erase, blocking baro read) left us more than a tick behind, resync to
  // now rather than burst-running several ticks to catch up.
  tLoop += LOOP_TICK_MS;
  if (now - tLoop > LOOP_TICK_MS) tLoop = now;

  bool optoHigh = (digitalRead(OPTO_PIN) == HIGH);

  float busV[3] = {0}, curMA[3] = {0};
  float bmpTemp = 0, bmpPres = 0, bmpAlt = 0;
  sensorsRead(busV, curMA, &bmpTemp, &bmpPres, &bmpAlt);

  vnRateUpdate(now);
  flightSMUpdate(optoHigh, vnAccX, vnAccY, vnAccZ);
  canardUpdate(now);
  airbrakeUpdate(now);

  sdLog(now, optoHigh, busV, curMA, bmpTemp, bmpPres, bmpAlt);
  loraTransmit(now, optoHigh, busV, curMA, bmpTemp, bmpPres, bmpAlt);
}
