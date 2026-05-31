#pragma once
#include <Wire.h>
#include <Adafruit_BMP3XX.h>
#include <SPI.h>
#include <SdFat.h>
#include <RH_RF95.h>

// ═══════════════════════════════════════════════════════════════════════════
//  ⚙  FLIGHT TUNABLES — set these for YOUR vehicle before flight. Everything
//     else in this file is hardware wiring / protocol and rarely changes.
//
//   SERVOS    CANARD_PULSE_NEUTRAL ....... bench-measured canard mechanical 0°
//             AIRBRAKE_PULSE_CLOSED/OPEN . bench-measured airbrake endpoints
//   CANARD    CANARD_ROLL_TARGET_DEG ..... commanded roll angle from activation
//             CANARD_ANGLE_MAX_DEG ....... physical travel limit (±deg)
//             GAIN_SCHED_V1 / V2 ......... airspeed gain-schedule breakpoints
//             LQR gains  →  canard.ino   LQR_GAINS[][]
//   AIRBRAKE  schedule   →  airbrake.ino AIRBRAKE_TABLE[]   (from your sim)
//   RECOVERY  TOUCHDOWN_* below.  Chute timeline + baro apogee → sequencer.h
//   BARO      SEA_LEVEL_HPA .............. launch-site QNH (logged altitude)
//   POWER     LOW_BATT_SHUTDOWN_V, SHUNT_OHMS
//   RADIO     LORA_FREQ_MHZ / _TX_POWER_DBM / _TX_MS / _TX_MS_IDLE
//   TELEM     TELEM_OFF_AFTER_TD_MS ...... downlink auto-off after touchdown
// ═══════════════════════════════════════════════════════════════════════════

// ── Addresses / registers ─────────────────────────────────────
#define INA3221_ADDR          0x40
#define BMP390_ADDR           0x77
#define INA3221_REG_CONFIG    0x00
#define INA3221_REG_CH1_SHUNT 0x01
#define INA3221_REG_CH1_BUS   0x02
#define SHUNT_OHMS            0.1f      // ⚙ INA3221 shunt resistor (ohms)
#define SEA_LEVEL_HPA         1013.25f  // ⚙ launch-site QNH for logged baro altitude

// ── Pins ──────────────────────────────────────────────────────
#define CAM1_PIN        23
#define CAM2_PIN        22
#define CAM_PULSE_MS   200
#define OPTO_PIN        41
#define BUZZER_PIN      40
#define LED_ON_MS     3000
#define LED_STEP_MS    500
#define SERVO1_PIN      37   // Canard fins
#define SERVO2_PIN      36   // Airbrakes

// Digital servo timing (applies to both servo types used here)
// Datasheet: 900–2100 µs, 333 Hz refresh, electrical center ~1520 µs
// Position map (linear): -50° → 1000 µs | 0° → 1500 µs | +50° → 2000 µs → 10 µs/°
#define SERVO_FREQ_HZ     333
#define SERVO_PULSE_MIN   900
#define SERVO_PULSE_MAX  2100
#define SERVO_PULSE_N50  1000
#define SERVO_PULSE_0    1500
#define SERVO_PULSE_P50  2000
#define US_PER_DEG         10   // µs per degree of deflection

// ── Canard fins (SERVO1_PIN) ──────────────────────────────────
// TODO: calibrate CANARD_PULSE_NEUTRAL on the bench.
//       Datasheet electrical center is 1520 µs; mechanical neutral will differ
//       depending on the linkage geometry — measure and update this constant.
#define CANARD_PULSE_NEUTRAL  1500   // µs — placeholder, requires bench calibration
#define CANARD_INT_LIMIT       20.0f  // degrees — integrator anti-windup clamp
#define CANARD_ANGLE_MAX_DEG   12.0f  // degrees — physical travel limit (±12°)
#define CANARD_FLIGHT_DELAY_MS 4000   // ms after FLIGHT entry before loop activates
#define CANARD_ROLL_TARGET_DEG 90.0f  // ⚙ commanded roll from activation (deg) —
                                      // the LQI drives the unwrapped roll to this

// Gain-scheduling airspeed breakpoints (m/s)
#define GAIN_SCHED_V1   80.0f
#define GAIN_SCHED_V2  200.0f

// ── Airbrakes (SERVO2_PIN) ────────────────────────────────────
// Bench-calibrated mechanical endpoints:
//   1290 µs → fermé / fully closed (drag-neutral, flush with body)
//   1700 µs → ouvert / fully open  (maximum deployment)
// The trajectory table in airbrake.ino schedules deployment in degrees
// 0..AIRBRAKE_ANGLE_MAX_DEG; firmware interpolates linearly between
// CLOSED and OPEN, so AIRBRAKE_ANGLE_MAX_DEG is the table's "full open"
// reference, not a true mechanical angle.
#define AIRBRAKE_PULSE_CLOSED  1290   // µs — bench-calibrated shut
#define AIRBRAKE_PULSE_OPEN    1700   // µs — bench-calibrated open
#define AIRBRAKE_ANGLE_MAX_DEG    30  // "full deployment" reference for the table

// ── LoRa ──────────────────────────────────────────────────────
// Band choice: the EU 869.4–869.65 MHz sub-band allows up to 500 mW ERP at
// 10% duty cycle — far better for a downlink than the 25 mW / 1% general band.
// The RFM95W maxes out at +20 dBm (100 mW), well under the 500 mW cap.
//   • Centre 869.525 MHz (middle of the 250 kHz sub-band).
//   • BW250 keeps the occupied bandwidth inside 869.4–869.65 (BW500 would spill
//     out of the high-power allocation, so it is NOT usable here).
//   • SF7/CR4-5 → ~51 ms airtime for the 50 B frame; at LORA_TX_MS=700 that is
//     ~7.3% duty, safely under the 10% limit. (See initLoRa() for the registers.)
#define LORA_CS            10
#define LORA_RST            9
#define LORA_DIO0          25
#define LORA_FREQ_MHZ      869.525   // centre of the 869.4–869.65 MHz hi-power band
#define LORA_TX_POWER_DBM  20        // 100 mW (RFM95W max) — << 500 mW band limit
// SX1276 RegModemConfig1/2/3 for BW250 / CR4-5 / SF7, explicit header, CRC on.
#define LORA_MODEM_REG_1D  0x82
#define LORA_MODEM_REG_1E  0x74
#define LORA_MODEM_REG_26  0x04

// ── SD ────────────────────────────────────────────────────────
#define SD_CS    38
#define SD_MOSI  26
#define SD_MISO  39
#define SD_SCK   27
#define SD_FREQ  SD_SCK_MHZ(16)

// ── VN-200 ────────────────────────────────────────────────────
#define VN_TX_PIN         1
#define VN_RX_PIN         0
#define VN_BAUD_DEFAULT  115200
#define VN_BAUD_FAST     230400
#define VN_BOOT_MS       2500
#define VN_RX_EXTRA_BUF  2048
#define VN_ASCII_HZ        40
#define VN_BIN_GPS_DIV    160
#define BIN2_LEN           44
#define VN_RX_BUF         256

// ── Timing ────────────────────────────────────────────────────
#define LOOP_TICK_MS  25
// LoRa cadence. Airtime is ~51 ms (BW250/SF7, 50 B frame) and must stay under the
// 10% duty-cycle limit of the 869.4–869.65 MHz band (hard floor ≈ 513 ms).
//   LORA_TX_MS      — ARMED and beyond: full-rate flight telemetry.
//                     700 ms → ~1.43 Hz → ~7.3% duty.
//   LORA_TX_MS_IDLE — UNARMED on the pad: slow health heartbeat (same frame,
//                     sent less often). 2000 ms → 0.5 Hz → ~2.6% duty.
// Both modes send the identical frame, so the receiver needs no changes.
#define LORA_TX_MS       700
#define LORA_TX_MS_IDLE  2000

// Shut the LoRa downlink off this long after a CONFIRMED touchdown, to conserve
// battery for the recovery search. The radio is put to sleep (true power-down,
// not just idle); SD logging is cheap and continues until power is removed.
// The 2 min window leaves time for a final GPS fix/bearing before it goes quiet.
// Set to 0 to disable (telemetry stays on after landing).
#define TELEM_OFF_AFTER_TD_MS  (120UL * 1000UL)   // 2 min

// ── VN-200 freshness watchdog ─────────────────────────────────
// If no valid VNYMR/binary frame arrives within this window, vnOK is cleared and
// the canard controller fails safe to neutral. At 40 Hz a healthy link refreshes
// every ~25 ms, so 200 ms = 8 missed frames before we declare the INS stale.
#define VN_STALE_MS  200

// ── Opto debounce ─────────────────────────────────────────────
// Require this many consecutive matching readings before accepting
// any state transition.  3 × 25 ms = 75 ms — long enough to reject
// EMI/vibration glitches from the motor, short enough to catch real events.
#define OPTO_DEBOUNCE_TICKS  3

// ── Sequencer boot-sync handshake ─────────────────────────────
// Teensy's INPUT_PULLUP on OPTO_PIN reads HIGH whenever the sequencer
// isn't actively driving LOW (sequencer late to boot, wire loose, etc.).
// Without a sync gate the SM would see HIGH at boot, debounce it after
// 75 ms, and falsely arm itself before the user touched anything.
//
// We wait until the (raw) OPTO level has been STABLE for this many ticks,
// then seed flightState from that level:
//   stable LOW  → sequencer is in STANDBY/unarmed → start FS_UNARMED
//   stable HIGH → sequencer was already armed at OBC power-up
//                 (per design: the sequencer normally boots before the OBC)
//                 → start FS_ARMED so the next falling edge means FLIGHT.
// 20 × 25 ms = 500 ms covers sequencer-boot lag (I2C + LED self-test).
#define OPTO_BOOT_SYNC_TICKS  20

// ── SD power-fail protection ──────────────────────────────────
// Pre-allocate a contiguous FAT chain at startup so power loss
// mid-flight cannot corrupt the FAT table itself.
// 32 MB covers ~53 min of logging at 40 Hz; adjust to your card.
#define SD_PREALLOC_BYTES    (32UL * 1024UL * 1024UL)

// Sync the directory entry (file size) every N rows so at most
// N × LOOP_TICK_MS ms of metadata is lost on abrupt power loss.
#define SD_SYNC_ROWS         40    // ~1 s at 40 Hz

// ── Low-battery shutdown ──────────────────────────────────────
// Voltage is EMA-filtered before the check so servo-load transients
// (typically 50–200 ms) do not cause false shutdowns.
//
// EMA: filtV += (raw - filtV) / LOW_BATT_EMA_K
//   K=16, dt=25 ms  →  τ ≈ 390 ms
//   A 100 ms servo pulse bleeds through only ~22% — invisible to the check.
//   A genuine drain lasting several seconds passes through fully.
#define LOW_BATT_EMA_K       16

// 2S Li-ion: 4.2 V/cell full, 3.0 V/cell hard cutoff → 6.0 V pack minimum.
// Threshold is set 300 mV above the hard cutoff to allow the regulator
// to execute sdShutdown() before voltage collapses completely.
// If your cells have high internal resistance, raise this slightly.
#define LOW_BATT_SHUTDOWN_V  6.3f  // V on INA3221 CH1 (EMA-filtered)

// ── Flight state machine ──────────────────────────────────────
// Transitions driven by OPTO_PIN level (INPUT_PULLUP, checked every tick):
//   UNARMED   → ARMED      : first HIGH  (safety pin removed)
//   ARMED     → FLIGHT     : next  LOW   (launch connector pulled)
//   FLIGHT    → PARACHUTE  : next  HIGH  (ejection charge sensed)
//   PARACHUTE → TOUCHDOWN  : |accel| ≈ g for TOUCHDOWN_HOLD_MS (on ground)
enum FlightState : uint8_t {
  FS_UNARMED   = 0,
  FS_ARMED     = 1,
  FS_FLIGHT    = 2,
  FS_PARACHUTE = 3,
  FS_TOUCHDOWN = 4
};
#define TOUCHDOWN_G_MIN    8.5f
#define TOUCHDOWN_G_MAX   11.5f
#define TOUCHDOWN_HOLD_MS 2000

// ── LoRa frame (56 B) ─────────────────────────────────────────
// Streamed subset. t_ms, canard_deg and airbrake_deg are intentionally NOT
// downlinked (they remain in the full-rate SD log). insStatus is the VN-200 INS
// Status word (Reg 30 ASCII append). ax/ay/az are the VN-200 body-frame
// accelerometer (specific force) in cm/s².
#pragma pack(1)
struct LoRaFrame {
  uint8_t  flags;        // b0=cam1 b1=cam2 b2=buz b3=optoHigh b4=inaOK b5=bmpOK b6=sdOK b7=vnOK
  uint8_t  flightFlags;  // b0=unarmed b1=armed b2=flight b3=parachute b4=touchdown b5=seqSynced
  uint16_t insStatus;    // VN-200 INS Status: b0-1 Mode (0=NotTracking
                         // 1=Aligning 2=Tracking 3=GnssLost), b2=GnssFix,
                         // b4=ImuErr b5=MagPresErr b6=GnssErr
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
  int16_t  ax_cms2;      // VN-200 body accel X (longitudinal), cm/s²
  int16_t  ay_cms2;      // VN-200 body accel Y, cm/s²
  int16_t  az_cms2;      // VN-200 body accel Z, cm/s²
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

// ── Shared externs ────────────────────────────────────────────

// vn200.ino
extern bool     vnOK;
extern uint16_t vnInsStatus;
extern float    vnYaw, vnPitch, vnRoll;
extern float    vnGyroX, vnGyroY, vnGyroZ;
extern float    vnAccX, vnAccY, vnAccZ;
extern double   vnLat, vnLon, vnAlt;
extern float    vnVelN, vnVelE, vnVelD;
extern uint8_t  vnGnssFix, vnNumSats;
extern uint32_t vnLastRx;
extern uint32_t vnAsciiCount, vnBinCount;
extern uint32_t vnAsciiHz, vnBinHz;

// sensors.ino
extern Adafruit_BMP3XX bmp;
extern bool bmpOK;
extern bool inaOK;

// hardware.ino
extern bool cam1On, cam2On, buzzerOn;
extern const uint8_t LED_PINS[];
extern const uint8_t LED_COUNT;

// telemetry.ino
extern RH_RF95 rf95;
extern bool    loraOK;
extern SdFat   SD_card;
extern SdFile  logFile;
extern bool    sdOK;
extern char    logName[];
void sdShutdown();   // flush + truncate + close — call on low-voltage or clean powerdown

// flight_sm.ino
extern FlightState flightState;
extern uint32_t    flightStartMs;
extern uint32_t    touchdownMs;

// canard.ino
extern float canardAngleDeg;
extern float rollTracked;      // unwrapped roll from 0 at LQI activation (degrees)

// airbrake.ino
extern float airbrakeAngleDeg;
