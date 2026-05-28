#pragma once
#include <Wire.h>
#include <Adafruit_BMP3XX.h>
#include <SPI.h>
#include <SdFat.h>
#include <RH_RF95.h>

// ── Addresses / registers ─────────────────────────────────────
#define INA3221_ADDR          0x40
#define BMP390_ADDR           0x77
#define INA3221_REG_CONFIG    0x00
#define INA3221_REG_CH1_SHUNT 0x01
#define INA3221_REG_CH1_BUS   0x02
#define SHUNT_OHMS            0.1f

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

// Gain-scheduling airspeed breakpoints (m/s)
#define GAIN_SCHED_V1   80.0f
#define GAIN_SCHED_V2  200.0f

// ── Airbrakes (SERVO2_PIN) ────────────────────────────────────
// TODO: calibrate AIRBRAKE_PULSE_NEUTRAL on the bench.
//       Physical closed position ≠ 1500 µs — measure mechanically.
//       Maximum deployment is AIRBRAKE_ANGLE_MAX_DEG degrees from NEUTRAL.
#define AIRBRAKE_PULSE_NEUTRAL  1500  // µs — placeholder, requires bench calibration
#define AIRBRAKE_ANGLE_MAX_DEG    30  // degrees from neutral at full open

// ── LoRa ──────────────────────────────────────────────────────
#define LORA_CS            10
#define LORA_RST            9
#define LORA_DIO0          25
#define LORA_FREQ_MHZ    868.0
#define LORA_TX_POWER_DBM  20
#define LORA_MODEM_CONFIG  RH_RF95::Bw500Cr45Sf128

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
#define LORA_TX_MS   100

// ── Opto debounce ─────────────────────────────────────────────
// Require this many consecutive matching readings before accepting
// any state transition.  3 × 25 ms = 75 ms — long enough to reject
// EMI/vibration glitches from the motor, short enough to catch real events.
#define OPTO_DEBOUNCE_TICKS  3

// ── I2C watchdog ──────────────────────────────────────────────
// Teensy Wire library: if a transaction hangs for this long it
// returns an error instead of blocking forever.
#define I2C_TIMEOUT_US  5000   // 5 ms (400 kHz bus, longest legal frame ≈ 0.5 ms)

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
#pragma pack(1)
struct LoRaFrame {
  uint32_t t_ms;
  uint8_t  flags;        // b0=cam1 b1=cam2 b2=buz b3=opto b4=inaOK b5=bmpOK b6=sdOK b7=vnOK
  uint8_t  flightFlags;  // b0=unarmed b1=armed b2=flight b3=parachute b4=touchdown
  int8_t   canard_deg;   // canard deflection (degrees, signed)
  int8_t   airbrake_deg; // airbrake angle from neutral (degrees, 0..30)
  uint16_t insStatus;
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

// canard.ino
extern float canardAngleDeg;
extern float rollTracked;      // unwrapped roll from 0 at LQI activation (degrees)

// airbrake.ino
extern float airbrakeAngleDeg;
