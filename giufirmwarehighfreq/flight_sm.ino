#include "config.h"

FlightState flightState  = FS_UNARMED;
uint32_t    flightStartMs = 0;   // set when ARMED → FLIGHT; used by airbrake timer
uint32_t    touchdownMs   = 0;   // set when entering FS_TOUCHDOWN; telemetry-off timer

// True once the OBC has handshaken with the sequencer at boot.
// See OPTO_BOOT_SYNC_TICKS in config.h.
static bool sequencerSynced = false;

void flightSMUpdate(bool optoHigh, float ax, float ay, float az) {
  // ── Boot-sync gate ────────────────────────────────────────
  // Block all transitions until OPTO has been stable long enough to
  // know whether the sequencer is driving the line.  Then seed
  // flightState from the level we observed so the SM advances on the
  // NEXT real edge, not the pull-up default.
  if (!sequencerSynced) {
    static uint8_t syncCnt  = 0;
    static bool    syncLvl  = false;
    static bool    syncInit = false;
    if (!syncInit) {
      syncLvl  = optoHigh;
      syncCnt  = 1;
      syncInit = true;
      return;
    }
    if (optoHigh == syncLvl) {
      if (++syncCnt >= OPTO_BOOT_SYNC_TICKS) {
        flightState     = syncLvl ? FS_ARMED : FS_UNARMED;
        sequencerSynced = true;
      }
    } else {
      syncLvl = optoHigh;
      syncCnt = 1;
    }
    return;
  }

  // Debounce counters — each transition requires OPTO_DEBOUNCE_TICKS
  // consecutive matching readings.  Resets to 0 on any non-matching reading
  // so a single glitch (EMI, vibration) cannot advance the state machine.
  static uint8_t cntArm    = 0;  // consecutive HIGH readings in UNARMED
  static uint8_t cntLaunch = 0;  // consecutive LOW  readings in ARMED
  static uint8_t cntChute  = 0;  // consecutive HIGH readings in FLIGHT

  switch (flightState) {

    case FS_UNARMED:
      if (optoHigh) { if (++cntArm    >= OPTO_DEBOUNCE_TICKS) { flightState = FS_ARMED; cntArm = 0; } }
      else            cntArm    = 0;
      break;

    case FS_ARMED:
      if (!optoHigh) { if (++cntLaunch >= OPTO_DEBOUNCE_TICKS) { flightState = FS_FLIGHT; flightStartMs = millis(); cntLaunch = 0; } }
      else             cntLaunch = 0;
      break;

    case FS_FLIGHT:
      if (optoHigh)  { if (++cntChute  >= OPTO_DEBOUNCE_TICKS) { flightState = FS_PARACHUTE; cntChute = 0; } }
      else             cntChute  = 0;
      break;

    case FS_PARACHUTE: {
      // VN-200 body-frame accel magnitude ≈ g when stationary on ground.
      // Require it to hold for TOUCHDOWN_HOLD_MS to filter chute oscillations.
      // tGset separates "timer running" from "timer value 0" to avoid
      // the false-negative if millis() ever returns exactly 0.
      static bool     tGset = false;
      static uint32_t tG    = 0;
      float mag = sqrtf(ax*ax + ay*ay + az*az);
      if (mag >= TOUCHDOWN_G_MIN && mag <= TOUCHDOWN_G_MAX) {
        if (!tGset) { tG = millis(); tGset = true; }
        else if (millis() - tG >= TOUCHDOWN_HOLD_MS) {
          flightState = FS_TOUCHDOWN;
          touchdownMs = millis();   // start the telemetry-off countdown
        }
      } else {
        tGset = false;
      }
      break;
    }

    case FS_TOUCHDOWN:
      break;
  }
}

// b0..b4: one-hot FlightState
// b5: 1 once the OBC has synced with the sequencer's OPTO line
uint8_t flightStateFlags() {
  uint8_t f = (uint8_t)(1u << (uint8_t)flightState);
  if (sequencerSynced) f |= 0x20;
  return f;
}
