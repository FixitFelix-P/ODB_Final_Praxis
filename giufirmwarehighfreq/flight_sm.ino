#include "config.h"

FlightState flightState  = FS_UNARMED;
uint32_t    flightStartMs = 0;   // set when ARMED → FLIGHT; used by airbrake timer

void flightSMUpdate(bool optoHigh, float ax, float ay, float az) {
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
        else if (millis() - tG >= TOUCHDOWN_HOLD_MS) flightState = FS_TOUCHDOWN;
      } else {
        tGset = false;
      }
      break;
    }

    case FS_TOUCHDOWN:
      break;
  }
}

// One bit per state; exactly one bit set at a time.
// b0=UNARMED  b1=ARMED  b2=FLIGHT  b3=PARACHUTE  b4=TOUCHDOWN
uint8_t flightStateFlags() {
  return (uint8_t)(1u << (uint8_t)flightState);
}
