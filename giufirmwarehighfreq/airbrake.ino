#include "config.h"

float airbrakeAngleDeg = 0.0f;

// ── Opening sequence (time-based) ────────────────────────────
// Time is elapsed milliseconds since flight start (ARMED→FLIGHT transition).
// Angle is "deployment degrees" 0..AIRBRAKE_ANGLE_MAX_DEG, mapped linearly
// onto the bench-calibrated AIRBRAKE_PULSE_CLOSED..AIRBRAKE_PULSE_OPEN range.
//
// TODO: replace placeholder values with your trajectory simulation output.
//       The goal is to hit the target apogee by scheduling drag as a function
//       of time-since-burnout.  Generate the table from sim, paste here.
struct AirbrakePoint {
  uint32_t t_ms;
  float    angle_deg;
};

// CRITICAL TIMING CONSTRAINT: the airbrakes MUST be fully retracted before the
// sequencer's parachute window opens (WINDOW_T1_MS ≈ 7200 ms on the ESP32), so
// the brakes are flush with the body when the chute deploys. The schedule below
// does its work during coast and closes by T+6.5 s, leaving ~700 ms of margin.
// Entries past the deploy point are pointless anyway: the OBC leaves FS_FLIGHT
// the instant the sequencer fires the chute, which forces the brakes closed.
static const AirbrakePoint AIRBRAKE_TABLE[] = {
  {     0,  0.0f },   // T+0 s   — launch; closed through motor burn
  {  3000,  0.0f },   // T+3 s   — ~burnout; still closed
  {  3500, 15.0f },   // T+3.5 s — begin deploying just after burnout
  {  4500, 30.0f },   // T+4.5 s — full open (AIRBRAKE_ANGLE_MAX_DEG)
  {  6000, 30.0f },   // T+6.0 s — hold for drag authority
  {  6500,  0.0f },   // T+6.5 s — fully retracted BEFORE the parachute window
};
static const uint8_t AIRBRAKE_TABLE_LEN =
  (uint8_t)(sizeof(AIRBRAKE_TABLE) / sizeof(AIRBRAKE_TABLE[0]));

// Linear interpolation between table entries
static float airbrakeInterpolate(uint32_t elapsed_ms) {
  if (elapsed_ms <= AIRBRAKE_TABLE[0].t_ms)
    return AIRBRAKE_TABLE[0].angle_deg;

  for (uint8_t i = 1; i < AIRBRAKE_TABLE_LEN; i++) {
    if (elapsed_ms <= AIRBRAKE_TABLE[i].t_ms) {
      float span = (float)(AIRBRAKE_TABLE[i].t_ms - AIRBRAKE_TABLE[i-1].t_ms);
      float frac = (float)(elapsed_ms             - AIRBRAKE_TABLE[i-1].t_ms) / span;
      return AIRBRAKE_TABLE[i-1].angle_deg
           + frac * (AIRBRAKE_TABLE[i].angle_deg - AIRBRAKE_TABLE[i-1].angle_deg);
    }
  }
  return AIRBRAKE_TABLE[AIRBRAKE_TABLE_LEN - 1].angle_deg;
}

// ── Control update (call once per 25 ms tick) ─────────────────
void airbrakeUpdate(uint32_t now) {
  // Only deploy during FLIGHT — hold closed in all other states
  if (flightState != FS_FLIGHT) {
    airbrakeAngleDeg = 0.0f;
    servoWriteUs(SERVO2_PIN, AIRBRAKE_PULSE_CLOSED);
    return;
  }

  uint32_t elapsed = now - flightStartMs;
  float    target  = constrain(airbrakeInterpolate(elapsed),
                               0.0f, (float)AIRBRAKE_ANGLE_MAX_DEG);
  airbrakeAngleDeg = target;

  // Linear map: target=0 → CLOSED, target=MAX → OPEN.
  float   frac = target / (float)AIRBRAKE_ANGLE_MAX_DEG;
  int16_t us   = AIRBRAKE_PULSE_CLOSED
               + (int16_t)(frac * (AIRBRAKE_PULSE_OPEN - AIRBRAKE_PULSE_CLOSED));
  servoWriteUs(SERVO2_PIN,
    (uint16_t)constrain(us, SERVO_PULSE_MIN, SERVO_PULSE_MAX));
}
