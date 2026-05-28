#include "config.h"

float airbrakeAngleDeg = 0.0f;

// ── Opening sequence (time-based) ────────────────────────────
// Time is elapsed milliseconds since flight start (ARMED→FLIGHT transition).
// Angle is degrees from AIRBRAKE_PULSE_NEUTRAL; clamped to AIRBRAKE_ANGLE_MAX_DEG.
//
// TODO: replace placeholder values with your trajectory simulation output.
//       The goal is to hit the target apogee by scheduling drag as a function
//       of time-since-burnout.  Generate the table from sim, paste here.
struct AirbrakePoint {
  uint32_t t_ms;
  float    angle_deg;
};

static const AirbrakePoint AIRBRAKE_TABLE[] = {
  {     0,  0.0f },   // T+0 s  — launch, keep closed during motor burn
  {  3000,  0.0f },   // T+3 s  — still in burn phase
  {  5000, 10.0f },   // T+5 s  — start opening ~2 s after burnout
  {  7000, 25.0f },   // T+7 s
  {  9000, 30.0f },   // T+9 s  — full open (AIRBRAKE_ANGLE_MAX_DEG)
  { 12000, 30.0f },   // T+12 s — hold
  { 15000,  0.0f },   // T+15 s — close before apogee
  { 20000,  0.0f },   // T+20 s — keep closed through apogee / descent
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
    servoWriteUs(SERVO2_PIN, AIRBRAKE_PULSE_NEUTRAL);
    return;
  }

  uint32_t elapsed = now - flightStartMs;
  float    target  = constrain(airbrakeInterpolate(elapsed),
                               0.0f, (float)AIRBRAKE_ANGLE_MAX_DEG);
  airbrakeAngleDeg = target;

  servoWriteUs(SERVO2_PIN,
    (uint16_t)constrain(
      AIRBRAKE_PULSE_NEUTRAL + (int16_t)(target * US_PER_DEG),
      SERVO_PULSE_MIN, SERVO_PULSE_MAX));
}
