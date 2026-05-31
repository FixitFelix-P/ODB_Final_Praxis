#include "config.h"

float canardAngleDeg = 0.0f;
float rollTracked    = 0.0f;   // unwrapped roll from 0 at activation; exposed for telemetry

// ── ⚙ FLIGHT TUNABLE — LQR gain sets ─────────────────────────
// Scheduled by airspeed (m/s), 3 operating points.
// Columns: [ K_error (°/°),  K_rate (°/rad·s⁻¹),  K_integral (°/°·s) ]
//
// TODO: replace placeholder values with gains from your linearised
//       aerodynamic model.  Workflow:
//         1. Identify A, B matrices at each scheduling airspeed.
//         2. Choose Q = diag([q_e, q_r, q_i]) and scalar R for cost.
//         3. Solve K = lqr(A, B, Q, R) → [K_error, K_rate, K_integral].
//         4. Verify closed-loop poles in simulation before flight.
static const float LQR_GAINS[3][3] = {
  //  K_error   K_rate   K_integral    airspeed band
  {   0.30f,   1.20f,    0.05f  },  // gain set 0 : v < GAIN_SCHED_V1
  {   0.60f,   1.80f,    0.10f  },  // gain set 1 : GAIN_SCHED_V1 ≤ v < GAIN_SCHED_V2
  {   1.00f,   2.50f,    0.15f  },  // gain set 2 : v ≥ GAIN_SCHED_V2
};

static float integratorState = 0.0f;

static const float* selectGains() {
  float v = sqrtf(vnVelN*vnVelN + vnVelE*vnVelE + vnVelD*vnVelD);
  if      (v < GAIN_SCHED_V1) return LQR_GAINS[0];
  else if (v < GAIN_SCHED_V2) return LQR_GAINS[1];
  else                         return LQR_GAINS[2];
}

// ── Control update (call once per 25 ms tick) ─────────────────
void canardUpdate(uint32_t now) {
  static uint32_t tPrev       = 0;
  static float    prevVnRoll  = 0.0f;
  static bool     initialized = false;

  // Active only in FLIGHT, after the 4 s settling delay, and while the VN-200 is
  // delivering fresh data. If the INS goes stale (vnOK cleared by the freshness
  // watchdog) the loop drops into the inactive branch below → canard held at
  // neutral, integrator reset — never actuate on frozen attitude/rate.
  bool active = (flightState == FS_FLIGHT) &&
                ((now - flightStartMs) >= CANARD_FLIGHT_DELAY_MS) &&
                vnOK;

  if (!active) {
    integratorState = 0.0f;
    canardAngleDeg  = 0.0f;
    rollTracked     = 0.0f;
    initialized     = false;
    servoWriteUs(SERVO1_PIN, CANARD_PULSE_NEUTRAL);
    tPrev = now;
    return;
  }

  // First active tick: latch current vnRoll as the zero reference
  if (!initialized) {
    prevVnRoll  = vnRoll;
    initialized = true;
  }

  // tPrev is always set in the inactive path, so now - tPrev ≈ LOOP_TICK_MS
  // on first active tick. Clamp prevents runaway if a tick is skipped.
  float dt = constrain((now - tPrev) * 0.001f, 0.001f, 0.1f);
  tPrev = now;

  // ── Unwrapped roll accumulator ───────────────────────────────
  // rollTracked = 0 at activation; grows with actual rotation.
  // Per-tick delta is clamped to (-180, +180] to handle the ±180° wrap.
  float delta = vnRoll - prevVnRoll;
  if (delta >  180.0f) delta -= 360.0f;
  if (delta < -180.0f) delta += 360.0f;
  rollTracked += delta;
  prevVnRoll   = vnRoll;

  // ── LQI error ────────────────────────────────────────────────
  // Command: reach CANARD_ROLL_TARGET_DEG from the roll position at activation.
  // Rate axis: vnGyroX = roll rate (rad/s) around the longitudinal X-axis.
  // TODO: verify sign convention matches your canard geometry; negate u if reversed.
  float error = CANARD_ROLL_TARGET_DEG - rollTracked;
  float rate  = vnGyroX;   // rad/s — VN-200 body frame, X-axis

  integratorState += error * dt;
  integratorState  = constrain(integratorState, -CANARD_INT_LIMIT, CANARD_INT_LIMIT);

  // u = K_error·e + K_rate·ė + K_integral·∫e
  const float* K = selectGains();
  float u = K[0]*error + K[1]*rate + K[2]*integratorState;

  canardAngleDeg = constrain(u, -CANARD_ANGLE_MAX_DEG, CANARD_ANGLE_MAX_DEG);

  servoWriteUs(SERVO1_PIN,
    (uint16_t)constrain(
      CANARD_PULSE_NEUTRAL + (int16_t)(canardAngleDeg * US_PER_DEG),
      SERVO_PULSE_MIN, SERVO_PULSE_MAX));
}
