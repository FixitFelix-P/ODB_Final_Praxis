#ifndef SEQUENCEUR_SEQUENCER_H_
#define SEQUENCEUR_SEQUENCER_H_

#include <Arduino.h>

namespace sequencer {

// ═══════════════════════════════════════════════════════════════════════════
//  ⚙  FLIGHT TUNABLES — set these for YOUR vehicle/mission before flight.
//     The rest (servo LEDC driver, EEPROM addresses) is plumbing.
//
//   PINS          PIN_* below — match your wiring
//   POLARITY      JACK_REMOVED_ACTIVE_LEVEL, LED_ACTIVE_LOW
//   CHUTE TIMING  SEPARATION_T_MS (nominal ballistic apogee); WINDOW_T1/T2 derive
//   BARO APOGEE   APOGEE_DETECT_RISE_PA, APOGEE_DETECT_CONFIRM_COUNT
//   RECOVERY      RECOVERY_DEPLOY_TIMEOUT_MS (in-flight-reset backstop)
//   SERVO         SERVO_LOCK_PULSE_US / SERVO_DEPLOY_PULSE_US (bench-calibrated)
//   EEPROM        EEPROM_CLEAR_ON_BOOT — MUST stay false for in-flight recovery
// ═══════════════════════════════════════════════════════════════════════════

// ---------- Pins (update for wiring) ----------
constexpr uint8_t PIN_JACK_DETECT_IN       = 18;  // Jack detect input
constexpr uint8_t PIN_SERVO_PWM            = 21;  // Actuator servo
constexpr uint8_t PIN_LED_POWER            = 15;  // Always ON
constexpr uint8_t PIN_LED_STATE            = 16;  // Blinks unarmed → steady armed
constexpr uint8_t PIN_LED_ACTUATOR         = 17;  // ON when deployed
constexpr uint8_t PIN_OPTO_OUT             = 45;  // OBC: single opto channel, HIGH when airborne (FLIGHT/DEPLOYED)
constexpr uint8_t PIN_I2C_SDA             =  6;
constexpr uint8_t PIN_I2C_SCL             =  5;

// ---------- Electrical polarity ----------
// Level read on PIN_JACK_DETECT_IN when no jack is present.
// LOW  → jack switch is closed when no jack is in (e.g. normally-closed contact
//        shorting the line to GND, opened by jack insertion). This is the
//        current sequencer wiring.
// HIGH → jack switch is open when no jack is in (closed by insertion, shorting
//        to GND).
constexpr uint8_t JACK_REMOVED_ACTIVE_LEVEL = LOW;  // Level when jack is absent

// LED wiring polarity.
//   true  → anode tied to VCC, cathode to GPIO (LOW = ON, common-anode).
//   false → anode to GPIO via resistor, cathode to GND (HIGH = ON, common-cathode).
// If the LEDs appear "always on" or "always off", flip this flag.
constexpr bool LED_ACTIVE_LOW = true;

// Run a short LED walkthrough at boot (each LED lights individually) so the
// wiring/polarity can be verified visually. Disable for production.
constexpr bool RUN_LED_SELF_TEST_ON_BOOT = true;

// ---------- Timing ----------
constexpr uint32_t JACK_DEBOUNCE_MS          =   50;  // ms
constexpr uint32_t SETUP_INDICATOR_PERIOD_MS =  500;  // LED blink half-period ms

// Deployment logic (time measured from jack removal = launch):
//   t <  WINDOW_T1_MS                : locked, no deploy.
//   WINDOW_T1_MS <= t < SEPARATION_T_MS : barometric apogee detection ALLOWED
//                                         (the baro complements the ballistic time here).
//   t >= SEPARATION_T_MS              : deploy at nominal ballistic apogee time.
//   t >= WINDOW_T2_MS                 : hard fallback — force deploy no matter what.
constexpr uint32_t SEPARATION_T_MS =  9000;                         // Nominal  9000 ms
constexpr uint32_t WINDOW_T1_MS    = (SEPARATION_T_MS * 4U) / 5U;  // Earliest 7200 ms
constexpr uint32_t WINDOW_T2_MS    = (SEPARATION_T_MS * 6U) / 5U;  // Latest  10800 ms

// ---------- Brown-out / in-flight reset recovery ----------
// If the unit resets DURING flight (FLIGHT written, SEPARATION not yet written)
// the millis() flight clock is lost, so recovery does not use the T1/Tnom/T2
// timeline. Instead it resumes FLIGHT and deploys on the FIRST of:
//   • barometric apogee detection (primary), or
//   • RECOVERY_DEPLOY_TIMEOUT_MS after the reboot (backstop if the baro is dead).
// The backstop is intentionally long (>= a full nominal coast) so it can never
// pre-empt the baro and fire on the way up — late-but-deployed beats early.
constexpr uint32_t RECOVERY_DEPLOY_TIMEOUT_MS = SEPARATION_T_MS;   // 9000 ms after reboot

// ---------- Pressure sensor (BMP390) — logged AND used for apogee detection ----------
constexpr uint8_t  BMP390_I2C_ADDRESS        = 0x77;  // Use 0x76 if SDO pulled low
constexpr uint32_t PRESSURE_SAMPLE_PERIOD_MS =  100;  // 10 Hz

// Barometric apogee detector. Apogee = pressure minimum (altitude maximum).
// Declared once the pressure has risen by APOGEE_DETECT_RISE_PA above the
// running minimum for APOGEE_DETECT_CONFIRM_COUNT consecutive samples (i.e. the
// rocket is confirmed descending). Tune on the bench / from flight data.
//   ~10-11 Pa per metre near typical apogee → 25 Pa ≈ 2.3 m of descent.
constexpr float    APOGEE_DETECT_RISE_PA       = 25.0f;  // Pa above the minimum
constexpr uint8_t  APOGEE_DETECT_CONFIRM_COUNT =    3;   // samples (0.3 s @ 10 Hz)

// ---------- Servo ----------
// Positions in pulse-width microseconds for hardware-independent precision.
// MIN/MAX are absolute servo travel limits (datasheet). The operational
// positions live inside this range and are bench-calibrated.
constexpr uint16_t SERVO_PWM_FREQ_HZ      =   50;
constexpr uint16_t SERVO_MIN_PULSE_US     =  500;  // hardware minimum
constexpr uint16_t SERVO_MAX_PULSE_US     = 2400;  // hardware maximum
// Bench-calibrated parachute-bay mechanism:
//   2100 µs → fermé / locked   (door shut, latch engaged)
//    900 µs → ouvert / deployed (door open, chute released)
constexpr uint16_t SERVO_LOCK_PULSE_US    = 2100;
constexpr uint16_t SERVO_DEPLOY_PULSE_US  =  900;
constexpr uint16_t SERVO_NEUTRAL_PULSE_US =
    (SERVO_LOCK_PULSE_US + SERVO_DEPLOY_PULSE_US) / 2U;  // 1500 µs

// ---------- EEPROM ----------
constexpr int    EEPROM_ADDR_POWER_FLAG      = 0;
constexpr int    EEPROM_ADDR_FLIGHT_FLAG     = 1;
constexpr int    EEPROM_ADDR_SEPARATION_FLAG = 2;
constexpr int    EEPROM_ADDR_LAST_STATE      = 3;
constexpr int    EEPROM_ADDR_ARMED_FLAG      = 4;
constexpr int    EEPROM_ADDR_SETUP_FLAG      = 5;
constexpr size_t EEPROM_SIZE_BYTES           = 32;
// MUST be false for flight: in-flight reset recovery reads the FLIGHT /
// SEPARATION flags back on boot, so they cannot be wiped every power-up.
// Set true only for a dev build where you explicitly want recovery disabled.
constexpr bool   EEPROM_CLEAR_ON_BOOT        = false;

enum class State : uint8_t {
  STANDBY  = 0,
  FLIGHT   = 1,
  DEPLOYED = 2,
};

// ---------- Public API ----------
void init();
void tick();

}  // namespace sequencer

#endif  // SEQUENCEUR_SEQUENCER_H_
