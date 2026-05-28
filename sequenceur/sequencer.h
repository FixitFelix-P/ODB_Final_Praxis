#ifndef SEQUENCEUR_SEQUENCER_H_
#define SEQUENCEUR_SEQUENCER_H_

#include <Arduino.h>

namespace sequencer {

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
constexpr uint8_t JACK_REMOVED_ACTIVE_LEVEL = HIGH;  // Level when jack is absent

// LED wiring polarity.
//   true  → anode tied to VCC, cathode to GPIO (LOW = ON, common-anode).
//   false → anode to GPIO via resistor, cathode to GND (HIGH = ON, common-cathode).
// If the LEDs appear "always on" or "always off", flip this flag.
constexpr bool LED_ACTIVE_LOW = false;

// Run a short LED walkthrough at boot (each LED lights individually) so the
// wiring/polarity can be verified visually. Disable for production.
constexpr bool RUN_LED_SELF_TEST_ON_BOOT = true;

// ---------- Timing ----------
constexpr uint32_t JACK_DEBOUNCE_MS          =   50;  // ms
constexpr uint32_t SETUP_INDICATOR_PERIOD_MS =  500;  // LED blink half-period ms

// Deployment window.  The servo fires at SEPARATION_T_MS after jack removal.
// T1 and T2 bound the valid window; barometric override will live inside it.
constexpr uint32_t SEPARATION_T_MS =  9000;                         // Nominal  9000 ms
constexpr uint32_t WINDOW_T1_MS    = (SEPARATION_T_MS * 4U) / 5U;  // Earliest 7200 ms
constexpr uint32_t WINDOW_T2_MS    = (SEPARATION_T_MS * 6U) / 5U;  // Latest  10800 ms

// ---------- Pressure sensor (BMP390) — data logging only, no deployment logic ----------
constexpr uint8_t  BMP390_I2C_ADDRESS        = 0x77;  // Use 0x76 if SDO pulled low
constexpr uint32_t PRESSURE_SAMPLE_PERIOD_MS =  100;  // 10 Hz

// ---------- Servo ----------
// Positions in pulse-width microseconds for hardware-independent precision.
// Neutral is the midpoint between the shut and open pulse widths.
constexpr uint16_t SERVO_PWM_FREQ_HZ      =   50;
constexpr uint16_t SERVO_MIN_PULSE_US     =  500;  // Shut / locked
constexpr uint16_t SERVO_MAX_PULSE_US     = 2400;  // Open / deployed
constexpr uint16_t SERVO_LOCK_PULSE_US    = SERVO_MIN_PULSE_US;
constexpr uint16_t SERVO_NEUTRAL_PULSE_US = (SERVO_MIN_PULSE_US + SERVO_MAX_PULSE_US) / 2U;
constexpr uint16_t SERVO_DEPLOY_PULSE_US  = SERVO_MAX_PULSE_US;

// ---------- EEPROM ----------
constexpr int    EEPROM_ADDR_POWER_FLAG      = 0;
constexpr int    EEPROM_ADDR_FLIGHT_FLAG     = 1;
constexpr int    EEPROM_ADDR_SEPARATION_FLAG = 2;
constexpr int    EEPROM_ADDR_LAST_STATE      = 3;
constexpr int    EEPROM_ADDR_ARMED_FLAG      = 4;
constexpr int    EEPROM_ADDR_SETUP_FLAG      = 5;
constexpr size_t EEPROM_SIZE_BYTES           = 32;
constexpr bool   EEPROM_CLEAR_ON_BOOT        = true;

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
