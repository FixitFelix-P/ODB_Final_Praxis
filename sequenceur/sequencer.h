#ifndef SEQUENCEUR_SEQUENCER_H_
#define SEQUENCEUR_SEQUENCER_H_

#include <Arduino.h>

namespace sequencer {

// ---------- Pins (update for wiring) ----------
constexpr uint8_t PIN_JACK_DETECT_IN = 18;        // Jack detect input
constexpr uint8_t PIN_SERVO_PWM = 21;             // Actuator servo control
constexpr uint8_t PIN_LED_POWER = 15;             // Power indicator
constexpr uint8_t PIN_LED_STATE = 16;             // Armed/setup indicator
constexpr uint8_t PIN_LED_ACTUATOR = 17;          // Actuator active indicator
constexpr uint8_t PIN_OPTO_FLIGHT_OUT = 45;       // Flight state output (HIGH when armed)
constexpr uint8_t PIN_OPTO_SEPARATION_OUT = 7;    // Separation command output (HIGH when deployed)
constexpr uint8_t PIN_I2C_SDA = 6;
constexpr uint8_t PIN_I2C_SCL = 5;

// ---------- Electrical polarity ----------
constexpr uint8_t JACK_REMOVED_ACTIVE_LEVEL = HIGH;  // Opto logic level

// ---------- Timing ----------
constexpr uint32_t BOOT_LED_TEST_MS = 2000;   // Boot LED test duration
constexpr uint32_t JACK_DEBOUNCE_MS = 50;     // Jack input debounce
constexpr uint32_t SETUP_INDICATOR_PERIOD_MS = 500;  // LED blink period in setup

// Expected separation time Tnominal (reference for the deployment window).
constexpr uint32_t SEPARATION_T_MS = 9000;
constexpr uint32_t WINDOW_T1_MS = (SEPARATION_T_MS * 4U) / 5U;
constexpr uint32_t WINDOW_T2_MS = (SEPARATION_T_MS * 6U) / 5U;

// ---------- Pressure sensor (BMP390) ----------
constexpr uint8_t BMP390_I2C_ADDRESS = 0x77;      // Set to 0x76 if needed
constexpr uint32_t PRESSURE_SAMPLE_PERIOD_MS = 100;   // 10 Hz
constexpr float APOGEE_TRIGGER_RISE_PA = 50;      // Rise from min to confirm
constexpr uint8_t APOGEE_CONFIRM_COUNT = 3;

// ---------- Servo ----------
constexpr uint8_t SERVO_LOCK_DEG = 0;    // Locked angle
constexpr uint8_t SERVO_DEPLOY_DEG = 90; // Deployed angle
constexpr uint16_t SERVO_PWM_FREQ_HZ = 50;
constexpr uint16_t SERVO_MIN_PULSE_US = 500;
constexpr uint16_t SERVO_MAX_PULSE_US = 2400;

// ---------- EEPROM map ----------
constexpr int EEPROM_ADDR_POWER_FLAG = 0;
constexpr int EEPROM_ADDR_FLIGHT_FLAG = 1;
constexpr int EEPROM_ADDR_SEPARATION_FLAG = 2;
constexpr int EEPROM_ADDR_ERROR_CODE = 3;
constexpr int EEPROM_ADDR_LAST_STATE = 4;
constexpr int EEPROM_ADDR_ARMED_FLAG = 5;
constexpr int EEPROM_ADDR_SETUP_FLAG = 6;
constexpr size_t EEPROM_SIZE_BYTES = 64;
constexpr bool EEPROM_CLEAR_ON_BOOT = true;

enum class State : uint8_t {
  STANDBY = 0,
  FLIGHT = 1,
  DEPLOYED = 2,
  ERROR = 3
};

enum class ErrorCode : uint8_t {
  NONE = 0,
  DEPLOY_WITHOUT_FLIGHT = 1,
  DOUBLE_DEPLOY = 2
};

// ---------- Public API ----------
void init();
void tick();

}  // namespace sequencer

#endif  // SEQUENCEUR_SEQUENCER_H_
