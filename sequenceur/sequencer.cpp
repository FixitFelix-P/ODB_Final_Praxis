#include "sequencer.h"

#include <Adafruit_BMP3XX.h>
#include <EEPROM.h>
#include <ESP32Servo.h>
#include <Wire.h>

namespace {

Adafruit_BMP3XX bmp;
Servo           separation_servo;

// Flight state
sequencer::State sequencer_state      = sequencer::State::STANDBY;
bool             separation_commanded = false;
uint32_t         flight_start_ms      = 0;
bool             is_armed             = false;

// Jack debounce
bool     jack_raw_state      = false;
bool     jack_debounced      = false;
uint32_t jack_last_change_ms = 0;

// Setup LED blink
uint32_t last_setup_indicator_ms = 0;
bool     setup_indicator_on      = false;

// EEPROM write-on-change guards
bool last_logged_armed = false;
bool last_logged_setup = false;

// BMP390 — pressure is read and logged; not used for deployment decisions yet
bool     bmp_ready               = false;
uint32_t last_pressure_sample_ms = 0;
float    pressure_pa             = 0.0f;

bool eeprom_ready = false;

constexpr uint32_t kSerialBaud  = 115200U;
constexpr uint8_t  kFlagSet     = 1U;
constexpr uint8_t  kFlagClear   = 0U;
constexpr uint8_t  kEepromBlank = 0xFFU;

// ---------------------------------------------------------------------------
// EEPROM helpers
// ---------------------------------------------------------------------------

bool writeEepromByte(const int addr, const uint8_t value) {
  if (!eeprom_ready) return false;
  if (EEPROM.read(addr) == value) return false;
  EEPROM.write(addr, value);
  return true;
}

void commitEepromIfDirty(const bool dirty) {
  if (dirty) EEPROM.commit();
}

void writeEepromFlag(const int addr, const uint8_t value) {
  commitEepromIfDirty(writeEepromByte(addr, value));
}

void writeEepromState(const sequencer::State s) {
  commitEepromIfDirty(
      writeEepromByte(sequencer::EEPROM_ADDR_LAST_STATE,
                      static_cast<uint8_t>(s)));
}

// ---------------------------------------------------------------------------
// Jack & arming
// ---------------------------------------------------------------------------

bool readJackRemovedRaw() {
  return digitalRead(sequencer::PIN_JACK_DETECT_IN) ==
         sequencer::JACK_REMOVED_ACTIVE_LEVEL;
}

void updateJackDebounce(const uint32_t now_ms) {
  const bool raw = readJackRemovedRaw();
  if (raw != jack_raw_state) {
    jack_raw_state      = raw;
    jack_last_change_ms = now_ms;
  }
  if ((now_ms - jack_last_change_ms) >= sequencer::JACK_DEBOUNCE_MS &&
      jack_debounced != jack_raw_state) {
    jack_debounced = jack_raw_state;
  }
}

// Jack inserted (LOW) while unarmed → lock servo and arm.
void updateArmingState() {
  if (is_armed || jack_debounced) return;
  separation_servo.writeMicroseconds(sequencer::SERVO_LOCK_PULSE_US);
  is_armed = true;
}

bool isSetupSequenceActive() { return !is_armed; }

void updateArmingFlagsInEeprom() {
  const bool setup_active = isSetupSequenceActive();
  if (setup_active != last_logged_setup) {
    writeEepromFlag(sequencer::EEPROM_ADDR_SETUP_FLAG,
                    setup_active ? kFlagSet : kFlagClear);
    last_logged_setup = setup_active;
  }
  if (is_armed != last_logged_armed) {
    writeEepromFlag(sequencer::EEPROM_ADDR_ARMED_FLAG,
                    is_armed ? kFlagSet : kFlagClear);
    last_logged_armed = is_armed;
  }
}

// ---------------------------------------------------------------------------
// Pressure sensor — data logging only
// ---------------------------------------------------------------------------

void samplePressure(const uint32_t now_ms) {
  if (!bmp_ready) return;
  if ((now_ms - last_pressure_sample_ms) < sequencer::PRESSURE_SAMPLE_PERIOD_MS) return;
  last_pressure_sample_ms = now_ms;
  if (!bmp.performReading()) return;
  pressure_pa = bmp.pressure;
  Serial.print("baro_pa=");
  Serial.print(pressure_pa, 1);
  Serial.print("  temp_c=");
  Serial.println(bmp.temperature, 1);
}

// ---------------------------------------------------------------------------
// State machine
// ---------------------------------------------------------------------------

void setSequencerState(const sequencer::State next) {
  if (sequencer_state == next) return;
  sequencer_state = next;
  writeEepromState(next);
}

void enterFlightState() {
  flight_start_ms = millis();
  setSequencerState(sequencer::State::FLIGHT);
  writeEepromFlag(sequencer::EEPROM_ADDR_FLIGHT_FLAG, kFlagSet);
}

// Servo always re-driven (robust against PWM glitch).
// EEPROM and state transition happen only on the first call.
void forceSeparation() {
  separation_servo.writeMicroseconds(sequencer::SERVO_DEPLOY_PULSE_US);
  if (separation_commanded) return;
  separation_commanded = true;
  writeEepromFlag(sequencer::EEPROM_ADDR_SEPARATION_FLAG, kFlagSet);
  setSequencerState(sequencer::State::DEPLOYED);
}

// ---------------------------------------------------------------------------
// Outputs
// ---------------------------------------------------------------------------

void updateOutputs(const uint32_t now_ms) {
  // LED wiring: anode tied to VCC, cathode to GPIO pin.
  // LOW  = pin sinks current → LED ON.
  // HIGH = pin at VCC, no potential difference → LED OFF.

  // Power LED: always ON.
  digitalWrite(sequencer::PIN_LED_POWER, LOW);

  // Actuator LED: ON once deployed.
  digitalWrite(sequencer::PIN_LED_ACTUATOR,
               (sequencer_state == sequencer::State::DEPLOYED) ? LOW : HIGH);

  // State LED: slow blink while unarmed, steady ON once armed.
  if (isSetupSequenceActive()) {
    if ((now_ms - last_setup_indicator_ms) >= sequencer::SETUP_INDICATOR_PERIOD_MS) {
      last_setup_indicator_ms = now_ms;
      setup_indicator_on      = !setup_indicator_on;
    }
    digitalWrite(sequencer::PIN_LED_STATE, setup_indicator_on ? LOW : HIGH);
  } else {
    setup_indicator_on = false;
    digitalWrite(sequencer::PIN_LED_STATE, LOW);  // armed / flight / deployed
  }

  // OBC opto outputs:
  //   UNARMED  → 0 / 0
  //   ARMED    → 0 / 0  (LED distinguishes armed; opto reserved for airborne events)
  //   FLIGHT   → 1 / 0
  //   DEPLOYED → 1 / 1
  const bool airborne = (sequencer_state == sequencer::State::FLIGHT ||
                         sequencer_state == sequencer::State::DEPLOYED);
  digitalWrite(sequencer::PIN_OPTO_FLIGHT_OUT,     airborne ? HIGH : LOW);
  digitalWrite(sequencer::PIN_OPTO_SEPARATION_OUT,
               (sequencer_state == sequencer::State::DEPLOYED) ? HIGH : LOW);
}

}  // namespace

// ===========================================================================
// Public API
// ===========================================================================

void sequencer::init() {
  Serial.begin(kSerialBaud);

  eeprom_ready = EEPROM.begin(sequencer::EEPROM_SIZE_BYTES);
  if (!eeprom_ready) {
    Serial.println("[WARN] EEPROM.begin failed — persistence disabled.");
  }

  Wire.begin(sequencer::PIN_I2C_SDA, sequencer::PIN_I2C_SCL);
  bmp_ready = bmp.begin_I2C(sequencer::BMP390_I2C_ADDRESS);
  if (bmp_ready) {
    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);
    Serial.println("[INFO] BMP390 ready.");
  } else {
    Serial.println("[WARN] BMP390 not found — pressure logging disabled.");
  }

  pinMode(sequencer::PIN_JACK_DETECT_IN,       INPUT_PULLUP);
  pinMode(sequencer::PIN_LED_POWER,            OUTPUT);
  pinMode(sequencer::PIN_LED_STATE,            OUTPUT);
  pinMode(sequencer::PIN_LED_ACTUATOR,         OUTPUT);
  pinMode(sequencer::PIN_OPTO_FLIGHT_OUT,      OUTPUT);
  pinMode(sequencer::PIN_OPTO_SEPARATION_OUT,  OUTPUT);

  // Read jack state immediately so arming is consistent at power-on.
  jack_raw_state      = readJackRemovedRaw();
  jack_debounced      = jack_raw_state;
  jack_last_change_ms = millis();

  separation_servo.setPeriodHertz(sequencer::SERVO_PWM_FREQ_HZ);
  separation_servo.attach(sequencer::PIN_SERVO_PWM,
                          sequencer::SERVO_MIN_PULSE_US,
                          sequencer::SERVO_MAX_PULSE_US);
  // Jack out at boot (unarmed) → neutral.  Jack already in → lock immediately.
  separation_servo.writeMicroseconds(jack_debounced
                                         ? sequencer::SERVO_NEUTRAL_PULSE_US
                                         : sequencer::SERVO_LOCK_PULSE_US);

  // EEPROM: clear on boot, or on very first power-on (blank flag).
  const bool should_clear =
      eeprom_ready &&
      (sequencer::EEPROM_CLEAR_ON_BOOT ||
       EEPROM.read(sequencer::EEPROM_ADDR_POWER_FLAG) == kEepromBlank);
  if (should_clear) {
    bool dirty = false;
    dirty |= writeEepromByte(sequencer::EEPROM_ADDR_FLIGHT_FLAG,     kFlagClear);
    dirty |= writeEepromByte(sequencer::EEPROM_ADDR_SEPARATION_FLAG, kFlagClear);
    dirty |= writeEepromByte(sequencer::EEPROM_ADDR_ARMED_FLAG,      kFlagClear);
    dirty |= writeEepromByte(sequencer::EEPROM_ADDR_SETUP_FLAG,      kFlagClear);
    dirty |= writeEepromByte(sequencer::EEPROM_ADDR_LAST_STATE,
                             static_cast<uint8_t>(sequencer::State::STANDBY));
    commitEepromIfDirty(dirty);
  }
  writeEepromFlag(sequencer::EEPROM_ADDR_POWER_FLAG, kFlagSet);

  const uint32_t now_ms   = millis();
  last_setup_indicator_ms = now_ms;
  setup_indicator_on      = true;

  setSequencerState(sequencer::State::STANDBY);
  updateArmingState();
  updateArmingFlagsInEeprom();
  updateOutputs(now_ms);
}

void sequencer::tick() {
  const uint32_t now_ms    = millis();
  const bool     jack_prev = jack_debounced;
  updateJackDebounce(now_ms);
  const bool jack_rising = !jack_prev && jack_debounced;  // LOW→HIGH = jack pulled

  updateArmingState();
  updateArmingFlagsInEeprom();
  samplePressure(now_ms);

  // STANDBY + armed + jack pulled → launch detected, start flight timer.
  if (sequencer_state == sequencer::State::STANDBY && is_armed && jack_rising) {
    enterFlightState();
  }

  // FLIGHT: deploy at SEPARATION_T_MS.
  // forceSeparation() writes EEPROM and transitions to DEPLOYED on first call;
  // subsequent calls are no-ops for state/EEPROM but re-drive the servo.
  // The FLIGHT gate closes once state is DEPLOYED, so this fires exactly once.
  if (sequencer_state == sequencer::State::FLIGHT) {
    if ((now_ms - flight_start_ms) >= sequencer::SEPARATION_T_MS) {
      forceSeparation();
    }
  }

  updateOutputs(now_ms);
}
