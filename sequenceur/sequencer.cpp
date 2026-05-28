#include "sequencer.h"

#include <Adafruit_BMP3XX.h>
#include <EEPROM.h>
#include <ESP32Servo.h>
#include <Wire.h>

namespace {

Adafruit_BMP3XX bmp;
Servo separation_servo;
sequencer::State sequencer_state = sequencer::State::STANDBY;
bool separation_commanded = false;
uint32_t flight_start_ms = 0;
bool bmp_ready = false;
bool jack_raw_state = false;
bool jack_debounced = false;
uint32_t jack_last_change_ms = 0;
bool is_armed = false;
uint32_t last_setup_indicator_ms = 0;
bool setup_indicator_on = false;
bool last_logged_armed = false;
bool last_logged_setup = false;
uint32_t last_pressure_sample_ms = 0;
float pressure_pa = 0.0f;
float min_pressure_pa = 0.0f;
bool pressure_valid = false;
uint8_t apogee_confirm_count = 0;
bool eeprom_ready = false;
constexpr uint32_t kSerialBaud = 115200U;
constexpr uint8_t kFlagSet = 1U;
constexpr uint8_t kFlagClear = 0U;
constexpr uint8_t kEepromBlank = 0xFFU;

bool writeEepromByte(const int addr, const uint8_t value) {
  if (!eeprom_ready) {
    return false;
  }
  const uint8_t current = EEPROM.read(addr);
  if (current == value) {
    return false;
  }
  EEPROM.write(addr, value);
  return true;
}

void commitEepromIfDirty(const bool dirty) {
  if (dirty) {
    EEPROM.commit();
  }
}

void writeEepromFlag(const int addr, const uint8_t value) {
  commitEepromIfDirty(writeEepromByte(addr, value));
}

void writeEepromState(const sequencer::State next) {
  commitEepromIfDirty(writeEepromByte(sequencer::EEPROM_ADDR_LAST_STATE,
                                      static_cast<uint8_t>(next)));
}

bool readJackRemovedRaw() {
  return digitalRead(sequencer::PIN_JACK_DETECT_IN) ==
         sequencer::JACK_REMOVED_ACTIVE_LEVEL;
}

bool isPressureTriggerWindowOpen(const uint32_t elapsed_ms) {
  return elapsed_ms >= sequencer::WINDOW_T1_MS &&
         elapsed_ms < sequencer::SEPARATION_T_MS;
}

bool isSetupSequenceActive() {
  return !is_armed;
}

void updateJackDebounce(const uint32_t now_ms) {
  const bool raw = readJackRemovedRaw();
  if (raw != jack_raw_state) {
    jack_raw_state = raw;
    jack_last_change_ms = now_ms;
  }

  if ((now_ms - jack_last_change_ms) >= sequencer::JACK_DEBOUNCE_MS &&
      jack_debounced != jack_raw_state) {
    jack_debounced = jack_raw_state;
  }
}

void updateArmingState() {
  if (is_armed) {
    return;
  }

  if (jack_debounced) {
    return;
  }

  separation_servo.write(sequencer::SERVO_LOCK_DEG);
  is_armed = true;
}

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

void resetPressureTriggerTracking() {
  pressure_valid = false;
  apogee_confirm_count = 0;
}

void samplePressure(const uint32_t now_ms) {
  if (!bmp_ready) {
    return;
  }
  if (now_ms - last_pressure_sample_ms <
      sequencer::PRESSURE_SAMPLE_PERIOD_MS) {
    return;
  }
  last_pressure_sample_ms = now_ms;
  if (!bmp.performReading()) {
    return;
  }

  pressure_pa = bmp.pressure;

  if (!pressure_valid) {
    min_pressure_pa = pressure_pa;
    pressure_valid = true;
    apogee_confirm_count = 0;
    return;
  }

  if (pressure_pa < min_pressure_pa) {
    min_pressure_pa = pressure_pa;
    apogee_confirm_count = 0;
    return;
  }

  if ((pressure_pa - min_pressure_pa) >= sequencer::APOGEE_TRIGGER_RISE_PA) {
    if (apogee_confirm_count < 255) {
      ++apogee_confirm_count;
    }
  } else {
    apogee_confirm_count = 0;
  }
}

bool shouldDeployByPressure(const uint32_t elapsed_ms) {
  if (!bmp_ready || !pressure_valid) {
    return false;
  }
  if (!isPressureTriggerWindowOpen(elapsed_ms)) {
    return false;
  }
  return apogee_confirm_count >= sequencer::APOGEE_CONFIRM_COUNT;
}

void setSequencerState(const sequencer::State next) {
  if (sequencer_state == next) {
    return;
  }
  sequencer_state = next;
  writeEepromState(next);
}

void updateOutputs(const uint32_t now_ms) {
  digitalWrite(sequencer::PIN_LED_POWER, HIGH);
  digitalWrite(sequencer::PIN_LED_ACTUATOR,
               (sequencer_state == sequencer::State::DEPLOYED) ? HIGH : LOW);

  if (isSetupSequenceActive()) {
    if ((now_ms - last_setup_indicator_ms) >=
        sequencer::SETUP_INDICATOR_PERIOD_MS) {
      last_setup_indicator_ms = now_ms;
      setup_indicator_on = !setup_indicator_on;
    }
    digitalWrite(sequencer::PIN_LED_STATE,
                 setup_indicator_on ? HIGH : LOW);
    digitalWrite(sequencer::PIN_BUZZER_OUT,
                 setup_indicator_on
                     ? sequencer::BUZZER_ACTIVE_LEVEL
                     : !sequencer::BUZZER_ACTIVE_LEVEL);
  } else {
    setup_indicator_on = false;
    digitalWrite(sequencer::PIN_LED_STATE, is_armed ? HIGH : LOW);
    digitalWrite(sequencer::PIN_BUZZER_OUT,
                 !sequencer::BUZZER_ACTIVE_LEVEL);
  }

  const bool flight_output = is_armed;
  const bool separation_output =
      sequencer_state == sequencer::State::DEPLOYED;
  if (sequencer::PIN_OPTO_FLIGHT_OUT ==
      sequencer::PIN_OPTO_SEPARATION_OUT) {
    digitalWrite(sequencer::PIN_OPTO_FLIGHT_OUT,
                 (flight_output || separation_output) ? HIGH : LOW);
  } else {
    digitalWrite(sequencer::PIN_OPTO_FLIGHT_OUT,
                 flight_output ? HIGH : LOW);
    digitalWrite(sequencer::PIN_OPTO_SEPARATION_OUT,
                 separation_output ? HIGH : LOW);
  }
}

void enterFlightState() {
  flight_start_ms = millis();
  resetPressureTriggerTracking();
  setSequencerState(sequencer::State::FLIGHT);
  writeEepromFlag(sequencer::EEPROM_ADDR_FLIGHT_FLAG, kFlagSet);
}

void forceSeparation() {
  separation_servo.write(sequencer::SERVO_DEPLOY_DEG);
  if (!separation_commanded) {
    separation_commanded = true;
    writeEepromFlag(sequencer::EEPROM_ADDR_SEPARATION_FLAG, kFlagSet);
  }
  setSequencerState(sequencer::State::DEPLOYED);
}

void commandSeparation() {
  if (separation_commanded) {
    return;
  }
  if (sequencer_state != sequencer::State::FLIGHT) {
    return;
  }
  forceSeparation();
}

}  // namespace

void sequencer::init() {
  Serial.begin(kSerialBaud);
  eeprom_ready = EEPROM.begin(sequencer::EEPROM_SIZE_BYTES);
  if (!eeprom_ready) {
    Serial.println("EEPROM.begin failed; persistence disabled.");
  }

  Wire.begin(sequencer::PIN_I2C_SDA, sequencer::PIN_I2C_SCL);
  bmp_ready = bmp.begin_I2C(sequencer::BMP390_I2C_ADDRESS);
  if (bmp_ready) {
    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);
  }

  pinMode(sequencer::PIN_JACK_DETECT_IN, INPUT_PULLUP);
  pinMode(sequencer::PIN_LED_POWER, OUTPUT);
  pinMode(sequencer::PIN_LED_STATE, OUTPUT);
  pinMode(sequencer::PIN_LED_ACTUATOR, OUTPUT);
  pinMode(sequencer::PIN_OPTO_FLIGHT_OUT, OUTPUT);
  pinMode(sequencer::PIN_OPTO_SEPARATION_OUT, OUTPUT);
  pinMode(sequencer::PIN_BUZZER_OUT, OUTPUT);
  digitalWrite(sequencer::PIN_BUZZER_OUT,
               !sequencer::BUZZER_ACTIVE_LEVEL);

  jack_raw_state = readJackRemovedRaw();
  jack_debounced = jack_raw_state;
  jack_last_change_ms = millis();

  separation_servo.setPeriodHertz(sequencer::SERVO_PWM_FREQ_HZ);
  separation_servo.attach(sequencer::PIN_SERVO_PWM,
                          sequencer::SERVO_MIN_PULSE_US,
                          sequencer::SERVO_MAX_PULSE_US);
  separation_servo.write(jack_debounced ? sequencer::SERVO_DEPLOY_DEG
                                        : sequencer::SERVO_LOCK_DEG);

  digitalWrite(sequencer::PIN_LED_POWER, HIGH);

  const uint32_t now_ms = millis();
  last_setup_indicator_ms = now_ms;
  setup_indicator_on = true;

  const bool should_clear_eeprom =
      eeprom_ready &&
      (sequencer::EEPROM_CLEAR_ON_BOOT ||
       EEPROM.read(sequencer::EEPROM_ADDR_POWER_FLAG) == kEepromBlank);
  if (should_clear_eeprom) {
    bool eeprom_dirty = false;
    eeprom_dirty |=
        writeEepromByte(sequencer::EEPROM_ADDR_FLIGHT_FLAG, kFlagClear);
    eeprom_dirty |=
        writeEepromByte(sequencer::EEPROM_ADDR_SEPARATION_FLAG, kFlagClear);
    eeprom_dirty |=
        writeEepromByte(sequencer::EEPROM_ADDR_ARMED_FLAG, kFlagClear);
    eeprom_dirty |=
        writeEepromByte(sequencer::EEPROM_ADDR_SETUP_FLAG, kFlagClear);
    eeprom_dirty |= writeEepromByte(
        sequencer::EEPROM_ADDR_ERROR_CODE,
        static_cast<uint8_t>(sequencer::ErrorCode::NONE));
    eeprom_dirty |= writeEepromByte(
        sequencer::EEPROM_ADDR_LAST_STATE,
        static_cast<uint8_t>(sequencer::State::STANDBY));
    commitEepromIfDirty(eeprom_dirty);
  }

  writeEepromFlag(sequencer::EEPROM_ADDR_POWER_FLAG, kFlagSet);

  setSequencerState(sequencer::State::STANDBY);
  updateArmingState();
  updateArmingFlagsInEeprom();
  updateOutputs(now_ms);
}

void sequencer::tick() {
  const uint32_t now_ms = millis();
  const bool jack_prev = jack_debounced;
  updateJackDebounce(now_ms);
  const bool jack_rising = !jack_prev && jack_debounced;

  updateArmingState();
  updateArmingFlagsInEeprom();
  samplePressure(now_ms);

  if (sequencer_state == sequencer::State::STANDBY && is_armed &&
      jack_rising) {
    enterFlightState();
  }

  if (sequencer_state == sequencer::State::FLIGHT) {
    const uint32_t elapsed = now_ms - flight_start_ms;
    if (!separation_commanded && shouldDeployByPressure(elapsed)) {
      commandSeparation();
    } else if (!separation_commanded &&
               elapsed >= sequencer::SEPARATION_T_MS) {
      commandSeparation();
    } else if (elapsed >= sequencer::WINDOW_T2_MS) {
      forceSeparation();
    }
  }

  updateOutputs(now_ms);
}
