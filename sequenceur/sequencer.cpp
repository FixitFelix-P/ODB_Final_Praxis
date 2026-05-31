#include "sequencer.h"

#include <Adafruit_BMP3XX.h>
#include <EEPROM.h>
#include <Wire.h>

namespace {

Adafruit_BMP3XX bmp;

// ---------------------------------------------------------------------------
// Servo driver (raw LEDC — avoids ESP32Servo, which hangs in attach() on some
// S3 / library-version combos).
// ---------------------------------------------------------------------------
constexpr uint32_t kServoPeriodUs = 20000;  // 50 Hz → 20 ms period.
constexpr uint8_t  kServoResBits  = 14;     // 14-bit duty → ~1.2 us / step.
constexpr uint8_t  kServoChannel  = 0;      // Used by the legacy LEDC API.

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
inline bool servoSetup(const uint8_t pin) {
  return ledcAttach(pin, 50, kServoResBits);
}
inline void servoWriteUs(const uint8_t pin, const uint16_t pulse_us) {
  const uint32_t duty =
      (static_cast<uint32_t>(pulse_us) << kServoResBits) / kServoPeriodUs;
  ledcWrite(pin, duty);
}
#else
inline bool servoSetup(const uint8_t pin) {
  ledcSetup(kServoChannel, 50, kServoResBits);
  ledcAttachPin(pin, kServoChannel);
  return true;
}
inline void servoWriteUs(const uint8_t /*pin*/, const uint16_t pulse_us) {
  const uint32_t duty =
      (static_cast<uint32_t>(pulse_us) << kServoResBits) / kServoPeriodUs;
  ledcWrite(kServoChannel, duty);
}
#endif

// Flight state
sequencer::State sequencer_state      = sequencer::State::STANDBY;
bool             separation_commanded = false;
uint32_t         flight_start_ms      = 0;
bool             is_armed             = false;

// In-flight reset recovery: true when this power cycle resumed an interrupted
// flight. In recovery mode the lost millis() clock is NOT trusted — deployment
// runs on baro apogee + RECOVERY_DEPLOY_TIMEOUT_MS instead of the T1/Tnom/T2
// timeline.
bool             recovery_mode        = false;

// Barometric apogee detector (active only while FLIGHT).
float            min_pressure_pa      = 3.4e38f;  // running minimum = max altitude
uint8_t          apogee_confirm       = 0;        // consecutive "rising" samples
bool             apogee_detected      = false;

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
// LED helpers (polarity-aware)
// ---------------------------------------------------------------------------

inline uint8_t ledLevel(const bool on) {
  return sequencer::LED_ACTIVE_LOW ? (on ? LOW : HIGH) : (on ? HIGH : LOW);
}

inline void setLed(const uint8_t pin, const bool on) {
  digitalWrite(pin, ledLevel(on));
}

void allLedsOff() {
  setLed(sequencer::PIN_LED_POWER,    false);
  setLed(sequencer::PIN_LED_STATE,    false);
  setLed(sequencer::PIN_LED_ACTUATOR, false);
}

// Walks each LED individually so wiring/polarity can be verified visually.
// Sequence: power → state → actuator → (all on) → all off.
void ledSelfTest() {
  const uint8_t leds[] = {
      sequencer::PIN_LED_POWER,
      sequencer::PIN_LED_STATE,
      sequencer::PIN_LED_ACTUATOR,
  };
  allLedsOff();
  delay(200);
  for (const uint8_t pin : leds) {
    setLed(pin, true);
    delay(300);
    setLed(pin, false);
    delay(150);
  }
  for (const uint8_t pin : leds) setLed(pin, true);
  delay(400);
  allLedsOff();
}

const char* stateName(const sequencer::State s) {
  switch (s) {
    case sequencer::State::STANDBY:  return "STANDBY";
    case sequencer::State::FLIGHT:   return "FLIGHT";
    case sequencer::State::DEPLOYED: return "DEPLOYED";
  }
  return "?";
}

// Once-per-second diagnostic line so you can see what the firmware
// THINKS is happening without poking at the LEDs.
uint32_t last_heartbeat_ms = 0;
void heartbeat(const uint32_t now_ms) {
  if ((now_ms - last_heartbeat_ms) < 1000U) return;
  last_heartbeat_ms = now_ms;
  Serial.print("[HB] t=");
  Serial.print(now_ms);
  Serial.print(" state=");
  Serial.print(stateName(sequencer_state));
  Serial.print(" armed=");
  Serial.print(is_armed ? "Y" : "N");
  Serial.print(" jack_dbnc=");
  Serial.print(jack_debounced ? "OUT" : "IN");
  Serial.print(" jack_raw_pin=");
  Serial.print(digitalRead(sequencer::PIN_JACK_DETECT_IN));
  Serial.print(" sep=");
  Serial.print(separation_commanded ? "Y" : "N");
  Serial.print(" opto=");
  Serial.println(digitalRead(sequencer::PIN_OPTO_OUT) ? "HIGH" : "LOW");
}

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

// Wipe the in-flight persistence so the next reboot is treated as a clean
// ground start (no recovery). Called on every ground (re)arm and on the first
// power-up of a blank EEPROM.
void clearFlightPersistence() {
  bool dirty = false;
  dirty |= writeEepromByte(sequencer::EEPROM_ADDR_FLIGHT_FLAG,     kFlagClear);
  dirty |= writeEepromByte(sequencer::EEPROM_ADDR_SEPARATION_FLAG, kFlagClear);
  dirty |= writeEepromByte(sequencer::EEPROM_ADDR_LAST_STATE,
                           static_cast<uint8_t>(sequencer::State::STANDBY));
  commitEepromIfDirty(dirty);
}

// ---------------------------------------------------------------------------
// Barometric apogee detector
// ---------------------------------------------------------------------------

void resetApogeeDetector() {
  min_pressure_pa = 3.4e38f;
  apogee_confirm  = 0;
  apogee_detected = false;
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

// Jack inserted = ground (re)arm. Always a CLEAN SLATE: lock the door, arm,
// reset the flight state + apogee detector, and wipe the in-flight EEPROM flags.
// In flight the jack is never re-inserted, so this only ever runs on the ground —
// which is what keeps the arm sequence re-doable across reboots with no code change.
void armAndReset() {
  servoWriteUs(sequencer::PIN_SERVO_PWM, sequencer::SERVO_LOCK_PULSE_US);
  is_armed             = true;
  recovery_mode        = false;
  separation_commanded = false;
  flight_start_ms      = 0;
  resetApogeeDetector();
  clearFlightPersistence();                       // wipes flags + persists STANDBY
  sequencer_state      = sequencer::State::STANDBY;
  Serial.println("[EVENT] Armed (jack inserted) — clean slate.");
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
// Pressure sensor — logging + barometric apogee detection
// ---------------------------------------------------------------------------

void samplePressure(const uint32_t now_ms) {
  if (!bmp_ready) return;
  if ((now_ms - last_pressure_sample_ms) < sequencer::PRESSURE_SAMPLE_PERIOD_MS) return;
  last_pressure_sample_ms = now_ms;
  if (!bmp.performReading()) return;
  pressure_pa = bmp.pressure;

  // Apogee detection (only meaningful while ascending/coasting in FLIGHT).
  // Track the minimum pressure (= maximum altitude). Once pressure climbs back
  // APOGEE_DETECT_RISE_PA above that minimum for APOGEE_DETECT_CONFIRM_COUNT
  // samples in a row, the rocket is confirmed descending → apogee passed.
  if (sequencer_state == sequencer::State::FLIGHT && !apogee_detected) {
    if (pressure_pa < min_pressure_pa) {
      min_pressure_pa = pressure_pa;     // new altitude high → keep climbing
      apogee_confirm  = 0;
    } else if (pressure_pa >= min_pressure_pa + sequencer::APOGEE_DETECT_RISE_PA) {
      if (++apogee_confirm >= sequencer::APOGEE_DETECT_CONFIRM_COUNT) {
        apogee_detected = true;
        Serial.println("[BARO] Apogee detected (pressure rising).");
      }
    } else {
      apogee_confirm = 0;                // inside the noise band → not yet
    }
  }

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
  Serial.print("[STATE] ");
  Serial.print(stateName(sequencer_state));
  Serial.print(" -> ");
  Serial.println(stateName(next));
  sequencer_state = next;
  writeEepromState(next);
}

void enterFlightState() {
  flight_start_ms = millis();
  resetApogeeDetector();                 // start tracking the altitude max from launch
  setSequencerState(sequencer::State::FLIGHT);
  writeEepromFlag(sequencer::EEPROM_ADDR_FLIGHT_FLAG, kFlagSet);
}

// Servo always re-driven (robust against PWM glitch).
// EEPROM and state transition happen only on the first call.
void forceSeparation() {
  servoWriteUs(sequencer::PIN_SERVO_PWM, sequencer::SERVO_DEPLOY_PULSE_US);
  if (separation_commanded) return;
  separation_commanded = true;
  writeEepromFlag(sequencer::EEPROM_ADDR_SEPARATION_FLAG, kFlagSet);
  setSequencerState(sequencer::State::DEPLOYED);
  Serial.println("[EVENT] Separation commanded.");
}

// ---------------------------------------------------------------------------
// Outputs
// ---------------------------------------------------------------------------

void updateOutputs(const uint32_t now_ms) {
  // LED polarity is controlled by sequencer::LED_ACTIVE_LOW.
  // setLed(pin, true) lights the LED regardless of wiring.

  // Power LED: always ON.
  setLed(sequencer::PIN_LED_POWER, true);

  // Actuator LED: ON once deployed.
  setLed(sequencer::PIN_LED_ACTUATOR,
         sequencer_state == sequencer::State::DEPLOYED);

  // State LED: slow blink while unarmed, steady ON once armed.
  if (isSetupSequenceActive()) {
    if ((now_ms - last_setup_indicator_ms) >= sequencer::SETUP_INDICATOR_PERIOD_MS) {
      last_setup_indicator_ms = now_ms;
      setup_indicator_on      = !setup_indicator_on;
    }
    setLed(sequencer::PIN_LED_STATE, setup_indicator_on);
  } else {
    setup_indicator_on = true;  // Resume blink phase cleanly if ever disarmed.
    setLed(sequencer::PIN_LED_STATE, true);  // armed / flight / deployed
  }

  // OBC opto output (single channel, GPIO45) — active-HIGH, no inversion in
  // the opto path. The OBC's flight state machine advances on each EDGE, so
  // we toggle the line on every major event to give it a transition to lock on:
  //   STANDBY unarmed → LOW
  //   STANDBY armed   → HIGH   (rising edge → OBC UNARMED → ARMED)
  //   FLIGHT          → LOW    (falling edge → OBC ARMED   → FLIGHT)
  //   DEPLOYED        → HIGH   (rising edge → OBC FLIGHT   → PARACHUTE)
  const bool opto_high =
      (sequencer_state == sequencer::State::STANDBY && is_armed) ||
      (sequencer_state == sequencer::State::DEPLOYED);
  digitalWrite(sequencer::PIN_OPTO_OUT, opto_high ? HIGH : LOW);
}

}  // namespace

// ===========================================================================
// Public API
// ===========================================================================

void sequencer::init() {
  Serial.begin(kSerialBaud);
  delay(50);  // Let USB-CDC enumerate before the first print.
  Serial.println();
  Serial.println("[BOOT] Sequencer starting.");
  Serial.print("[BOOT] LED_ACTIVE_LOW=");
  Serial.println(sequencer::LED_ACTIVE_LOW ? "true (anode→VCC)" : "false (anode→GPIO)");

  // Configure GPIOs FIRST so LEDs reach a known OFF state before anything
  // that could block (I2C, EEPROM, etc.).
  pinMode(sequencer::PIN_JACK_DETECT_IN, INPUT_PULLUP);
  pinMode(sequencer::PIN_LED_POWER,      OUTPUT);
  pinMode(sequencer::PIN_LED_STATE,      OUTPUT);
  pinMode(sequencer::PIN_LED_ACTUATOR,   OUTPUT);
  pinMode(sequencer::PIN_OPTO_OUT,       OUTPUT);

  allLedsOff();
  digitalWrite(sequencer::PIN_OPTO_OUT, LOW);

  // EEPROM up FIRST — the recovery decision depends on the persisted flags.
  eeprom_ready = EEPROM.begin(sequencer::EEPROM_SIZE_BYTES);
  if (!eeprom_ready) {
    Serial.println("[WARN] EEPROM.begin failed — persistence/recovery disabled.");
  }

  // Source of truth for recovery = the persisted flags, NOT the jack:
  //   FLIGHT set & SEPARATION clear -> in-flight reset before deploy -> resume.
  //   SEPARATION set                -> chute already out / completed test -> ground.
  //   FLIGHT clear                  -> never launched -> ground.
  const bool first_ever_boot =
      eeprom_ready && EEPROM.read(sequencer::EEPROM_ADDR_POWER_FLAG) == kEepromBlank;
  bool flight_flag = false, sep_flag = false;
  if (eeprom_ready && !first_ever_boot) {
    flight_flag = EEPROM.read(sequencer::EEPROM_ADDR_FLIGHT_FLAG)     == kFlagSet;
    sep_flag    = EEPROM.read(sequencer::EEPROM_ADDR_SEPARATION_FLAG) == kFlagSet;
  }
  recovery_mode = eeprom_ready && !sequencer::EEPROM_CLEAR_ON_BOOT &&
                  flight_flag && !sep_flag;

  // LED self-test only on a normal ground boot — skip in recovery to keep
  // in-flight downtime to a minimum.
  if (sequencer::RUN_LED_SELF_TEST_ON_BOOT && !recovery_mode) {
    Serial.println("[BOOT] LED self-test: power -> state -> actuator -> all.");
    ledSelfTest();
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
    Serial.println("[WARN] BMP390 not found — baro apogee disabled "
                   "(time-based deploy still active).");
  }

  // Read jack state immediately so arming is consistent at power-on.
  jack_raw_state      = readJackRemovedRaw();
  jack_debounced      = jack_raw_state;
  jack_last_change_ms = millis();

  Serial.println("[INIT] Attaching servo (raw LEDC)...");
  const bool servo_ok = servoSetup(sequencer::PIN_SERVO_PWM);
  Serial.print("[INIT] Servo attach -> ");
  Serial.println(servo_ok ? "ok" : "FAIL");

  // Apply the boot decision now that the servo is live.
  if (recovery_mode) {
    // Resume the interrupted flight. The flight clock is gone, so deployment
    // runs on baro apogee + RECOVERY_DEPLOY_TIMEOUT_MS (handled in tick()).
    is_armed             = true;
    separation_commanded = false;
    sequencer_state      = sequencer::State::FLIGHT;
    resetApogeeDetector();
    flight_start_ms      = millis();   // reference for the recovery timeout only
    servoWriteUs(sequencer::PIN_SERVO_PWM, sequencer::SERVO_LOCK_PULSE_US);
    Serial.println("[RECOVERY] In-flight reset (pre-deploy) — resuming FLIGHT, "
                   "baro + timeout armed.");
  } else {
    // Normal ground boot: wipe any stale in-flight flags so the NEXT reboot is
    // also clean, then derive the arm state from the jack.
    if (eeprom_ready) clearFlightPersistence();
    if (jack_debounced) {                                    // jack OUT -> unarmed
      servoWriteUs(sequencer::PIN_SERVO_PWM, sequencer::SERVO_DEPLOY_PULSE_US);  // door OPEN at standby
      sequencer_state = sequencer::State::STANDBY;
    } else {                                                 // jack IN  -> armed
      armAndReset();
    }
  }

  writeEepromFlag(sequencer::EEPROM_ADDR_POWER_FLAG, kFlagSet);

  const uint32_t now_ms   = millis();
  last_setup_indicator_ms = now_ms;
  setup_indicator_on      = true;

  updateArmingFlagsInEeprom();
  updateOutputs(now_ms);

  Serial.print("[BOOT] Init complete. Jack: ");
  Serial.print(jack_debounced ? "OUT" : "IN");
  Serial.print(", state: ");
  Serial.print(stateName(sequencer_state));
  Serial.print(", armed: ");
  Serial.println(is_armed ? "yes" : "no");
}

void sequencer::tick() {
  const uint32_t now_ms    = millis();
  const bool     jack_prev = jack_debounced;
  updateJackDebounce(now_ms);
  const bool jack_pulled   = !jack_prev && jack_debounced;  // OUT edge -> launch
  const bool jack_inserted =  jack_prev && !jack_debounced; // IN  edge -> (re)arm

  // Jack inserted at any time = ground (re)arm -> clean slate. In flight the
  // jack is never re-inserted, so this only fires on the ground, which is what
  // makes the boot/arm sequence re-doable across reboots without a code change.
  if (jack_inserted) armAndReset();

  updateArmingFlagsInEeprom();
  samplePressure(now_ms);

  // Launch: STANDBY + armed + jack pulled -> start the flight clock.
  if (sequencer_state == sequencer::State::STANDBY && is_armed && jack_pulled) {
    enterFlightState();
    Serial.println("[EVENT] Launch detected (jack pulled).");
  }

  // Deployment decision. forceSeparation() transitions to DEPLOYED + writes
  // EEPROM on the first call and re-drives the servo on every call; the FLIGHT
  // gate then closes, so the trigger logic runs exactly until deploy.
  if (sequencer_state == sequencer::State::FLIGHT) {
    const uint32_t elapsed = now_ms - flight_start_ms;
    bool        deploy = false;
    const char* why    = "";

    if (recovery_mode) {
      // Lost-clock recovery: baro apogee is primary, timeout is the backstop.
      if (apogee_detected) {
        deploy = true; why = "recovery: baro apogee";
      } else if (elapsed >= sequencer::RECOVERY_DEPLOY_TIMEOUT_MS) {
        deploy = true; why = "recovery: timeout";
      }
    } else {
      // Nominal timeline: baro complements the ballistic time inside [T1, Tnom].
      if (elapsed >= sequencer::WINDOW_T2_MS) {
        deploy = true; why = "T2 hard fallback";
      } else if (elapsed >= sequencer::SEPARATION_T_MS) {
        deploy = true; why = "Tnominal (ballistic)";
      } else if (elapsed >= sequencer::WINDOW_T1_MS && apogee_detected) {
        deploy = true; why = "baro apogee in window";
      }
    }

    if (deploy) {
      Serial.print("[EVENT] Deploy trigger: ");
      Serial.println(why);
      forceSeparation();
    }
  }

  updateOutputs(now_ms);
  heartbeat(now_ms);
}
