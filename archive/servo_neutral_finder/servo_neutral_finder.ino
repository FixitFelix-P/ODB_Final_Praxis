// servo_neutral_finder.ino
// Sweep the separation servo to locate its mechanical neutral.
//
// Serial commands (115200 baud):
//   s          — start sweep
//   h          — hold at current position
//   p <us>     — jump to pulse width <us> and hold
//   f <hz>     — set sweep frequency (full sweeps per second, default 1.0)
//   r <us>     — set sweep range start (default 500)
//   e <us>     — set sweep range end   (default 2400)
//   +          — step up   10 µs (hold mode)
//   -          — step down 10 µs (hold mode)
//   ?          — print current status

#include <Servo.h>  // standard library — works on Teensy, Arduino, etc.

// --- Hardware ---
constexpr uint8_t  SERVO_PIN  = 6;    // change to whichever pin your Teensy uses
constexpr uint16_t ABS_MIN_US = 900; // ouvert 
constexpr uint16_t ABS_MAX_US  = 2100; //fermé  
constexpr uint16_t STEP_US     = 20;   // µs per +/- manual step

// --- Sweep timing ---
// Loop ticks every TICK_MS.  sweep_step_us advances per tick.
// Default: 0.1 Hz → one full sweep every 10 s (very slow, easy to observe).
constexpr uint32_t TICK_MS           = 20;     // 50 Hz ticks → smooth motion
constexpr float    DEFAULT_SWEEP_HZ  = 0.5f;

Servo servo;

uint16_t sweep_min     = ABS_MIN_US;
uint16_t sweep_max     = ABS_MAX_US;
uint16_t current_us    = (ABS_MIN_US + ABS_MAX_US) / 2;
uint16_t sweep_step_us = 0;  // set in setup()
float    current_hz    = DEFAULT_SWEEP_HZ;
bool     sweeping      = true;
bool     dir_up        = true;

// ---------------------------------------------------------------------------

static void computeStep(float hz) {
  // µs to advance per TICK_MS so the full range is traversed in 1/hz seconds
  current_hz    = hz;
  float range   = sweep_max - sweep_min;
  float ticks_per_sweep = (1000.0f / hz) / TICK_MS;
  sweep_step_us = max(1U, (uint32_t)(range / ticks_per_sweep));
}

static void printStatus() {
  Serial.print("sweep="); Serial.print(sweeping ? "ON " : "OFF");
  Serial.print("  pos="); Serial.print(current_us);
  Serial.print(" us  range=["); Serial.print(sweep_min);
  Serial.print(","); Serial.print(sweep_max);
  Serial.print("]  step="); Serial.print(sweep_step_us);
  Serial.println(" us/tick");
}

static void handleSerial() {
  if (!Serial.available()) return;
  const char cmd = (char)Serial.read();

  switch (cmd) {
    case 's':
      sweeping = true;
      Serial.println(">> sweep ON");
      break;

    case 'h':
      sweeping = false;
      Serial.print(">> hold "); Serial.println(current_us);
      break;

    case 'p': {
      const int us = Serial.parseInt();
      if (us >= ABS_MIN_US && us <= ABS_MAX_US) {
        sweeping   = false;
        current_us = (uint16_t)us;
        servo.writeMicroseconds(current_us);
        Serial.print(">> set "); Serial.println(current_us);
      } else {
        Serial.print("!! out of range ["); Serial.print(ABS_MIN_US);
        Serial.print(","); Serial.print(ABS_MAX_US); Serial.println("]");
      }
      break;
    }

    case 'f': {
      const float hz = Serial.parseFloat();
      if (hz > 0.0f) {
        computeStep(hz);
        Serial.print(">> freq="); Serial.print(hz, 2);
        Serial.print(" Hz  step="); Serial.print(sweep_step_us); Serial.println(" us/tick");
      }
      break;
    }

    case 'r': {
      const int us = Serial.parseInt();
      if (us >= ABS_MIN_US && (uint16_t)us < sweep_max) {
        sweep_min = (uint16_t)us;
        computeStep(DEFAULT_SWEEP_HZ);
        Serial.print(">> range start="); Serial.println(sweep_min);
      }
      break;
    }

    case 'e': {
      const int us = Serial.parseInt();
      if ((uint16_t)us > sweep_min && us <= ABS_MAX_US) {
        sweep_max = (uint16_t)us;
        computeStep(DEFAULT_SWEEP_HZ);
        Serial.print(">> range end="); Serial.println(sweep_max);
      }
      break;
    }

    case '+':
      sweeping   = false;
      current_us = min((int)(current_us + STEP_US), (int)ABS_MAX_US);
      servo.writeMicroseconds(current_us);
      Serial.print(">> "); Serial.println(current_us);
      break;

    case '-':
      sweeping   = false;
      current_us = max((int)(current_us - STEP_US), (int)ABS_MIN_US);
      servo.writeMicroseconds(current_us);
      Serial.print(">> "); Serial.println(current_us);
      break;

    case '?':
      printStatus();
      break;

    default:
      break;
  }
}

// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  delay(500);

  servo.attach(SERVO_PIN, ABS_MIN_US, ABS_MAX_US);
  servo.writeMicroseconds(current_us);

  computeStep(DEFAULT_SWEEP_HZ);

  Serial.println("\n=== Servo Neutral Finder ===");
  Serial.println("s=sweep  h=hold  p<us>=set pos  f<hz>=speed  r<us>=min  e<us>=max  +=up  -=down  ?=status");
  printStatus();
}

void loop() {
  static uint32_t last_tick_ms = 0;
  const uint32_t  now          = millis();

  handleSerial();

  if (!sweeping || (now - last_tick_ms) < TICK_MS) return;
  last_tick_ms = now;

  if (dir_up) {
    if (current_us + sweep_step_us >= sweep_max) {
      current_us = sweep_max;
      dir_up     = false;
    } else {
      current_us += sweep_step_us;
    }
  } else {
    if (current_us <= sweep_min + sweep_step_us) {
      current_us = sweep_min;
      dir_up     = true;
    } else {
      current_us -= sweep_step_us;
    }
  }

  servo.writeMicroseconds(current_us);
  Serial.print("pos_us="); Serial.print(current_us);
  Serial.print("  freq=");  Serial.print(current_hz, 2);
  Serial.println(" Hz");
}
