# GIU Rocketry Avionics — System Guide

This is the top-level guide for the whole avionics stack: what each part does,
how to build and flash it, **the full flight sequence from power-on to after
touchdown (with which loops/systems are active at each step)**, and how to
operate and recover it.

For per-component code detail see each component's own guide:
`giufirmwarehighfreq/GUIDE.txt`, `sequenceur/sequenceur_guide.txt`,
`TBeam_receiver/GUIDE.txt`.

---

## 1. System overview

Three independent microcontrollers plus a ground station. They are deliberately
decoupled for safety — they share exactly **one wire** (an optocoupler line).

| Node | Hardware | Folder | Job |
|------|----------|--------|-----|
| **OBC** (flight computer) | Teensy 4.1 | `giufirmwarehighfreq/` | VN-200 INS, canard + airbrake control, SD log, LoRa telemetry |
| **Sequencer** (recovery) | ESP32 | `sequenceur/` | launch detect, parachute deploy, drives the opto line |
| **Ground receiver** | LilyGO T-Beam (ESP32) | `TBeam_receiver/` | receives LoRa, prints to USB serial |
| **Ground dashboard** | any laptop (Chrome/Edge) | `serial_monitor.html` | live display + analytics from the serial stream |

The **sequencer owns recovery** (the parachute). The **OBC only observes** the
flight phase over the opto line and gates its control loops on it — it never
commands the chute. The **ground station is read-only**.

---

## 2. Repository layout

```
giufirmwarehighfreq/   OBC firmware (Teensy 4.1)          <- the flight computer
sequenceur/            sequencer firmware (ESP32)
TBeam_receiver/        ground receiver firmware (T-Beam)
serial_monitor.html    ground dashboard (open in Chrome/Edge)
extract_log.py         post-flight: pull LOG.CSV off the OBC SD card
Cesaroni_2060K570-17A.csv   current motor thrust/mass curve
archive/               legacy + bench-test sketches + reference docs (not flown)
```

---

## 3. Build & flash

Each folder is its own Arduino sketch. Install the board cores + libraries, then
compile and upload each to its target board.

| Sketch | Board | Libraries |
|--------|-------|-----------|
| `giufirmwarehighfreq` | Teensy 4.1 (Teensyduino) | **SdFat v2**, RadioHead, Adafruit BMP3XX (+BusIO +Unified Sensor) |
| `sequenceur` | ESP32 | Adafruit BMP3XX (+BusIO); EEPROM/Wire built-in |
| `TBeam_receiver` | ESP32 (T-Beam) | RadioHead |

Notes:
- **SdFat must be v2.x** (the OBC uses `SdSpiConfig`/`DEDICATED_SPI`). v1 / the
  built-in `SD` library will not compile.
- The OBC and receiver LoRa settings **must match** (`869.525 MHz`, BW500/SF7,
  20 dBm). Change one → change both.
- Do **not** flash `archive/GIU_firmware/` — it is the superseded legacy build.

---

## 4. The optocoupler contract (the only inter-MCU link)

The sequencer drives one line; the OBC reads its edges (`INPUT_PULLUP`, pin 41).
This single bit carries the whole flight-phase handshake:

```
 Sequencer (drives)             OBC flight SM (reads edges)
 ──────────────────             ──────────────────────────
 STANDBY unarmed  → LOW
   │ jack inserted (arm)
 STANDBY armed    → HIGH  ──rising──▶  UNARMED → ARMED
   │ jack pulled (launch)
 FLIGHT           → LOW   ──falling─▶  ARMED   → FLIGHT
   │ apogee (baro/timer)
 DEPLOYED         → HIGH  ──rising──▶  FLIGHT  → PARACHUTE
                                       │ |accel|≈g for 2 s
                                       PARACHUTE → TOUCHDOWN
```

---

## 5. Flight sequence — power-on to post-touchdown

Each phase lists what is **active** on every node. "OBC 40 Hz loop" means the
fixed-rate control tick (sensors → state machine → control → SD log → telemetry).

### Phase 0 — Power-on / boot (on the pad)
- **Sequencer** boots (~2 s): LED self-test, → `STANDBY` unarmed, **opto LOW**,
  servo OPEN (door open), State LED blinking. (By design it powers up before the OBC.)
- **OBC** boots (~13 s: USB-serial wait + VN-200 config + LED/buzzer). A boot-sync
  gate reads the opto level for ~500 ms and seeds the state from it (LOW →
  `FS_UNARMED`). Then the **40 Hz loop starts**: sensors, VN-200, SD logging, and
  LoRa at the **idle 0.5 Hz** heartbeat. Canard + airbrake **inactive** (not FLIGHT).
- **Ground**: dashboard connected, showing the 0.5 Hz heartbeat — battery, GPS
  fix/sat count climbing, baro.

### Phase 1 — Pre-arm idle (jack OUT, unarmed)
- **Sequencer**: `STANDBY` unarmed, opto LOW, blinking State LED.
- **OBC**: `FS_UNARMED`, 40 Hz loop logging to SD, **0.5 Hz** health heartbeat.
- **Ground**: watch battery / GPS acquisition / sensor health flags before arming.

### Phase 2 — Arm  *(operator inserts the jack)*
- **Sequencer**: clean-slate re-arm — servo → **LOCK** (door shut), `is_armed`,
  **opto → HIGH**, State LED steady.
- **OBC**: opto rising edge → `FS_ARMED`. Telemetry switches to **full rate
  (20 Hz)**. Canard/airbrake still inactive.
- **Ground**: phase shows **ARMED**; full-rate telemetry.

### Phase 3 — Launch  *(operator pulls the jack)*
- **Sequencer**: `enterFlightState()` — flight clock starts, apogee detector
  reset, **opto → LOW**.
- **OBC**: opto falling edge → `FS_FLIGHT`, `flightStartMs` set. The **canard
  controller arms** (activates at T+4 s) and the **airbrake schedule starts**.
- **Ground**: phase shows **FLIGHT / launch**.

### Phase 4 — Boost & coast (`FLIGHT`)
- **OBC** 40 Hz loop, all systems live: VN-200 attitude/accel/gyro/GPS →
  **canard LQI** rolls the vehicle to the target from T+4 s (gated on fresh INS),
  **airbrakes** follow the time table (open after burnout, **retract by ~6.5 s**),
  SD at 40 Hz, LoRa at 20 Hz.
- **Sequencer**: `FLIGHT`, door LOCKED, sampling baro at 10 Hz; the **apogee
  detector is armed inside the window [T1≈7.2 s, Tnom=9 s]**.
- **Ground**: live attitude (3D rocket), thrust overlay vs the motor curve,
  trajectory, altitude/velocity/accel charts.

### Phase 5 — Apogee / deploy  *(sequencer fires the chute)*
- **Sequencer**: deploy trigger = **baro apogee inside [T1, Tnom]**, else at
  **Tnom**, else the **T2 hard fallback**. `forceSeparation()` → servo **DEPLOY**,
  SEPARATION flag set, → `DEPLOYED`, **opto → HIGH**, Actuator LED on.
- **OBC**: opto rising edge → `FS_PARACHUTE`. Canard → **neutral**, airbrake →
  **closed** (already retracted). SD + LoRa continue.
- **Ground**: phase shows **DEPLOYED / parachute**.

### Phase 6 — Descent under chute (`PARACHUTE`)
- **OBC**: 40 Hz loop, control surfaces neutral, SD + LoRa continue; the
  **touchdown detector** watches body |accel| ≈ g.
- **Sequencer**: `DEPLOYED`, opto HIGH, re-driving the servo to DEPLOY each tick.
- **Ground**: GPS track for locating the rocket.

### Phase 7 — Touchdown
- **OBC**: |accel| ≈ g held for 2 s → `FS_TOUCHDOWN`, `touchdownMs` stamped.
  **Full-rate telemetry continues** (so you get final GPS fixes).
- **Ground**: phase shows **TOUCHDOWN**.

### Phase 8 — Post-touchdown (recovery)
- **OBC**: **2 minutes after touchdown the LoRa radio is put to sleep** (telemetry
  off, to conserve battery). **SD logging keeps running** until power is removed.
- **Sequencer**: `DEPLOYED`, idle.
- **Ground**: use the last transmitted GPS fix to walk to the rocket.

### Phase 9 — Post-flight (on the ground)
- Pull `LOG.CSV` (SD card, or USB `SIZE`/`DUMP`/`LIST` via `extract_log.py`) and
  analyse. Baro altitude is derived from the logged pressure.

### Contingency — brown-out / in-flight reset
If the **sequencer** resets during flight *before* deploy (FLIGHT flag set,
SEPARATION not), it **resumes FLIGHT on boot** and deploys on the first of
barometric apogee or a safety timeout — so the chute still comes out. Re-inserting
the jack on the ground always returns it to a clean armed state.

---

## 6. Operating procedure (field checklist)

1. **Power on** both flight MCUs (sequencer first is fine — it's the default).
2. **Ground check** (dashboard, idle 0.5 Hz): batteries green (6.6–7.8 V), GPS
   fix = 3D with healthy sat count, baro/temp sane, health flags (INA/BMP/SD/VN) on.
3. **Arm**: insert the jack → sequencer LOCKs the door, State LED steady, the
   dashboard flips to ARMED and full-rate telemetry. Confirm the door is shut.
4. **Launch**: the jack pull at lift-off starts FLIGHT automatically.
5. **Recover**: after deploy + landing, walk to the last GPS fix (radio sleeps
   ~2 min after touchdown).
6. **Post-flight**: extract `LOG.CSV` with `extract_log.py`.

---

## 7. What runs where (offload summary)

The **LoRa frame is raw sensor data only** — essentially all analytics are on the
ground. The OBC does only what must be on-board: sensor ingestion, **real-time
closed-loop control** (flight SM, canard LQI, airbrake schedule), the touchdown
detector, raw SD logging, and frame packing. The **ground dashboard derives**
thrust (variable-mass), every acceleration, flight-path angle, baro altitude/AGL,
trajectory, link/GPS quality, etc. (details in `TBeam_receiver/GUIDE.txt`).

---

## 8. Tuning before flight

Per-vehicle constants are flagged `⚙ FLIGHT TUNABLE` and indexed at the top of
`giufirmwarehighfreq/config.h` (OBC) and `sequenceur/sequencer.h` (sequencer).
The values that genuinely must be set/calibrated:

- **OBC** — `CANARD_PULSE_NEUTRAL` (bench), `AIRBRAKE_PULSE_CLOSED/OPEN` (bench),
  the canard `LQR_GAINS` (canard.ino, placeholder), the `AIRBRAKE_TABLE`
  (airbrake.ino, from your sim), `TOUCHDOWN_*`, `LOW_BATT_SHUTDOWN_V`, `LORA_*`.
- **Sequencer** — `SEPARATION_T_MS` (nominal apogee time), the baro apogee
  thresholds, `RECOVERY_DEPLOY_TIMEOUT_MS`, the servo LOCK/DEPLOY pulses, and keep
  `EEPROM_CLEAR_ON_BOOT = false`.

> The firmware compiles and uploads with the placeholder values, but it is **not
> flight-tuned** until the canard gains, the canard neutral, and the airbrake
> table are filled in and the apogee threshold is bench-checked.
