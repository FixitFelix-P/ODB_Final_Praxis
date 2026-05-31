# Archive — not part of the active flight stack

Everything here was moved out of the repo root to declutter. **None of it is used
by the flight computer, the sequencer, the ground receiver, or the ground
station.** Kept for reference / bench work; safe to ignore for flight.

| Item | What it is |
|------|------------|
| `GIU_firmware/` | **Legacy monolithic OBC firmware**, superseded by `../giufirmwarehighfreq/`. Older 54-byte LoRa frame, no high-rate VN-200 config. **Do NOT flash for flight** — the current receiver expects the 56-byte frame. |
| `GPS_test/` | Bench sketch — VN-200 GPS-fix test. |
| `giufirmware_opto_only/` | Bench sketch — optocoupler line + flight state machine only. |
| `servo_neutral_finder/` | Bench tool — sweep a servo to find its mechanical neutral. |
| `servo_pulse_test/` | Bench tool — command canard servo angles over serial. |
| `vn200_icd.txt` | VN-200 Interface Control Document (vendor reference, used during development to verify the binary/ASCII protocol). |

## Active flight stack (lives at the repo root)

| Path | Role |
|------|------|
| `giufirmwarehighfreq/` | On-board computer (Teensy 4.1) — INS, canard/airbrake control, SD log, LoRa TX |
| `sequenceur/` | Recovery sequencer (ESP32) — launch detect + parachute deploy |
| `TBeam_receiver/` | Ground-station LoRa receiver (LilyGO T-Beam) |
| `serial_monitor.html` | Ground-station dashboard (Web Serial) |
| `extract_log.py` | Post-flight tool — pull `LOG.CSV` off the OBC SD card |
| `Cesaroni_2060K570-17A.csv` | Current motor thrust/mass curve (the dashboard embeds the same data) |
