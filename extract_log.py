#!/usr/bin/env python3
"""
extract_log.py — Pull LOG.CSV off the GIU onboard SD card.

Two modes
---------
Serial mode  (works without removing the SD card — uses the flight firmware's
              built-in SIZE / DUMP / LIST serial commands):
  1. Connect the Teensy (running giufirmwarehighfreq) over USB.
  2. Run:

     python3 extract_log.py --port auto           # auto-detect Teensy
     python3 extract_log.py --port /dev/cu.usbmodem14101

SD card mode  (insert SD card into laptop):
     python3 extract_log.py                       # auto-detect mount
     python3 extract_log.py /Volumes/MYSD

Common options:
  -o, --out-dir DIR   Where to save the file (default: current directory)
  --no-summary        Skip flight statistics printout
  --keep-name         Save as LOG.CSV instead of a timestamped filename
  --list              Show detected ports / SD cards and exit

No third-party packages required (macOS / Linux).
On Windows, install pyserial:  pip install pyserial
"""

import sys, os, shutil, csv, math, platform, glob, argparse, time, select
from datetime import datetime, timezone

# ── Constants ────────────────────────────────────────────────────────────────
LOG_NAME = "LOG.CSV"
SERIAL_BAUD = 115200
SERIAL_TIMEOUT = 15   # seconds to wait for Teensy response

# Must match the CSV header written in telemetry.ino initSD().
EXPECTED_HEADER = [
    "t_ms", "CAM1", "CAM2", "BUZZER", "opto_high",
    "canard_deg", "airbrake_deg",
    "CH1_bus_V", "CH1_cur_mA", "CH2_bus_V", "CH2_cur_mA", "CH3_bus_V", "CH3_cur_mA",
    "temp_C", "pressure_hPa",
    "ins_mode", "yaw", "pitch", "roll", "gyroX", "gyroY", "gyroZ",
    "gnssFix", "numSats", "vn_lat", "vn_lon", "vn_alt", "velN", "velE", "velD",
    "vnAsciiHz", "vnBinHz",
    "fs_unarmed", "fs_armed", "fs_flight", "fs_parachute", "fs_touchdown", "seq_synced",
]

# VN-200 INS Status mode (low 2 bits of the INS status word — see ICD §2.7.1).
INS_MODE = {0: "NotTracking", 1: "Aligning", 2: "Tracking", 3: "GnssLost"}

# ── SD-card discovery ─────────────────────────────────────────────────────────
def find_sd_cards():
    system = platform.system()
    if system == "Darwin":
        candidates = glob.glob("/Volumes/*")
    elif system == "Linux":
        candidates = (glob.glob("/media/*/*")
                      + glob.glob("/run/media/*/*")
                      + glob.glob("/mnt/*"))
    elif system == "Windows":
        import string
        candidates = [f"{l}:\\" for l in string.ascii_uppercase
                      if os.path.exists(f"{l}:\\")]
    else:
        candidates = []
    return [c for c in candidates if os.path.isfile(os.path.join(c, LOG_NAME))]


# ── Teensy serial-port discovery ──────────────────────────────────────────────
def find_teensy_ports():
    """Return candidate Teensy USB-serial device paths (no external deps)."""
    system = platform.system()
    if system == "Darwin":
        return sorted(glob.glob("/dev/cu.usbmodem*"))
    elif system == "Linux":
        return sorted(glob.glob("/dev/ttyACM*"))
    else:
        # Windows: fall back to pyserial if available
        try:
            import serial.tools.list_ports
            return [p.device for p in serial.tools.list_ports.comports()
                    if p.vid == 0x16C0]
        except ImportError:
            return []


# ── Stdlib serial port (macOS / Linux, no pyserial) ───────────────────────────
def _open_port(device, timeout):
    """
    Open *device* for raw binary I/O using only stdlib termios + select.
    Returns a context-manager with .write(), .readline(), and .read(n).
    Falls back to pyserial on Windows where termios is unavailable.
    """
    if platform.system() == "Windows":
        try:
            import serial as _serial
        except ImportError:
            sys.exit(
                "ERROR: pyserial is required on Windows.\n"
                "  Run:  pip install pyserial"
            )
        s = _serial.Serial(device, SERIAL_BAUD, timeout=timeout)

        class _PyserialPort:
            def write(self, data):      s.write(data)
            def readline(self):         return s.readline().rstrip(b"\r\n")
            def read(self, n):          return s.read(n)
            def flush_input(self):      s.reset_input_buffer()
            def close(self):            s.close()
            def __enter__(self):        return self
            def __exit__(self, *_):     self.close()

        return _PyserialPort()

    # ── macOS / Linux path ────────────────────────────────────────────────────
    import termios, tty

    fd = os.open(device, os.O_RDWR | os.O_NOCTTY)
    saved = termios.tcgetattr(fd)
    tty.setraw(fd)

    class _Port:
        def write(self, data: bytes):
            os.write(fd, data)

        def readline(self) -> bytes:
            buf = b""
            while True:
                ready, _, _ = select.select([fd], [], [], timeout)
                if not ready:
                    raise TimeoutError("No response from Teensy — check upload and cable")
                ch = os.read(fd, 1)
                if not ch or ch == b"\n":
                    return buf
                if ch != b"\r":
                    buf += ch

        def read(self, n: int) -> bytes:
            buf = bytearray()
            while len(buf) < n:
                ready, _, _ = select.select([fd], [], [], timeout)
                if not ready:
                    raise TimeoutError(
                        f"Timeout: received {len(buf):,}/{n:,} bytes"
                    )
                chunk = os.read(fd, min(n - len(buf), 4096))
                if not chunk:
                    raise EOFError("Port closed unexpectedly")
                buf.extend(chunk)
            return bytes(buf)

        def flush_input(self):
            import termios as _t
            _t.tcflush(fd, _t.TCIFLUSH)

        def close(self):
            import termios as _t
            try:
                _t.tcsetattr(fd, _t.TCSANOW, saved)
            finally:
                os.close(fd)

        def __enter__(self):    return self
        def __exit__(self, *_): self.close()

    return _Port()


# ── Header validation ─────────────────────────────────────────────────────────
def check_header(path):
    with open(path, newline="") as f:
        first = f.readline().strip()
    actual  = [c.strip() for c in first.split(",")]
    missing = [c for c in EXPECTED_HEADER if c not in actual]
    extra   = [c for c in actual if c not in EXPECTED_HEADER]
    return actual, missing, extra


# ── Flight summary ─────────────────────────────────────────────────────────────
def fval(row, col, default=float("nan")):
    try:
        return float(row[col])
    except (KeyError, ValueError, TypeError):
        return default

def phase_first_time(rows, flag_col):
    for r in rows:
        if fval(r, flag_col) == 1.0:
            return fval(r, "t_ms")
    return None

def summarize(path):
    rows = []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            rows.append(row)
    n = len(rows)
    if n == 0:
        print("  (no data rows)")
        return

    t0, t_end = fval(rows[0], "t_ms"), fval(rows[-1], "t_ms")
    dur = (t_end - t0) / 1000.0

    # Baro altitude is derived here (post-processing, ground side) from the logged
    # raw pressure — the firmware no longer computes it on-board. Uses ISA standard
    # sea-level pressure; substitute the launch-site QNH for absolute MSL altitude.
    def baro_alt(p_hPa):
        return 44330.0 * (1.0 - (p_hPa / 1013.25) ** 0.1903)
    alts_baro = [baro_alt(fval(r, "pressure_hPa")) for r in rows
                 if not math.isnan(fval(r, "pressure_hPa")) and fval(r, "pressure_hPa") > 0]
    max_alt_baro = max(alts_baro) if alts_baro else float("nan")

    alts_gps = [fval(r, "vn_alt") for r in rows if fval(r, "gnssFix") >= 3]
    max_alt_gps = max(alts_gps) if alts_gps else float("nan")

    speeds = []
    for r in rows:
        vN, vE, vD = fval(r, "velN"), fval(r, "velE"), fval(r, "velD")
        if not any(math.isnan(v) for v in (vN, vE, vD)):
            speeds.append(math.sqrt(vN**2 + vE**2 + vD**2))
    max_speed = max(speeds) if speeds else float("nan")

    verts = [-fval(r, "velD") for r in rows if not math.isnan(fval(r, "velD"))]
    max_climb = max(verts) if verts else float("nan")

    sats = [fval(r, "numSats") for r in rows if not math.isnan(fval(r, "numSats"))]
    max_sats = int(max(sats)) if sats else 0

    ins_counts = {}
    for r in rows:
        k = str(int(fval(r, "ins_mode", -1)))
        ins_counts[k] = ins_counts.get(k, 0) + 1
    ins_str = "  ".join(f"{INS_MODE.get(int(k), k)}×{v}"
                        for k, v in sorted(ins_counts.items()))

    def fmt(t_ms):
        return f"{t_ms/1000:.2f} s" if t_ms is not None and not math.isnan(t_ms) else "—"

    t_armed     = phase_first_time(rows, "fs_armed")
    t_flight    = phase_first_time(rows, "fs_flight")
    t_parachute = phase_first_time(rows, "fs_parachute")
    t_touchdown = phase_first_time(rows, "fs_touchdown")
    rate_hz     = n / dur if dur > 0 else 0

    print()
    print("  ┌─ Flight summary ────────────────────────────────────┐")
    print(f"  │  Rows            {n:>8,}  ({rate_hz:.1f} Hz avg)")
    print(f"  │  Duration        {dur:>8.1f} s  ({t0/1000:.1f} → {t_end/1000:.1f} s)")
    print(f"  │  Max alt  baro   {max_alt_baro:>8.1f} m")
    if not math.isnan(max_alt_gps):
        print(f"  │  Max alt  GPS    {max_alt_gps:>8.1f} m")
    if not math.isnan(max_speed):
        print(f"  │  Max speed       {max_speed:>8.1f} m/s")
    if not math.isnan(max_climb):
        print(f"  │  Max climb rate  {max_climb:>8.1f} m/s")
    print(f"  │  GPS sats (peak) {max_sats:>8}")
    print(f"  │  INS modes       {ins_str}")
    print(f"  │  Armed      @    {fmt(t_armed):>10}")
    print(f"  │  Launch     @    {fmt(t_flight):>10}")
    print(f"  │  Parachute  @    {fmt(t_parachute):>10}")
    print(f"  │  Touchdown  @    {fmt(t_touchdown):>10}")
    print("  └────────────────────────────────────────────────────┘")


# ── Destination path helper ───────────────────────────────────────────────────
def make_dst(out_dir, keep_name):
    os.makedirs(out_dir, exist_ok=True)
    if keep_name:
        name = LOG_NAME
    else:
        ts   = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%SZ")
        name = f"giu_log_{ts}.csv"
    return os.path.join(os.path.abspath(out_dir), name)


# ── Serial mode ───────────────────────────────────────────────────────────────
def serial_extract(port, out_dir, keep_name, no_summary):
    if port == "auto":
        candidates = find_teensy_ports()
        if not candidates:
            sys.exit(
                "ERROR: No Teensy USB port detected.\n"
                "  Make sure the flight firmware is running and the USB cable is connected.\n"
                "  Or specify the port explicitly:  --port /dev/cu.usbmodem14101"
            )
        port = candidates[0]
        if len(candidates) > 1:
            print(f"WARNING: Multiple Teensy ports found — using {port}", file=sys.stderr)

    print(f"Connecting  : {port} @ {SERIAL_BAUD} baud")

    with _open_port(port, SERIAL_TIMEOUT) as s:
        time.sleep(0.8)      # let Teensy finish its setup() print
        s.flush_input()

        # ── Ask for file size ────────────────────────────────
        s.write(b"SIZE\n")
        resp = s.readline().decode(errors="replace").strip()
        if resp.startswith("ERROR"):
            sys.exit(f"Teensy: {resp}")
        try:
            file_size = int(resp)
        except ValueError:
            sys.exit(f"Unexpected SIZE response: {resp!r}")
        print(f"File size   : {file_size:,} bytes")

        # ── Request dump ─────────────────────────────────────
        s.write(b"DUMP\n")
        start_line = s.readline().decode(errors="replace").strip()
        if not start_line.startswith("START"):
            sys.exit(f"Expected 'START <n>', got: {start_line!r}")
        expected = int(start_line.split()[1])

        # ── Receive raw bytes with progress bar ──────────────
        bar_w = 40
        data = bytearray()
        while len(data) < expected:
            chunk = s.read(min(4096, expected - len(data)))
            data.extend(chunk)
            done = int(bar_w * len(data) / expected)
            pct  = 100 * len(data) / expected
            sys.stdout.write(
                f"\r  Receiving  : [{'█'*done}{'░'*(bar_w-done)}]"
                f"  {len(data):,}/{expected:,}  {pct:.0f}%"
            )
            sys.stdout.flush()
        print()   # newline after progress bar

        # Consume trailing "\nEND\n"
        s.read(1)   # the \n before END
        end_line = s.readline().decode(errors="replace").strip()
        if end_line != "END":
            print(f"WARNING: expected 'END', got {end_line!r}", file=sys.stderr)

    # ── Save ─────────────────────────────────────────────────
    dst = make_dst(out_dir, keep_name)
    with open(dst, "wb") as f:
        f.write(data)
    print(f"Saved       : {dst}  ({len(data):,} bytes)")

    _check_and_summarize(dst, no_summary)


# ── SD-card mode ──────────────────────────────────────────────────────────────
def sdcard_extract(mount, out_dir, keep_name, no_summary):
    if mount:
        src = os.path.join(mount, LOG_NAME)
        if not os.path.isfile(src):
            sys.exit(f"ERROR: {src} not found.")
    else:
        found = find_sd_cards()
        if not found:
            sys.exit(
                "ERROR: No SD card with LOG.CSV found.\n"
                "  Insert the SD card, or use --port to pull over USB serial."
            )
        if len(found) > 1:
            print(f"WARNING: Multiple SD cards found — using {found[0]}", file=sys.stderr)
        src = os.path.join(found[0], LOG_NAME)

    dst = make_dst(out_dir, keep_name)
    print(f"Source  : {src}  ({os.path.getsize(src):,} bytes)")
    print(f"Dest    : {dst}")
    shutil.copy2(src, dst)
    print(f"Copied  : {os.path.getsize(dst):,} bytes")

    _check_and_summarize(dst, no_summary)


# ── Shared post-save steps ────────────────────────────────────────────────────
def _check_and_summarize(dst, no_summary):
    actual, missing, extra = check_header(dst)
    if not missing and not extra:
        print(f"Header  : OK ({len(actual)} columns)")
    else:
        if missing:
            print(f"WARNING: Missing columns  : {missing}", file=sys.stderr)
        if extra:
            print(f"WARNING: Unexpected columns: {extra}", file=sys.stderr)
    if not no_summary:
        summarize(dst)


# ── CLI ───────────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(
        description="Extract GIU LOG.CSV from onboard SD card.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    ap.add_argument("mount", nargs="?",
                    help="SD card mount point (SD-card mode only, auto-detected if omitted)")
    ap.add_argument("--port", metavar="PORT",
                    help="Serial port of Teensy running sd_dump.ino  (use 'auto' to detect)")
    ap.add_argument("-o", "--out-dir", default=".",
                    help="Output directory (default: current directory)")
    ap.add_argument("--no-summary", action="store_true",
                    help="Skip flight statistics printout")
    ap.add_argument("--keep-name", action="store_true",
                    help="Save as LOG.CSV instead of timestamped filename")
    ap.add_argument("--list", action="store_true",
                    help="List detected SD cards and Teensy ports, then exit")
    args = ap.parse_args()

    if args.list:
        sd = find_sd_cards()
        print("SD cards with LOG.CSV:")
        if sd:
            for p in sd:
                src = os.path.join(p, LOG_NAME)
                print(f"  {src}  ({os.path.getsize(src):,} B)")
        else:
            print("  (none found)")
        teensy = find_teensy_ports()
        print("Teensy USB ports:")
        if teensy:
            for p in teensy:
                print(f"  {p}")
        else:
            print("  (none found — is the Teensy connected and running the firmware?)")
        return

    if args.port:
        serial_extract(args.port, args.out_dir, args.keep_name, args.no_summary)
    else:
        sdcard_extract(args.mount, args.out_dir, args.keep_name, args.no_summary)


if __name__ == "__main__":
    main()
