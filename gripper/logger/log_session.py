#!/usr/bin/env python3
"""
log_session.py — Host-side data logger for the ArmBot Gripper Data Logger.

Reads the telemetry stream of firmware/armbot_logger.ino over USB serial and offers:

  1. Manual trial   — Enter to start/stop capture while jogging by hand.
  2. Teach          — START button marks the start pose, RECORD ends; the motion is
                      saved as a reusable program (programs/<name>.csv).
  3. Replay         — drive the arm through a saved program and log the run as a trial,
                      so the same motion is repeated against each object.
  4. FSR calibration — rest known weights on each jaw sensor and record the raw reading
                      (calibration/fsr_calibration.csv); prints a raw->newton fit.

Every trial is written to {condition}_{scenario}_{object}_trial{NN}.csv and summarised in
one row of trials_index.csv (same folder): labels, sample count, rate, dropped samples,
skipped lines and peak jaw-sensor readings. After each trial you are asked for the outcome
(held / dropped / missed / aborted); press Enter at any prompt to reuse the last value.

The column list comes from the firmware's "# columns:" header (see ../armbot_protocol.py),
so firmware v2 (no jaw sensors) and v3 (fsr_l_raw, fsr_r_raw) both work.

Usage:
    python3 logger/log_session.py --port /dev/ttyUSB0      # Linux (RPi5)
    python3 logger/log_session.py --port COM5              # Windows
    python3 tools/fake_armbot.py                           # no hardware: prints a port to use

Requires: pyserial   (pip install -r requirements.txt)
"""

import argparse
import csv
import datetime as dt
import re
import sys
import threading
import time
from pathlib import Path

import serial

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from armbot_protocol import (AXIS_COLUMNS, G, FsrCalibration, TelemetryParser,  # noqa: E402
                             append_calibration_point, request_header)

# Reference IDs — see README.md for full object/scenario descriptions.
OBJECT_IDS = ["OBJ-A", "OBJ-B", "OBJ-C", "OBJ-D", "OBJ-E", "OBJ-F",
              "CYL-100", "CYL-125", "CYL-150", "E-EMPTY"]
SCENARIO_IDS = ["SC-01", "SC-02", "SC-03", "SC-04", "SC-05"]
OUTCOMES = ["held", "dropped", "missed", "aborted"]
DEFAULT_CONDITION = "normal"
SAMPLE_PERIOD_US = 20_000            # firmware samples at 50 Hz
GAP_FACTOR = 2.5                     # a device-time step above 2.5 periods counts as dropped samples

INDEX_NAME = "trials_index.csv"
INDEX_HEADER = ["file", "trial_id", "start_host_timestamp", "start_host_t_unix", "duration_s", "n_samples",
                "rate_hz", "dropped_samples", "skipped_lines", "object_id", "scenario_id", "condition_label",
                "object_mass_g", "grasp_offset_mm", "outcome", "fsr_l_peak_raw", "fsr_r_peak_raw",
                "firmware", "workflow", "program", "notes"]
TRIAL_NAME_RE = re.compile(r"_trial(\d+)\.csv$")


# ------------------------------------------------------------------ prompts

def prompt_choice(label, options, default=None):
    print(f"\n{label}:")
    for i, opt in enumerate(options, 1):
        print(f"  {i}) {opt}")
    hint = f" [Enter = {default}]" if default else ""
    while True:
        raw = input(f"Select {label} [1-{len(options)}] or type a custom value{hint}: ").strip()
        if not raw and default:
            return default
        if raw.isdigit() and 1 <= int(raw) <= len(options):
            return options[int(raw) - 1]
        if raw:
            return raw
        print("Please enter a value.")


def prompt_number(label, default=None, allow_blank=True):
    hint = f" [Enter = {default}]" if default not in (None, "") else (" [Enter = blank]" if allow_blank else "")
    while True:
        raw = input(f"{label}{hint}: ").strip()
        if not raw:
            if default not in (None, ""):
                return default
            if allow_blank:
                return ""
            continue
        try:
            float(raw)
            return raw
        except ValueError:
            print("Please enter a number.")


def prompt_trial_meta(last):
    """Object / scenario / condition / mass / offset, defaulting to the previous trial's values."""
    m = {}
    m["object_id"] = prompt_choice("Object", OBJECT_IDS, last.get("object_id"))
    m["scenario_id"] = prompt_choice("Scenario", SCENARIO_IDS, last.get("scenario_id"))
    m["condition_label"] = input(
        f"Condition label [Enter = {last.get('condition_label', DEFAULT_CONDITION)}]: "
    ).strip() or last.get("condition_label", DEFAULT_CONDITION)
    same_object = m["object_id"] == last.get("object_id")
    m["object_mass_g"] = prompt_number("Object mass, weighed (g)", last.get("object_mass_g") if same_object else None)
    m["grasp_offset_mm"] = prompt_number("Grasp offset from object centre (mm)", last.get("grasp_offset_mm"))
    return m


def prompt_outcome(last_outcome=None):
    out = prompt_choice("Outcome", OUTCOMES, last_outcome)
    notes = input("Notes (e.g. 'slipped at ~2.1 s') [Enter = none]: ").strip()
    return out, notes


# ------------------------------------------------------------------ trial files

def next_trial_num(out_dir: Path) -> int:
    """1 + the highest trial number among existing trial files (never reuses a number)."""
    nums = [int(m.group(1)) for p in out_dir.glob("*.csv") if (m := TRIAL_NAME_RE.search(p.name))]
    return max(nums, default=0) + 1


def trial_filename(trial_num, meta):
    return f"{meta['condition_label']}_{meta['scenario_id']}_{meta['object_id']}_trial{trial_num:02d}.csv"


def trial_header(fsr_cols):
    return (["host_timestamp", "host_t_unix", "device_t_us", "trial_id", "object_id", "scenario_id",
             "condition_label", "object_mass_g", "grasp_offset_mm"] + AXIS_COLUMNS
            + ["grip_state", "mode", "record_btn", "start_btn"] + list(fsr_cols) + ["outcome", "notes"])


class Capture:
    """Samples of one trial with host receive times."""

    def __init__(self, parser: TelemetryParser):
        self.fsr_cols = parser.fsr_columns
        self.samples = []          # (host_t_unix, Sample)
        self.bad_at_start = parser.n_bad
        self.parser = parser

    def add(self, sample):
        self.samples.append((time.time(), sample))

    @property
    def skipped_lines(self):
        return self.parser.n_bad - self.bad_at_start

    def stats(self):
        n = len(self.samples)
        if n < 2:
            return dict(n_samples=n, duration_s=0.0, rate_hz=0.0, dropped_samples=0)
        dts = [(b.device_t_us - a.device_t_us) % 2**32          # micros() wraps every ~71 min
               for (_, a), (_, b) in zip(self.samples, self.samples[1:])]
        dur = sum(dts) / 1e6
        dropped = sum(max(0, round(d / SAMPLE_PERIOD_US) - 1) for d in dts if d > GAP_FACTOR * SAMPLE_PERIOD_US)
        return dict(n_samples=n, duration_s=round(dur, 3), rate_hz=round((n - 1) / dur, 2) if dur else 0.0,
                    dropped_samples=dropped)

    def fsr_peak(self, col):
        vals = [s.fsr[col] for _, s in self.samples if col in s.fsr]
        return max(vals) if vals else ""


def write_trial(out_dir: Path, cap: Capture, meta: dict, outcome: str, notes: str, workflow: str,
                program: str = "") -> Path:
    num = next_trial_num(out_dir)
    out_path = out_dir / trial_filename(num, meta)
    while out_path.exists():                       # belt and braces: never overwrite
        num += 1
        out_path = out_dir / trial_filename(num, meta)
    trial_id = f"T{num:04d}"
    with open(out_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(trial_header(cap.fsr_cols))
        for i, (ht, s) in enumerate(cap.samples):
            w.writerow([dt.datetime.fromtimestamp(ht).isoformat(timespec="milliseconds"), f"{ht:.3f}",
                        s.device_t_us, trial_id, meta["object_id"], meta["scenario_id"], meta["condition_label"],
                        meta["object_mass_g"], meta["grasp_offset_mm"]] + s.axis_vals
                       + [s.grip_state, s.mode, int(s.record_btn), int(s.start_btn)]
                       + [s.fsr.get(c, "") for c in cap.fsr_cols] + [outcome, notes if i == 0 else ""])
    st = cap.stats()
    start = cap.samples[0][0] if cap.samples else time.time()
    append_index(out_dir, {
        "file": out_path.name, "trial_id": trial_id,
        "start_host_timestamp": dt.datetime.fromtimestamp(start).isoformat(timespec="milliseconds"),
        "start_host_t_unix": f"{start:.3f}", **st, "skipped_lines": cap.skipped_lines,
        **{k: meta[k] for k in ("object_id", "scenario_id", "condition_label", "object_mass_g", "grasp_offset_mm")},
        "outcome": outcome, "fsr_l_peak_raw": cap.fsr_peak("fsr_l_raw"), "fsr_r_peak_raw": cap.fsr_peak("fsr_r_raw"),
        "firmware": cap.parser.firmware_version, "workflow": workflow, "program": program, "notes": notes})
    print(f"Saved {st['n_samples']} samples ({st['duration_s']} s, {st['rate_hz']} Hz) -> {out_path}")
    if st["dropped_samples"] or cap.skipped_lines:
        print(f"  WARNING: {st['dropped_samples']} samples missing (device-time gaps) and "
              f"{cap.skipped_lines} malformed lines skipped. Check the USB cable / host load.")
    return out_path


def append_index(out_dir: Path, row: dict):
    path = out_dir / INDEX_NAME
    new = not path.is_file()
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=INDEX_HEADER)
        if new:
            w.writeheader()
        w.writerow({k: row.get(k, "") for k in INDEX_HEADER})


# ------------------------------------------------------------------ serial

def read_sample(ser, parser):
    try:
        raw = ser.readline()
    except serial.SerialException as exc:
        print(f"Serial read error: {exc}", file=sys.stderr)
        return None
    if not raw:
        return None
    return parser.feed(raw.decode("utf-8", errors="replace"))


# ------------------------------------------------------------------ workflows

def run_manual_trial(ser, parser, out_dir, last):
    meta = prompt_trial_meta(last)
    input("Press ENTER to START capturing this trial...")
    print("Capturing... move the arm through the scenario now. Press ENTER again to STOP.")
    ser.reset_input_buffer()
    cap = Capture(parser)
    stop = threading.Event()
    threading.Thread(target=lambda: (input(), stop.set()), daemon=True).start()
    while not stop.is_set():
        s = read_sample(ser, parser)
        if s is not None:
            cap.add(s)
    outcome, notes = prompt_outcome(last.get("outcome"))
    write_trial(out_dir, cap, meta, outcome, notes, "manual")
    last.update(meta, outcome=outcome)


def run_teach(ser, parser, programs_dir):
    print("\nTeach a new procedure.")
    print("Position the arm at the desired START pose, then press the START button on the board.")
    ser.reset_input_buffer()
    prev_start, first = False, None
    while first is None:
        s = read_sample(ser, parser)
        if s is None:
            continue
        if s.start_btn and not prev_start:
            first = s
        prev_start = s.start_btn
    print("Recording... perform the maneuver now. Press RECORD on the board to finish.")
    traj, prev_rec = [first], first.record_btn
    while True:
        s = read_sample(ser, parser)
        if s is None:
            continue
        traj.append(s)
        if s.record_btn and not prev_rec:
            break
        prev_rec = s.record_btn
    name = input("Program name [Enter = program]: ").strip() or "program"
    programs_dir.mkdir(parents=True, exist_ok=True)
    out_path = programs_dir / f"{name}.csv"
    t0 = first.device_t_us
    with open(out_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_ms"] + AXIS_COLUMNS + ["grip_state"])
        for s in traj:
            w.writerow([f"{((s.device_t_us - t0) % 2**32) / 1000.0:.1f}"] + s.axis_vals + [s.grip_state])
    print(f"Saved {len(traj)} samples -> {out_path}")


def load_program(path):
    with open(path, newline="") as f:
        reader = csv.reader(f)
        next(reader)
        return list(reader)


def run_replay(ser, parser, programs_dir, out_dir, last):
    programs = sorted(programs_dir.glob("*.csv"))
    if not programs:
        print(f"No saved programs in {programs_dir}. Teach one first (menu option 2).")
        return
    name = prompt_choice("Program to replay", [p.name for p in programs], last.get("program"))
    path = programs_dir / name
    if not path.is_file():
        print(f"No such program: {path}")
        return
    traj = load_program(path)
    if not traj:
        print("Selected program is empty, nothing to replay.")
        return
    meta = prompt_trial_meta(last)
    input("Position the object, then press ENTER to start the replay...")
    ser.reset_input_buffer()
    ser.write(b"P\n")
    cap = Capture(parser)
    aborted = False
    start = time.monotonic()

    def drain():
        nonlocal aborted
        while ser.in_waiting:
            s = read_sample(ser, parser)
            if s is None:
                continue
            cap.add(s)
            if s.mode != "P" and len(cap.samples) > 5:     # the first lines may predate the "P"
                aborted = True
                return

    for row in traj:
        target = start + float(row[0]) / 1000.0
        while time.monotonic() < target:
            drain()
            if aborted:
                break
            time.sleep(min(0.005, max(0.0, target - time.monotonic())))
        if aborted:
            break
        ser.write((",".join(row[1:1 + len(AXIS_COLUMNS)]) + "\n").encode())
    if aborted:
        print("Playback aborted (RECORD pressed on the board). Saving the partial trial.")
    else:
        end = time.monotonic() + 0.3                    # telemetry still in flight
        while time.monotonic() < end:
            drain()
        ser.write(b"M\n")
        print("Replay complete, arm handed back to manual control.")
    outcome, notes = prompt_outcome("aborted" if aborted else last.get("outcome"))
    write_trial(out_dir, cap, meta, outcome, notes, "replay", program=name)
    last.update(meta, outcome=outcome, program=name)


def run_calibration(ser, parser, calib_path):
    cols = parser.fsr_columns
    if not cols:
        print("This firmware streams no jaw-sensor columns (needs firmware v3 with NUM_FSR > 0).")
        return
    sensor = prompt_choice("Sensor to calibrate", cols)
    secs = float(prompt_number("Seconds to average per weight", "3", allow_blank=False))
    print("Rest each weight on the sensor through a small rubber puck. Enter 0 for the unloaded reading; "
          "an empty weight ends this sensor.")
    while True:
        w = prompt_number(f"\nWeight on {sensor} (g)")
        if w == "":
            break
        input("Place the weight, let it settle, press ENTER to measure...")
        ser.reset_input_buffer()
        vals, end = [], time.monotonic() + secs
        while time.monotonic() < end:
            s = read_sample(ser, parser)
            if s is not None and sensor in s.fsr:
                vals.append(s.fsr[sensor])
        if not vals:
            print("No samples received; check the connection.")
            continue
        mean = sum(vals) / len(vals)
        sd = (sum((v - mean) ** 2 for v in vals) / max(1, len(vals) - 1)) ** 0.5
        force = float(w) / 1000.0 * G
        append_calibration_point(calib_path, {
            "host_timestamp": dt.datetime.now().isoformat(timespec="milliseconds"), "sensor": sensor,
            "weight_g": w, "force_n": f"{force:.4f}", "raw_mean": f"{mean:.2f}", "raw_sd": f"{sd:.2f}",
            "n_samples": len(vals), "notes": ""})
        print(f"  {w} g = {force:.3f} N -> raw {mean:.1f} +- {sd:.1f} (n {len(vals)})")
        fit = FsrCalibration(calib_path).fit(sensor)
        if fit:
            print(f"  fit so far: force_N = {fit.a:.4g} * raw^{fit.b:.3f}  (points {fit.n_points}, R2 {fit.r2:.3f})")
    print(f"Calibration points in {calib_path}")


def main():
    ap = argparse.ArgumentParser(description="ArmBot gripper data logger")
    ap.add_argument("--port", required=True, help="Serial port, e.g. /dev/ttyUSB0 or COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="data", help="Output directory for trial CSVs and trials_index.csv")
    ap.add_argument("--programs", default="programs", help="Directory for taught programs")
    ap.add_argument("--calibration", default="calibration/fsr_calibration.csv", help="FSR calibration file")
    a = ap.parse_args()

    out_dir, programs_dir, calib = Path(a.out), Path(a.programs), Path(a.calibration)
    out_dir.mkdir(parents=True, exist_ok=True)
    programs_dir.mkdir(parents=True, exist_ok=True)
    try:
        ser = serial.Serial(a.port, a.baud, timeout=1)
    except serial.SerialException as exc:
        print(f"Could not open serial port {a.port}: {exc}", file=sys.stderr)
        sys.exit(1)

    parser = TelemetryParser()
    print(f"Connected to {a.port} @ {a.baud} baud. Waiting for the firmware header...")
    if request_header(ser, parser):
        print(f"Firmware {parser.firmware_version}; jaw sensors: {', '.join(parser.fsr_columns) or 'none'}")
    else:
        print("No header received: assuming firmware v2 columns (no jaw sensors).")
    print(f"Trials -> {out_dir.resolve()}, programs -> {programs_dir.resolve()}")

    last = {}
    try:
        while True:
            print("\n1) Manual trial (Enter to start/stop)")
            print("2) Teach a new procedure (Start/Record buttons)")
            print("3) Replay a saved procedure")
            print("4) Calibrate a jaw force sensor")
            print("5) Quit")
            choice = input("Choose [1-5]: ").strip()
            if choice == "1":
                run_manual_trial(ser, parser, out_dir, last)
            elif choice == "2":
                run_teach(ser, parser, programs_dir)
            elif choice == "3":
                run_replay(ser, parser, programs_dir, out_dir, last)
            elif choice == "4":
                run_calibration(ser, parser, calib)
            elif choice in ("5", "q", "Q"):
                break
            else:
                print("Please enter 1-5.")
    except (KeyboardInterrupt, EOFError):
        print("\nInterrupted by user.")
    finally:
        ser.close()
        print("Serial port closed.")


if __name__ == "__main__":
    main()
