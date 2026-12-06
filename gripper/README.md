# ArmBot Gripper — Logging & Control

Bench-top data logging and manual-control toolchain for the CODLAI ArmBot
(Arduino-based, 5-DOF) mounted as BAP's UAV gripper, as a first step toward
the predictive-maintenance / fault-diagnosis pipeline (see [`../ml/README.md`](../ml/README.md)
for where this data eventually feeds).

It records the *commanded* servo angle at each axis (derived from the
control board's potentiometers, or sent by the host in playback), a derived
grip state and, with firmware v3, one **jaw force sensor per jaw** (FSR 402 /
RP-C7.6 film, raw ADC counts), timestamped and streamed over USB serial at
50 Hz. It does not assume closed-loop position feedback, since the stock 9 g
servos on this kit are standard RC servos without a feedback line.

---

## Repository Structure

```
gripper/
├── armbot_protocol.py         # Shared telemetry parser + FSR calibration fit (logger, GUI, tests)
├── firmware/
│   ├── armbot_logger.ino          # Arduino sketch v3 (upload via Arduino IDE / arduino-cli)
│   └── tools/
│       └── identify_axes/
│           └── identify_axes.ino # One-time hardware test, see §1 (already run)
├── logger/
│   └── log_session.py        # Host-side logger: trials, teach/replay, FSR calibration (pyserial)
├── gui/
│   └── app.py                # Local web GUI: angle jogging + live jaw-sensor bars (Flask + pyserial)
├── tools/
│   └── fake_armbot.py        # Virtual ArmBot on a pty: try everything without hardware
├── tests/
│   └── test_recording.py     # pytest: parser, trial files, calibration, end-to-end with the fake board
├── data/                      # Logged trial CSVs + trials_index.csv
├── programs/                   # Taught/replayable motion programs
├── calibration/                # fsr_calibration.csv (created by logger option 4)
└── README.md
```

---

## 1. Hardware Assumptions — Verify Before Use

`POT_PINS` / `SERVO_PINS` / button pins in `firmware/armbot_logger.ino` are
confirmed against this specific JSumo ArmBot Control Board (see
`Armbot_control_board.jpeg`) — no need to re-derive those. Axis identity is
also confirmed, via `firmware/tools/identify_axes.ino`:

| Slot | `AXIS_NAMES` | Notes |
|---|---|---|
| 1 | `base` | |
| 2 | `shoulder` | |
| 3 | `elbow` | |
| 4 | `gripper` | `GRIPPER_AXIS = 3` |
| 5 | `unused` | Wired on the board, no servo physically attached on this arm — streams a value with no physical meaning |

**Gripper kinematics** — also confirmed by hand-jogging: this gripper is
*not* a simple one-directional jaw servo. It's **open at both travel
extremes** (~0° and ~180°) and **fully closed at the midpoint** (~96°),
consistent with a linkage-driven mechanism. `grip_state` in the firmware
is derived from distance-from-center (`GRIPPER_CLOSE_CENTER_DEG = 96`),
not a low/high split. `GRIPPER_CLOSE_TOL_DEG` / `GRIPPER_OPEN_MARGIN_DEG`
are reasonable starting estimates — refine them if `grip_state` doesn't
track a real grasp cleanly once you're running trials.

**Tier 1 vs. Tier 2:** the angles logged here are *commanded* angles, not
measured joint positions — the Nano only knows what angle it told the
servo to reach, not what angle the joint actually achieved. The jaw force
sensors (firmware v3) are the first measured (Tier 2) signal. More sensors
(e.g. an ACS712 servo-current sensor) are added the same way: read them in
the firmware and append a column name to the `# columns:` header line; the
host tools pick new columns up from that header without code changes
(`fsr_*` columns are treated as jaw sensors, any other column is kept as is).

### Jaw force sensors (firmware v3)

One sensor per jaw pad, each in a voltage divider into a free analog pin:

```
5 V ── FSR / RP film ──┬── A0 (left jaw)  /  A5 (right jaw)
                       │
                     10 kΩ   (4.7–22 kΩ; pick so the 2–10 N grip lands mid-range)
                       │
                      GND
```

- Glue a small rubber puck over the sensor's active area so the object's
  line contact presses on it evenly; route the tail away from the jaw pivot.
- **Verify on the board** that A0 and A5 are broken out on the JSumo control
  board (A4/A5 are also the I2C pins; A4 is a pot here, A5 is free). Change
  `FSR_PINS` in the firmware if you use other pins, or set `NUM_FSR = 0` to
  run without sensors.
- Readings are raw counts 0–1023 (higher = more force, nonlinear). Calibrate
  each sensor with known weights (logger option 4, §5a) before trusting
  newtons; slip detection only needs the relative drop and works uncalibrated.

---

## 2. Setup

### Arduino firmware

1. Open `firmware/armbot_logger.ino` in the Arduino IDE (or use
   `arduino-cli compile -b arduino:avr:nano firmware/armbot_logger` after
   copying the sketch into a folder of the same name, then `arduino-cli upload -p /dev/ttyUSB0 ...`).
2. Select the correct board (Arduino Nano) and port.
3. Verify pin/threshold constants as described above (`FSR_PINS`, `NUM_FSR`).
4. Upload via USB.
5. Optional sanity check: open the Serial Monitor at 115200 baud — you
   should see two `#`-prefixed header lines (`firmware v3.0` and the
   `# columns:` list ending in `fsr_l_raw,fsr_r_raw`), followed by
   continuous CSV lines updating as you turn the potentiometers or press
   the jaw sensors. Typing `H` + Enter reprints the header.

### Python environment

One shared venv for everything under `gripper/` (the logger and the GUI
have near-identical, lightweight dependencies and are never run at the
same time — see `requirements.txt`). `ml/` has its own separate venv +
`requirements.txt`, since its dependencies are a different, heavier
stack unrelated to serial/Flask.

```bash
python -m venv venv
source venv/bin/activate      # Windows: venv\Scripts\activate
pip install -r requirements.txt
python3 logger/log_session.py --port /dev/ttyUSB0 --out data --programs programs
```

### Try it without hardware

`tools/fake_armbot.py` creates a virtual serial port that speaks the v3
protocol at 50 Hz and runs a scripted grasp (close, jaw force rises, lift,
every third cycle the object slips and the force falls):

```bash
python3 tools/fake_armbot.py --link /tmp/armbot      # add --v2 to mimic the old firmware
python3 logger/log_session.py --port /tmp/armbot     # or: python3 gui/app.py --port /tmp/armbot
```

### Tests

```bash
pip install pytest
python3 -m pytest tests -q        # parser, trial files, calibration fit, end-to-end with the fake board
```

---

## 3. Web GUI — Manual Angle Jogging

A local web app for jogging each axis by hand from a browser — useful for
positioning the arm, sanity-checking a range of motion, or driving the
gripper without needing to physically turn the board's potentiometers.
Talks to the *same* `armbot_logger.ino` firmware and protocol as the
logger above (no firmware changes needed), so don't run the GUI and
`log_session.py` against the same serial port at the same time.

```bash
source venv/bin/activate      # the same venv from §2 — nothing extra to install
python3 gui/app.py --port /dev/ttyUSB0
```

Then, from your laptop's browser (SSH'd into the RPi5, so no X11
forwarding needed): `http://<rpi-ip>:5000`.

The page mirrors the control board: one slider per axis (base, shoulder,
elbow, gripper; the unused 5th slot is shown disabled, matching §1), live
grip-state/mode readouts, Record/Start button indicators, the firmware
version, and one live bar per jaw force sensor (raw counts, firmware v3). Sliders
start out **disabled and mirroring the live potentiometer positions** —
click **Enable Playback Control** to take over (this seeds the sliders
from whatever the arm's current pose is, so control never jumps the arm),
and **Release to Manual** to hand it back to the pots. Physically pressing
**Record** on the board aborts playback immediately either way (same
firmware-level kill switch used by Replay, §4).

---

## 4. Usage

With the Arduino connected and the firmware uploaded:

```bash
python logger/log_session.py --port /dev/ttyUSB0 --out data --programs programs
```

(Use the appropriate `COMx` port on Windows.)

On start, you'll get a menu:

```
1) Manual trial (Enter to start/stop)
2) Teach a new procedure (Start/Record buttons)
3) Replay a saved procedure
4) Calibrate a jaw force sensor
5) Quit
```

On connect the logger asks the firmware for its header and prints the
firmware version and the jaw-sensor columns it found (firmware v2 still
works, without sensor columns).

**1) Manual trial** — pick the object, scenario and condition, enter the
object's **weighed mass (g)** and the **grasp offset from the object's
centre (mm)**, press Enter to start capturing, jog the arm by hand, press
Enter again to stop. Then enter the **outcome** (`held`, `dropped`,
`missed`, `aborted`) and optional notes. At every prompt, Enter reuses the
previous trial's value, so a run of identical trials is mostly Enter.

**2) Teach / 3) Replay** — see §5 below. Replay asks the same questions.

**4) Calibrate a jaw force sensor** — see §5a.

Trial output files are named automatically, numbered after the highest
existing trial number (an existing file is never overwritten):

```
{condition_label}_{scenario_id}_{object_id}_trial{NN}.csv
```

e.g. `normal_SC-02_OBJ-C_trial07.csv`. Each saved trial also appends one row
to `data/trials_index.csv` (§6) and prints its sample count and rate; it
warns if samples went missing (device-time gaps) or lines were malformed.

---

## 5. Teach & Replay

For a repeatable scenario (e.g. grip a paper cup, move it a bit, return it
to its starting position), teach the motion once and replay it against
each object rather than re-jogging it by hand every trial:

1. **Teach** (menu option 2): position the arm at the motion's starting
   pose, press the board's **Start** button (`D13`/`A1` — see
   `Armbot_control_board.jpeg`) — this marks the start pose and begins
   sampling. Perform the maneuver by hand via the pots. Press **Record**
   to stop; you'll be prompted for a program name and it's saved to
   `programs/<name>.csv` (a sequence of relative timestamps + joint
   angles, not a trial CSV).
2. **Replay** (menu option 3): pick a saved program, then the usual
   object/scenario/condition prompts. The firmware switches into playback
   mode and drives the servos through the recorded angles itself — the
   pots are ignored for the duration. The run is logged as a normal trial
   CSV, so you get one dataset row set per replay, per object.
3. **Safety**: pressing **Record** on the board at any point during replay
   immediately aborts playback and returns the arm to manual (pot) control
   — a physical kill switch if the arm is about to do something unwanted.
   The partial run up to that point is still saved, with outcome
   defaulting to `aborted`.

## 5a. Jaw force sensor calibration

Menu option 4. Pick the sensor (`fsr_l_raw` or `fsr_r_raw`), then for each
known weight: rest it on the sensor through the rubber puck, press Enter,
and the logger averages the raw reading for a few seconds. Start with 0 g
(unloaded), then e.g. 50, 100, 200, 500, 1000 g; an empty weight ends the
sensor. Points are appended to `calibration/fsr_calibration.csv`, and a
power-law fit `force_N = a · raw^b` is printed after each point.
`armbot_protocol.FsrCalibration(path).fit("fsr_l_raw").force_n(raw)`
converts logged counts to newtons later.

---

## 6. CSV Schema

Each row is one timestamped sample across all five axes (wide format —
convenient for direct use as a multivariate time-series input later,
without needing to pivot a long-format log):

| Column | Description |
|---|---|
| `host_timestamp` | Host wall-clock time (ISO 8601, ms resolution) at receipt |
| `host_t_unix` | The same time as Unix seconds — use it to align with PX4 ULogs / ROS bags recorded on the same RPi5 |
| `device_t_us` | Arduino `micros()` value at the time of sampling (monotonic, wraps ~every 71 min; the logger's gap check handles the wrap) |
| `trial_id` | `T` + the trial number in the file name, unique per trial |
| `object_id` | See object reference table below |
| `scenario_id` | See scenario reference table below |
| `condition_label` | `normal` by default; fault-condition sessions get a `fault_*` label |
| `object_mass_g` | Weighed mass of the object (g), entered per trial |
| `grasp_offset_mm` | Grasp position from the object's centre along its axis (mm), entered per trial |
| `base_deg`, `shoulder_deg`, `elbow_deg`, `gripper_deg`, `unused_deg` | Commanded angle per axis (degrees). `unused_deg` has no physical meaning — see §1 |
| `grip_state` | `open` / `closing` / `closed` / `opening` / `holding`, derived from the gripper axis |
| `mode`, `record_btn`, `start_btn` | Firmware mode (`M` manual / `P` playback) and board button states (1 = pressed) |
| `fsr_l_raw`, `fsr_r_raw` | Jaw force sensors, raw ADC counts 0–1023 (firmware v3; absent with v2) |
| `outcome` | `held` / `dropped` / `missed` / `aborted`, entered after the trial (same on every row) |
| `notes` | Free text entered after the trial, on the first row only |

**Older files.** The four trials in `data/` from 2026-08-04 predate this
schema: their axis columns are named `axis1_deg` … `axis5_deg` (same order
as base … unused) and they have no `host_t_unix`, mass, offset, mode/button,
sensor or outcome columns.

**`data/trials_index.csv`** — one row per saved trial: file, trial_id, start
time, duration, sample count, rate, dropped samples, skipped lines, the
labels above, peak `fsr_l_raw` / `fsr_r_raw`, firmware version, workflow
(`manual` / `replay`), replayed program and notes. Use it to check a session
at a glance and as the trial table for the ML pipeline.

`programs/<name>.csv` (from Teach, §5) uses a different, simpler schema:
`t_ms` (time relative to the taught start pose) + the same axis columns +
`grip_state` — it's a motion template, not a labeled dataset trial.

---

## 7. Object Reference

| ID | Object | Approx. weight | Property tested |
|---|---|---|---|
| OBJ-A | Small rigid cube | ~20–30 g | Low-load rigid baseline |
| OBJ-B | Medium rigid cylinder | ~80–100 g | Mid-load rigid |
| OBJ-C | Near-limit rigid block | ~180–200 g | Upper-load boundary (near the 200 g rated max) |
| OBJ-D | Compliant object (foam/sponge) | ~30–50 g | Deformable grasp |
| OBJ-E | Smooth/slippery item (plastic bottle) | ~50–80 g | Low-friction surface, slip risk |
| OBJ-F | Fragile/light item (paper cup) | ~5–10 g | Over-grip sensitivity |
| CYL-100 / CYL-125 / CYL-150 | Printed 50 × 120 mm cylinder, centred ballast | 100 / 125 / 150 g | Grasp-outcome test matched to the simulator (CYL-150 = sim cylinder); grasp at 0, 15, 30 mm offset |
| E-EMPTY | Nothing in the gripper | 0 g | Control: sensor baseline, false-alarm check |

## 8. Scenario Reference

Same IDs and definitions as the simulation repo (`Scenarios.md` and
`px4_gripper_missions/config/scenarios/sc01–sc05.yaml`), so hardware and
simulated trials share one scenario list.

| ID | Scenario | Description |
|---|---|---|
| SC-01 | Static grasp-and-hold | Arm stationary, close on object, hold N seconds, release |
| SC-02 | Full grasp-lift-hold-release cycle | Approach → grasp → lift → hold → lower → release |
| SC-03 | Repeated-cycle endurance | Same object, N consecutive grasp cycles — useful later for degradation-trend data |
| SC-04 | Variable approach orientation | Object rotated/offset between trials, same grasp target |
| SC-05 | Graduated payload sweep | Same grasp motion across OBJ-A → OBJ-C in ascending weight order, single session |

> **Note:** this table used to list SC-01 as "Repeated-cycle endurance"
> (now SC-03). The `normal_SC-01_*` trials in `data/` (recorded
> 2026-08-04) were labelled under that older definition.


All scenarios above are intended as **normal-condition** baselines for
this first data-collection pass. Fault-condition variants (mechanical /
electrical / software / environmental, per the thesis fault taxonomy)
are layered on as a second labeling pass using the same objects and
scenarios, distinguished by `condition_label`.

---

## 9. Known Limitations & Next Steps

- **No closed-loop joint feedback**: `*_deg` columns are commanded, not
  measured, positions (the jaw force sensors are the only measured signal). A failed grasp despite a "correct" command is
  itself a candidate fault signature, not a logging error.
- **Manual (Teach) trials still depend on the operator**: replayed trials
  reproduce the taught motion exactly, but the original teach demo's
  timing/repeatability is only as good as how it was performed; note
  significant deviations in the `notes` column.
- **USB-tethered**: appropriate for bench-top data collection. Once
  testing moves to an untethered/in-flight context, this logger's
  serial-reading logic can be re-wrapped as a ROS 2 (`rclpy`) node with
  minimal changes, or the firmware extended to log to an onboard SD card.
- **Trial-based file naming** (one CSV per trial) is deliberate — it
  supports trial-based dataset splitting later, avoiding the temporal
  leakage that random point-wise splitting would introduce.
