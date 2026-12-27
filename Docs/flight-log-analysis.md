# Analysing PX4 flight logs on another PC

How to analyse the hover-attempt logs from 2026-12-27 (and future ones) on any Linux,
macOS or Windows machine. Findings from these logs: [`flight-test-2026-12-27.md`](flight-test-2026-12-27.md).

## 1. The log files

They are committed in this repo under `utility/flight_logs/logs/2026-12-27/`:

| File | SD-card name on the Pixhawk | Size | Duration | What it is |
|---|---|---|---|---|
| `log_22_20261227-120932.ulg` | `/fs/microsd/log/2026-12-27/12_08_39.ulg` | 2.07 MB | 53 s | Longest attempt: got light, skidded twice, disarmed |
| `log_23_20261227-120954.ulg` | `/fs/microsd/log/2026-12-27/12_09_42.ulg` | 0.57 MB | 12 s | Armed only; stick never passed takeoff, auto-disarm |
| `log_24_20261227-121024.ulg` | `/fs/microsd/log/2026-12-27/12_10_01.ulg` | 1.01 MB | 24 s | Last attempt: got light, skidded, aborted |

Naming: `log_<MAVLink id>_<UTC time the file was last written>.ulg`. The SD-card name is the
UTC time the log *started*, so it is earlier by the log's duration.

Two earlier logs from the same session are still only on the SD card: `12_06_55.ulg`
(MAVLink id 20) and `12_08_16.ulg` (id 21). Download them if you need the first arming tries.

## 2. Get the files on the other PC

Either clone the repo and switch to the branch:

```bash
git clone https://github.com/Roboticistprogrammer/NAP-MPFD.git
cd NAP-MPFD
git switch feature/uav-hover-findings      # or main, once it is merged
cd utility/flight_logs
```

Or, without git, download from GitHub: open the branch, go to
`utility/flight_logs/`, and download `flight_analyze.py`, `ulog_timeseries.py` and the three
`.ulg` files from `logs/2026-12-27/` (use the **Download raw file** button for each).

## 3. Install the tools

Python 3.8+:

```bash
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install pyulog numpy pymavlink
```

`pymavlink` is only needed for `logdl.py` (downloading logs from the drone).

## 4. Run the analysis

From `utility/flight_logs/`:

```bash
# Summary of each attempt: armed time, takeoff, motor balance (CG), thrust,
# attitude, vibration, battery, VIO fusion
python3 flight_analyze.py logs/2026-12-27/log_22_20261227-120932.ulg
python3 flight_analyze.py logs/2026-12-27/log_23_20261227-120954.ulg
python3 flight_analyze.py logs/2026-12-27/log_24_20261227-121024.ulg

# Or all three at once, saved to a text file
python3 flight_analyze.py logs/2026-12-27/*.ulg > analysis-2026-12-27.txt

# Second-by-second view of a takeoff attempt (0.5 s steps; pass a second number to change it)
python3 ulog_timeseries.py logs/2026-12-27/log_24_20261227-121024.ulg
python3 ulog_timeseries.py logs/2026-12-27/log_22_20261227-120932.ulg 1
```

On Windows, use `python` instead of `python3`. PowerShell and cmd don't expand `*.ulg`,
so list each file explicitly there.

## 5. How to read the output

### `flight_analyze.py`

| Line | What to look for |
|---|---|
| `AIRBORNE (land detector)` | When PX4 *thought* it was flying. Compare with the height line: if height barely changes, it was still on the floor. |
| `height (−z) while armed` | Real lift-off shows tens of centimetres. 1–6 cm is estimate noise. |
| `motor commands … front vs rear / left vs right` | The heavier side's motors work harder. More than ~3 % difference means the CG is off. Only trust it fully from a log where the drone actually hovered. |
| `CCW (1+2) vs CW (3+4)` | Big difference in a hover means yaw trouble: a twisted motor mount or a prop on the wrong motor. |
| `collective thrust setpoint` / `hover thrust estimate` | Hover thrust. Above ~0.7 the drone is underpowered or overweight. |
| `rate-controller integrators` | Steady torque the controller must hold in the air. A large constant pitch/roll value is another CG sign. |
| `roll/pitch` vs `setpoint` | Should follow closely (a few degrees). Big oscillations mean tuning or ground contact. |
| `vibration: accel metric` | Below ~3 m/s² is good; above ~3 check props, motor screws and the Pixhawk mount. |
| `battery while armed` | 4S sag should stay above ~14 V (3.5 V/cell) under load. |
| `cs_ev_* fused` / `EKF test ratios` | VIO fusion health: fused ~100 %, ratios below 1.0. |
| `log[…]` lines | PX4 warnings and errors (e.g. disarm reasons, failsafes). |

Motor numbering is PX4 quad X: **1 front-right (CCW), 2 rear-left (CCW), 3 front-left (CW),
4 rear-right (CW)**.

### `ulog_timeseries.py`

Read it row by row around the takeoff:

- `thr_stk` rising past ~+0.3 → takeoff trigger; `landed` changes from 1 to 0.
- `vz_sp` is the climb the stick asked for (negative = up). Values like −0.1 m/s are almost
  nothing; a real takeoff needs about −0.5 m/s or more.
- `thrust` should rise quickly to the hover value. A slow creep means the drone sat partly
  loaded on its legs.
- `z` turning clearly negative (by 0.2 m or more) is real lift-off.
- `x`/`y` changing and `pitch`/`roll` swinging while `z` stays put = skidding/tipping on
  the ground.

## 6. Other tools (optional)

- **PX4 Flight Review** — <https://logs.px4.io>: upload a `.ulg` and get full plots
  (attitude, motors, vibration FFT, estimator). Tick **private** when uploading if you don't
  want the log listed publicly.
- **PlotJuggler** (`sudo apt install ros-<distro>-plotjuggler-ros`, or the AppImage): open
  the `.ulg` directly and drag any topic onto a plot. Good for `actuator_motors`,
  `vehicle_local_position.z`, `vehicle_attitude`.
- **QGroundControl** → Analyze Tools → Log Download: download logs from the drone over USB.

## 7. Downloading new logs from the drone

Fastest is the Pixhawk's USB cable into the PC (a few seconds per log). The telemetry radio
works too but runs at ~1 KB/s (about 15 min per MB).

```bash
# Linux: the Pixhawk shows up as /dev/ttyACM0 (radio: /dev/ttyUSB0 at 57600)
# Windows: use the COM port from Device Manager, e.g. COM5
mkdir -p logs/new
python3 logdl.py /dev/ttyACM0 115200 logs/new 3     # last 3 logs
```

Notes:

- Close QGroundControl first; it holds the serial port.
- Right after the Pixhawk boots it may report "logs on vehicle: 0". Wait ~10 s and run again.
- With USB plugged in, PX4 refuses to arm. Unplug it before flying.
- Alternatively take the micro-SD card out of the Pixhawk and copy `log/<date>/*.ulg`.
