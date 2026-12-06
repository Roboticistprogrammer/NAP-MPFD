"""armbot_protocol.py — shared serial-protocol helpers for the ArmBot gripper tools.

Used by logger/log_session.py, gui/app.py and tools/fake_armbot.py so the three never
disagree about the telemetry format again.

Telemetry format
----------------
The firmware prints '#'-prefixed header lines on boot and whenever the host sends "H\\n":

    # ArmBot Gripper Logger firmware v3.0
    # columns: device_t_us,base_deg,shoulder_deg,elbow_deg,gripper_deg,unused_deg,grip_state,mode,record_btn,start_btn,fsr_l_raw,fsr_r_raw

followed by one CSV line per sample (50 Hz). The host takes the column list from the
"# columns:" line, so new columns (e.g. more sensors) never make the parser drop lines.
Firmware v2 has the same header but no fsr_* columns and no "H" command; if no header
has been seen, the v2 column list is assumed.

Jaw force sensors (FSR / RP film) are reported as raw 10-bit ADC counts (0..1023) of a
voltage divider; convert to newtons with a calibration (see FsrCalibration).
"""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional

AXIS_NAMES = ["base", "shoulder", "elbow", "gripper", "unused"]
AXIS_COLUMNS = [f"{a}_deg" for a in AXIS_NAMES]
GRIPPER_AXIS = 3
V2_COLUMNS = ["device_t_us"] + AXIS_COLUMNS + ["grip_state", "mode", "record_btn", "start_btn"]
COLUMNS_PREFIX = "# columns:"
VERSION_PREFIX = "# ArmBot Gripper Logger firmware"


@dataclass
class Sample:
    device_t_us: int
    angles: List[int]
    grip_state: str
    mode: str
    record_btn: bool
    start_btn: bool
    fsr: Dict[str, int] = field(default_factory=dict)   # e.g. {"fsr_l_raw": 412, "fsr_r_raw": 398}
    extra: Dict[str, str] = field(default_factory=dict)  # any other column a newer firmware adds

    @property
    def axis_vals(self) -> List[str]:
        return [str(a) for a in self.angles]


class TelemetryParser:
    """Stateful line parser: learns the column list from the firmware's header lines."""

    def __init__(self):
        self.columns: List[str] = list(V2_COLUMNS)
        self.header_seen = False
        self.firmware_version = "unknown (no header seen, assuming v2)"
        self.n_ok = 0
        self.n_bad = 0

    @property
    def fsr_columns(self) -> List[str]:
        return [c for c in self.columns if c.startswith("fsr_")]

    def reset_counts(self):
        self.n_ok = self.n_bad = 0

    def feed(self, line: str) -> Optional[Sample]:
        """Parse one line. Header/comment lines update state and return None; malformed
        lines return None and are counted in n_bad."""
        line = line.strip()
        if not line:
            return None
        if line.startswith("#"):
            if line.startswith(COLUMNS_PREFIX):
                cols = [c.strip() for c in line[len(COLUMNS_PREFIX):].split(",") if c.strip()]
                missing = [c for c in V2_COLUMNS if c not in cols]
                if not missing:
                    self.columns = cols
                    self.header_seen = True
            elif line.startswith(VERSION_PREFIX):
                self.firmware_version = line[len(VERSION_PREFIX):].strip()   # e.g. "v3.0"
            return None
        parts = line.split(",")
        if len(parts) != len(self.columns):
            self.n_bad += 1
            return None
        row = dict(zip(self.columns, parts))
        try:
            sample = Sample(
                device_t_us=int(row["device_t_us"]),
                angles=[int(row[c]) for c in AXIS_COLUMNS],
                grip_state=row["grip_state"],
                mode=row["mode"],
                record_btn=row["record_btn"] == "1",
                start_btn=row["start_btn"] == "1",
                fsr={c: int(row[c]) for c in self.fsr_columns},
                extra={c: row[c] for c in self.columns if c not in V2_COLUMNS and not c.startswith("fsr_")},
            )
        except (ValueError, KeyError):
            self.n_bad += 1
            return None
        self.n_ok += 1
        return sample


def request_header(ser, parser: TelemetryParser, timeout_s: float = 3.0, settle_s: float = 2.0) -> bool:
    """Ask the firmware for its header ("H") and read until the column line arrives.

    Opening the port usually resets a Nano (DTR), so wait `settle_s` for the boot banner
    first. Returns True if a header was seen (v3+); False means v2 columns are assumed."""
    import time
    deadline = time.monotonic() + settle_s
    while time.monotonic() < deadline:          # boot banner may already carry the header
        _feed_raw(ser, parser)
        if parser.header_seen:
            return True
    ser.write(b"H\n")
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and not parser.header_seen:
        _feed_raw(ser, parser)
    return parser.header_seen


def _feed_raw(ser, parser: TelemetryParser):
    raw = ser.readline()
    if raw:
        parser.feed(raw.decode("utf-8", errors="replace"))


# ------------------------------------------------------------------ FSR calibration

CALIBRATION_HEADER = ["host_timestamp", "sensor", "weight_g", "force_n", "raw_mean", "raw_sd", "n_samples", "notes"]
G = 9.80665


@dataclass
class PowerFit:
    """force_n = a * raw ** b, fitted in log-log space on points with raw > 0 and force > 0."""
    a: float
    b: float
    n_points: int
    r2: float

    def force_n(self, raw: float) -> float:
        return 0.0 if raw <= 0 else self.a * raw ** self.b


def fit_power_law(raw: List[float], force: List[float]) -> Optional[PowerFit]:
    pts = [(math.log(r), math.log(f)) for r, f in zip(raw, force) if r > 0 and f > 0]
    if len(pts) < 2:
        return None
    n = len(pts)
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    if sxx == 0:
        return None
    b = sum((p[0] - mx) * (p[1] - my) for p in pts) / sxx
    lna = my - b * mx
    ss_res = sum((p[1] - (lna + b * p[0])) ** 2 for p in pts)
    ss_tot = sum((p[1] - my) ** 2 for p in pts)
    return PowerFit(a=math.exp(lna), b=b, n_points=n, r2=1 - ss_res / ss_tot if ss_tot > 0 else 1.0)


class FsrCalibration:
    """Reads calibration/fsr_calibration.csv (written by log_session.py option 4) and
    gives a per-sensor power-law fit from raw ADC counts to newtons."""

    def __init__(self, path: Path):
        self.path = Path(path)
        self.points: Dict[str, List[tuple]] = {}
        if self.path.is_file():
            with open(self.path, newline="") as f:
                for r in csv.DictReader(f):
                    self.points.setdefault(r["sensor"], []).append((float(r["raw_mean"]), float(r["force_n"])))

    def fit(self, sensor: str) -> Optional[PowerFit]:
        pts = self.points.get(sensor, [])
        return fit_power_law([p[0] for p in pts], [p[1] for p in pts])


def append_calibration_point(path: Path, row: dict):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    new = not path.is_file()
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=CALIBRATION_HEADER)
        if new:
            w.writeheader()
        w.writerow(row)
