"""Tests for the gripper recording tools (no hardware needed).

    cd gripper && python3 -m pytest tests -q
"""
import csv
import subprocess
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "logger"))

from armbot_protocol import (FsrCalibration, TelemetryParser, append_calibration_point,  # noqa: E402
                             fit_power_law, request_header)

V3_HEADER = ("# ArmBot Gripper Logger firmware v3.0\n"
             "# columns: device_t_us,base_deg,shoulder_deg,elbow_deg,gripper_deg,unused_deg,"
             "grip_state,mode,record_btn,start_btn,fsr_l_raw,fsr_r_raw")


# ------------------------------------------------------------------ parser

def test_v2_line_parses_without_header():
    p = TelemetryParser()
    s = p.feed("1000,90,60,100,96,90,closed,M,0,1\n")
    assert s.angles == [90, 60, 100, 96, 90] and s.grip_state == "closed" and s.start_btn and s.fsr == {}
    assert p.n_ok == 1 and p.n_bad == 0


def test_v3_header_adds_fsr_columns():
    p = TelemetryParser()
    for line in V3_HEADER.split("\n"):
        assert p.feed(line) is None
    assert p.header_seen and p.firmware_version == "v3.0"
    assert p.fsr_columns == ["fsr_l_raw", "fsr_r_raw"]
    s = p.feed("2000,90,60,100,96,90,holding,P,1,0,512,498")
    assert s.fsr == {"fsr_l_raw": 512, "fsr_r_raw": 498} and s.mode == "P" and s.record_btn


def test_v3_line_without_header_is_counted_not_silently_lost():
    p = TelemetryParser()                       # v2 assumed: a 12-field line is malformed
    assert p.feed("2000,90,60,100,96,90,holding,P,1,0,512,498") is None
    assert p.n_bad == 1


def test_garbage_and_partial_lines_are_counted():
    p = TelemetryParser()
    p.feed(V3_HEADER.split("\n")[1])
    assert p.feed("2000,90,60,10") is None
    assert p.feed("x,90,60,100,96,90,open,M,0,0,1,2") is None
    assert p.n_bad == 2 and p.n_ok == 0


def test_unknown_extra_columns_are_kept():
    p = TelemetryParser()
    p.feed("# columns: device_t_us,base_deg,shoulder_deg,elbow_deg,gripper_deg,unused_deg,"
           "grip_state,mode,record_btn,start_btn,fsr_l_raw,servo_current_ma")
    s = p.feed("1,1,2,3,4,5,open,M,0,0,7,350")
    assert s.fsr == {"fsr_l_raw": 7} and s.extra == {"servo_current_ma": "350"}


def test_header_missing_required_columns_is_ignored():
    p = TelemetryParser()
    p.feed("# columns: a,b,c")
    assert not p.header_seen and p.feed("1000,90,60,100,96,90,closed,M,0,1") is not None


# ------------------------------------------------------------------ calibration

def test_power_law_fit_recovers_known_curve():
    raw = [50, 120, 260, 480, 800]
    force = [0.02 * r ** 1.3 for r in raw]
    fit = fit_power_law(raw, force)
    assert fit.b == pytest.approx(1.3, rel=1e-6) and fit.a == pytest.approx(0.02, rel=1e-6)
    assert fit.r2 == pytest.approx(1.0) and fit.force_n(0) == 0.0


def test_calibration_file_roundtrip(tmp_path):
    path = tmp_path / "calibration" / "fsr_calibration.csv"
    for w, raw in [(0, 0.0), (100, 210.0), (500, 520.0), (1000, 700.0)]:
        append_calibration_point(path, dict(host_timestamp="t", sensor="fsr_l_raw", weight_g=w,
                                            force_n=w / 1000 * 9.80665, raw_mean=raw, raw_sd=1, n_samples=150))
    fit = FsrCalibration(path).fit("fsr_l_raw")
    assert fit.n_points == 3                       # the unloaded point (raw 0, 0 N) is not in the log fit
    assert fit.force_n(520) == pytest.approx(4.9, rel=0.15)
    assert FsrCalibration(path).fit("fsr_r_raw") is None


# ------------------------------------------------------------------ logger helpers

log_session = pytest.importorskip("log_session")     # needs pyserial


def test_next_trial_num_uses_max_and_ignores_index(tmp_path):
    for n in (1, 2, 7):
        (tmp_path / f"normal_SC-01_OBJ-A_trial{n:02d}.csv").write_text("x")
    (tmp_path / "trials_index.csv").write_text("x")
    assert log_session.next_trial_num(tmp_path) == 8


def _capture(samples):
    p = TelemetryParser()
    p.feed(V3_HEADER.split("\n")[1])
    cap = log_session.Capture(p)
    for line in samples:
        s = p.feed(line)
        if s:
            cap.add(s)
    return cap


def test_dropped_samples_and_wraparound_detected():
    t = [0, 20_000, 40_000, 100_000, 120_000]      # 2 samples missing between 40 and 100 ms
    cap = _capture([f"{x},90,60,100,96,90,closed,M,0,0,10,12" for x in t])
    assert cap.stats()["dropped_samples"] == 2
    wrap = [2**32 - 30_000, 2**32 - 10_000, 10_000]   # micros() wraps; still 20 ms steps
    assert _capture([f"{x},90,60,100,96,90,closed,M,0,0,1,1" for x in wrap]).stats()["dropped_samples"] == 0


def test_write_trial_and_index(tmp_path):
    lines = [f"{i * 20_000},90,60,100,96,90,closed,M,0,0,{100 + i},{90 + i}" for i in range(50)]
    cap = _capture(lines + ["garbage"])
    meta = dict(object_id="CYL-150", scenario_id="SC-01", condition_label="normal",
                object_mass_g="151", grasp_offset_mm="30")
    out = log_session.write_trial(tmp_path, cap, meta, "dropped", "slipped at 1.2 s", "manual")
    assert out.name == "normal_SC-01_CYL-150_trial01.csv"
    rows = list(csv.DictReader(open(out)))
    assert len(rows) == 50 and rows[0]["fsr_l_raw"] == "100" and rows[-1]["fsr_r_raw"] == "139"
    assert rows[0]["outcome"] == "dropped" and rows[0]["notes"] == "slipped at 1.2 s" and rows[1]["notes"] == ""
    assert rows[0]["object_mass_g"] == "151" and rows[0]["grasp_offset_mm"] == "30"
    idx = list(csv.DictReader(open(tmp_path / "trials_index.csv")))
    assert idx[0]["file"] == out.name and idx[0]["skipped_lines"] == "1" and idx[0]["fsr_l_peak_raw"] == "149"
    assert float(idx[0]["rate_hz"]) == pytest.approx(50.0)
    out2 = log_session.write_trial(tmp_path, cap, meta, "held", "", "manual")
    assert out2.name.endswith("_trial02.csv") and out.exists()


# ------------------------------------------------------------------ end to end with the fake board

serial = pytest.importorskip("serial")


@pytest.mark.skipif(sys.platform == "win32", reason="pty only on Linux/macOS")
@pytest.mark.parametrize("v2", [False, True])
def test_fake_board_end_to_end(tmp_path, v2):
    proc = subprocess.Popen([sys.executable, str(ROOT / "tools" / "fake_armbot.py")] + (["--v2"] if v2 else []),
                            stdout=subprocess.PIPE, text=True)
    try:
        port = proc.stdout.readline().split(" on ")[1].split()[0]
        ser = serial.Serial(port, 115200, timeout=1)
        p = TelemetryParser()
        assert request_header(ser, p, timeout_s=1.0, settle_s=0.3) is (not v2)
        ser.reset_input_buffer()
        cap = log_session.Capture(p)
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            s = log_session.read_sample(ser, p)
            if s:
                cap.add(s)
        st = cap.stats()
        assert st["n_samples"] >= 60 and 45 < st["rate_hz"] < 55 and st["dropped_samples"] == 0
        assert bool(cap.fsr_cols) is (not v2)
        ser.write(b"P\n")
        ser.write(b"10,20,30,40,50\n")
        time.sleep(0.2)
        ser.reset_input_buffer()
        s = None
        while s is None:
            s = log_session.read_sample(ser, p)
        assert s.mode == "P" and s.angles == [10, 20, 30, 40, 50]
        ser.close()
    finally:
        proc.terminate()
        proc.wait(timeout=5)
