#!/usr/bin/env python3
"""fake_armbot.py — stand-in for the ArmBot Nano on a virtual serial port (Linux/macOS).

Speaks the firmware v3 protocol (or v2 with --v2) at 50 Hz so log_session.py and
gui/app.py can be tried and tested without hardware:

    python3 tools/fake_armbot.py            # prints e.g. "fake ArmBot on /dev/pts/7"
    python3 logger/log_session.py --port /dev/pts/7

The fake arm runs a scripted grasp cycle every 8 s: gripper closes (angle -> 96 deg),
the jaw sensors ramp up, the shoulder lifts, and on every third cycle the object
"slips" (jaw force falls) before the gripper opens again. M / P / H and setpoint lines
are handled like the real firmware.
"""

import argparse
import math
import os
import pty
import select
import signal
import sys
import time
import tty

COLUMNS_V2 = "device_t_us,base_deg,shoulder_deg,elbow_deg,gripper_deg,unused_deg,grip_state,mode,record_btn,start_btn"


class FakeArm:
    def __init__(self, v2=False, seed=1):
        self.v2 = v2
        self.mode = "M"
        self.angles = [90, 60, 100, 20, 90]
        self.t0 = time.monotonic()
        self.prev_grip = self.angles[3]
        self.seed = seed

    def header(self):
        ver = "v2.0" if self.v2 else "v3.0"
        cols = COLUMNS_V2 + ("" if self.v2 else ",fsr_l_raw,fsr_r_raw")
        return f"# ArmBot Gripper Logger firmware {ver}\n# columns: {cols}\n"

    def command(self, line):
        if line == "M":
            self.mode = "M"
        elif line == "P":
            self.mode = "P"
        elif line == "H" and not self.v2:
            return self.header()
        elif self.mode == "P":
            try:
                vals = [max(0, min(180, int(v))) for v in line.split(",")]
            except ValueError:
                return ""
            if len(vals) == 5:
                self.angles = vals
        return ""

    def scripted_pose(self, t):
        cyc, ph = divmod(t, 8.0)
        slip = int(cyc) % 3 == 2
        grip = 20 if ph < 1 or ph > 6.5 else 96 if ph > 2 else 20 + 76 * (ph - 1)
        shoulder = 60 if ph < 2.5 else 60 + 25 * min(1.0, (ph - 2.5) / 1.5) if ph < 5.5 else 85 - 25 * (ph - 5.5) / 1.0
        force = 0.0
        if 1.6 < ph < 6.5:
            force = min(1.0, (ph - 1.6) / 0.4)
            if slip and ph > 3.3:
                force *= max(0.05, 1 - (ph - 3.3) / 0.25)
        return [90, int(min(85, max(60, shoulder))), 100, int(grip), 90], force

    def sample(self):
        t = time.monotonic() - self.t0
        pose, force = self.scripted_pose(t)
        if self.mode == "M":
            self.angles = pose
        g = self.angles[3]
        dist, prev = abs(g - 96), abs(self.prev_grip - 96)
        state = ("closed" if dist <= 12 else "open" if g <= 25 or g >= 155 else
                 "closing" if dist < prev - 2 else "opening" if dist > prev + 2 else "holding")
        self.prev_grip = g
        btn_start = 1 if (t % 8.0) < 0.1 else 0
        fields = [str(int(t * 1e6) % 2**32)] + [str(a) for a in self.angles] + [state, self.mode, "0", str(btn_start)]
        if not self.v2:
            noise = lambda k: 4 * math.sin(37 * t + k)
            fields += [str(int(max(0, min(1023, 30 + 640 * force + noise(0))))),
                       str(int(max(0, min(1023, 25 + 600 * force + noise(1)))))]
        return ",".join(fields) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--v2", action="store_true", help="speak firmware v2 (no FSR columns, no H command)")
    ap.add_argument("--link", help="also create a symlink to the pty at this path, e.g. /tmp/armbot")
    ap.add_argument("--rate", type=float, default=50.0)
    a = ap.parse_args()

    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)       # a full buffer (nobody reading) must not stall the loop
    name = os.ttyname(slave)
    if a.link:
        if os.path.islink(a.link):
            os.unlink(a.link)
        os.symlink(name, a.link)
    print(f"fake ArmBot ({'v2' if a.v2 else 'v3'}) on {name}" + (f" (link {a.link})" if a.link else ""), flush=True)

    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))  # clean up the link
    arm = FakeArm(v2=a.v2)
    os.write(master, arm.header().encode())
    buf = b""
    period = 1.0 / a.rate
    nxt = time.monotonic()
    try:
        while True:
            r, _, _ = select.select([master], [], [], max(0.0, nxt - time.monotonic()))
            if r:
                try:
                    buf += os.read(master, 256)
                except OSError:
                    buf = b""
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    out = arm.command(line.decode(errors="replace").strip())
                    if out:
                        os.write(master, out.encode())
            if time.monotonic() >= nxt:
                nxt += period
                try:
                    os.write(master, arm.sample().encode())
                except OSError:
                    pass
    except KeyboardInterrupt:
        pass
    finally:
        if a.link and os.path.islink(a.link):
            os.unlink(a.link)
    return 0


if __name__ == "__main__":
    sys.exit(main())
