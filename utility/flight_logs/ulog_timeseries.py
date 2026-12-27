"""Print a takeoff time series from a PX4 ulog, one row every STEP seconds.

Usage: python3 ulog_timeseries.py LOG.ulg [STEP_S]

Columns:
  thr_stk   throttle stick, -1..+1 (centre = 0)
  thrust    collective thrust setpoint, 0..1
  z, vz     estimated height and vertical speed (NED: negative = up)
  vz_sp     vertical speed setpoint (negative = climb)
  x, y      estimated position
  roll/pitch/yaw in degrees
  landed / maybe / gnd   land-detector flags (1 = true)

Use it to see whether the vehicle actually left the ground, how fast the
controller raised thrust, and when it started to tilt or skid.
"""
import math
import sys

import numpy as np
from pyulog import ULog

log = ULog(sys.argv[1])
step = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5
t0 = np.int64(log.start_timestamp)
duration = (log.last_timestamp - log.start_timestamp) * 1e-6


def topic(name, inst=0):
    for d in log.data_list:
        if d.name == name and d.multi_id == inst:
            return d.data
    return None


def at(d, t, key):
    if d is None:
        return float('nan')
    tt = (d['timestamp'].astype(np.int64) - t0) * 1e-6
    j = min(np.searchsorted(tt, t), len(tt) - 1)
    return d[key][j]


mc = topic('manual_control_setpoint')
ts = topic('vehicle_thrust_setpoint')
lp = topic('vehicle_local_position')
sp = topic('vehicle_local_position_setpoint')
ld = topic('vehicle_land_detected')
va = topic('vehicle_attitude')

print('    t  thr_stk thrust     z     vz  vz_sp      x      y   roll  pitch    yaw  landed maybe gnd')
for t in np.arange(0, duration, step):
    q = [at(va, t, f'q[{i}]') for i in range(4)]
    roll = math.degrees(math.atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] ** 2 + q[2] ** 2)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q[0] * q[2] - q[3] * q[1])))))
    yaw = math.degrees(math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))
    print(f"{t:5.1f}  {at(mc, t, 'throttle'):+.2f}   {-at(ts, t, 'xyz[2]'):.2f}  "
          f"{at(lp, t, 'z'):+.2f}  {at(lp, t, 'vz'):+.2f}  {at(sp, t, 'vz'):+.2f}  "
          f"{at(lp, t, 'x'):+.2f}  {at(lp, t, 'y'):+.2f}  {roll:+5.1f}  {pitch:+5.1f}  {yaw:+6.1f}  "
          f"   {at(ld, t, 'landed')}     {at(ld, t, 'maybe_landed')}    {at(ld, t, 'ground_contact')}")
