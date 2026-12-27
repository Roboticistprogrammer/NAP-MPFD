"""Hover-attempt analysis of PX4 ulogs: takeoff, motor balance (CG), attitude tracking, vibration, VIO fusion.

Usage: python3 flight_analyze.py LOG.ulg [LOG2.ulg ...]
Motor layout assumed: 1 front-right CCW, 2 rear-left CCW, 3 front-left CW, 4 rear-right CW (PX4 quad X).
"""
import sys
import numpy as np
from pyulog import ULog


def topic(u, name, inst=0):
    for d in u.data_list:
        if d.name == name and d.multi_id == inst:
            return d.data
    return None


def tsec(d, t0):
    return np.clip((d['timestamp'].astype(np.int64) - np.int64(t0)) * 1e-6, 0, None)


def window(d, t0, a, b):
    t = tsec(d, t0)
    return (t >= a) & (t <= b)


def stats(x):
    return f'mean {np.mean(x):+.3f}  std {np.std(x):.3f}  min {np.min(x):+.3f}  max {np.max(x):+.3f}'


for fn in sys.argv[1:]:
    u = ULog(fn)
    t0 = u.start_timestamp
    print('=' * 78)
    print(fn.split('/')[-1], f'duration {(u.last_timestamp - t0) * 1e-6:.1f} s')

    vs = topic(u, 'vehicle_status')
    armed = vs['arming_state'] == 2
    if not armed.any():
        print('  never armed'); continue
    ta, tb = tsec(vs, t0)[armed][[0, -1]]
    print(f'  armed {ta:.1f} -> {tb:.1f} s ({tb - ta:.1f} s); nav_states while armed: {sorted(set(vs["nav_state"][armed]))}')

    ld = topic(u, 'vehicle_land_detected')
    airborne = None
    if ld is not None:
        tl = tsec(ld, t0)
        air = ld['landed'] == 0
        if air.any():
            airborne = (tl[air][0], tl[air][-1])
            print(f'  AIRBORNE (land detector): {airborne[0]:.1f} -> {airborne[1]:.1f} s ({airborne[1] - airborne[0]:.1f} s)')
        else:
            print('  land detector never reported airborne')

    lp = topic(u, 'vehicle_local_position')
    if lp is not None:
        w = window(lp, t0, ta, tb)
        z = lp['z'][w]; x = lp['x'][w]; y = lp['y'][w]
        print(f'  height (−z) while armed: start {-z[0]:+.2f} m, max {-(z.min()):+.2f} m above start {(z[0] - z.min()):.2f} m')
        print(f'  horizontal travel while armed: dx {x.max() - x.min():.2f} m, dy {y.max() - y.min():.2f} m')

    # analysis window: airborne if any, else armed
    a, b = airborne if airborne else (ta, tb)
    if airborne and b - a > 1.0:
        a = a + 0.5  # skip the lift-off transient

    am = topic(u, 'actuator_motors')
    if am is not None:
        w = window(am, t0, a, b)
        cols = [f'control[{i}]' for i in range(4)]
        M = np.vstack([am[c][w] for c in cols]).T
        means = M.mean(axis=0)
        print(f'  motor commands in window {a:.1f}-{b:.1f} s (0..1):')
        names = ['1 front-right CCW', '2 rear-left CCW', '3 front-left CW', '4 rear-right CW']
        for n, mu, mx in zip(names, means, M.max(axis=0)):
            print(f'    motor {n:18s} mean {mu:.3f}  max {mx:.3f}')
        fr, rl, fl, rr = means
        print(f'    front (1+3) {fr + fl:.3f}  vs rear (2+4) {rl + rr:.3f}  -> {"REAR heavier" if rl + rr > fr + fl else "FRONT heavier"} by {abs((rl + rr) - (fr + fl)) / means.sum() * 100:.1f}% of total')
        print(f'    left (2+3) {rl + fl:.3f}  vs right (1+4) {fr + rr:.3f}  -> {"LEFT heavier" if rl + fl > fr + rr else "RIGHT heavier"} by {abs((rl + fl) - (fr + rr)) / means.sum() * 100:.1f}% of total')
        print(f'    CCW (1+2) {fr + rl:.3f}  vs CW (3+4) {fl + rr:.3f}  (yaw torque balance)')
        sat = (M > 0.95).mean(axis=0) * 100
        if sat.max() > 1:
            print(f'    ⚠️ motors near saturation (>95%) for {np.round(sat, 1)} % of the window')

    vtc = topic(u, 'vehicle_thrust_setpoint')
    if vtc is not None:
        w = window(vtc, t0, a, b)
        print(f'  collective thrust setpoint: {stats(-vtc["xyz[2]"][w])}')
    hte = topic(u, 'hover_thrust_estimate')
    if hte is not None:
        w = window(hte, t0, a, b)
        if w.any():
            print(f'  hover thrust estimate: {hte["hover_thrust"][w][-1]:.3f} (valid {bool(hte["valid"][w][-1])})')

    rc = topic(u, 'rate_ctrl_status')
    if rc is not None:
        w = window(rc, t0, a, b)
        print('  rate-controller integrators (steady torque the controller has to hold; CG offset shows here):')
        for ax in ('rollspeed_integ', 'pitchspeed_integ', 'yawspeed_integ'):
            print(f'    {ax:17s} {stats(rc[ax][w])}')

    att = topic(u, 'vehicle_attitude'); asp = topic(u, 'vehicle_attitude_setpoint')
    if att is not None:
        w = window(att, t0, a, b)
        q = np.vstack([att[f'q[{i}]'][w] for i in range(4)]).T
        roll = np.degrees(np.arctan2(2 * (q[:, 0] * q[:, 1] + q[:, 2] * q[:, 3]), 1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2)))
        pitch = np.degrees(np.arcsin(np.clip(2 * (q[:, 0] * q[:, 2] - q[:, 3] * q[:, 1]), -1, 1)))
        print(f'  roll  (deg): {stats(roll)}')
        print(f'  pitch (deg): {stats(pitch)}')
    if asp is not None:
        w = window(asp, t0, a, b)
        qd = np.vstack([asp[f'q_d[{i}]'][w] for i in range(4)]).T
        rs = np.degrees(np.arctan2(2 * (qd[:, 0] * qd[:, 1] + qd[:, 2] * qd[:, 3]), 1 - 2 * (qd[:, 1] ** 2 + qd[:, 2] ** 2)))
        ps = np.degrees(np.arcsin(np.clip(2 * (qd[:, 0] * qd[:, 2] - qd[:, 3] * qd[:, 1]), -1, 1)))
        print(f'  roll  setpoint (deg): {stats(rs)}')
        print(f'  pitch setpoint (deg): {stats(ps)}')

    vi = topic(u, 'vehicle_imu_status')
    if vi is not None:
        w = window(vi, t0, a, b)
        print(f'  vibration: accel metric {np.max(vi["accel_vibration_metric"][w]):.2f} m/s² max (warn >~3), gyro {np.max(vi["gyro_vibration_metric"][w]):.3f} rad/s max')

    bs = topic(u, 'battery_status')
    if bs is not None:
        w = window(bs, t0, ta, tb)
        print(f'  battery while armed: {bs["voltage_v"][w].max():.2f} -> min {bs["voltage_v"][w].min():.2f} V, current max {bs["current_a"][w].max():.1f} A')

    es = topic(u, 'estimator_status_flags')
    if es is not None:
        w = window(es, t0, ta, tb)
        for f in ('cs_ev_pos', 'cs_ev_hgt', 'cs_ev_vel', 'cs_ev_yaw'):
            frac = es[f][w].mean() * 100
            print(f'  {f}: fused {frac:.0f}% of armed time')
    estat = topic(u, 'estimator_status')
    if estat is not None:
        w = window(estat, t0, a, b)
        print(f'  EKF test ratios max: pos {estat["pos_test_ratio"][w].max():.2f} vel {estat["vel_test_ratio"][w].max():.2f} hgt {estat["hgt_test_ratio"][w].max():.2f} hdg {estat["hdg_test_ratio"][w].max():.2f} (limit 1.0)')

    mc = topic(u, 'manual_control_setpoint')
    if mc is not None:
        w = window(mc, t0, ta, tb)
        print(f'  pilot sticks while armed: throttle max {mc["throttle"][w].max():+.2f}, roll {mc["roll"][w].min():+.2f}..{mc["roll"][w].max():+.2f}, pitch {mc["pitch"][w].min():+.2f}..{mc["pitch"][w].max():+.2f}')

    for m in u.logged_messages:
        if (m.timestamp - t0) * 1e-6 >= ta - 2 and m.log_level <= 4:
            print(f'  log[{(m.timestamp - t0) * 1e-6:6.1f}s] {m.message}')
