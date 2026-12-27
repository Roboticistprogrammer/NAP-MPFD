# First hover attempts — 2026-12-27

Holybro X500 V2 · Pixhawk 6C (PX4 v1.16.0) · Raspberry Pi 5 · RealSense D435 (no IMU) ·
OpenVINS stereo VIO fed with the Pixhawk IMU over uXRCE-DDS. Indoors, props on, 4S LiPo
at ~15.8 V, Position mode (one short switch to Altitude).

Logs and how to re-run the analysis: [`flight-log-analysis.md`](flight-log-analysis.md).

## Result in one line

**The drone never left the ground in any attempt.** PX4 thought it was airborne, raised thrust
very slowly, and the frame got light, skidded and tipped before it lifted. Each time the
attempt was aborted.

| Log | UTC | Armed | Peak thrust | Max height change | Outcome |
|---|---|---|---|---|---|
| 22 | 12:09:32 | 52 s | 0.51 (30 A) | 6 cm (estimate noise) | Got light and skidded twice; disarmed |
| 23 | 12:09:54 | 11 s | 0.00 | — | Stick never passed the takeoff point; auto-disarmed after 10 s |
| 24 | 12:10:24 | 23 s | 0.43 | 1 cm | Got light and skidded at 16.5 s; throttle pulled down at 17.5 s |

## Findings

### 1. Takeoff logic: "airborne" while still on the floor

- In Position/Altitude mode, PX4 triggers takeoff once the throttle stick passes ~65 %
  (`manual_control_setpoint.throttle` > +0.3). The land detector then reports *airborne*
  (41 s of false "airborne" in log 22).
- After that, the stick commands a **climb speed**, not thrust. With the stick at +0.37…+0.52
  the climb setpoint was only 0.1–0.2 m/s, near centre ~0 m/s.
- The vision height said the vehicle was holding still, so the velocity controller was nearly
  satisfied. Thrust only rose through the integrator, at ~2 %/s (0.25 → 0.41 over 9 s in log 24).
- The vehicle sat partly loaded on its legs for 10–40 s, got light, skidded 0.3–0.5 m and
  rocked by up to ±17° in pitch.

**Fix:** after arming, push the throttle firmly to 75–85 % so PX4 is asked for a real climb
(0.5–0.8 m/s) and the vehicle leaves the ground within about a second. Return to centre at
~0.5 m.

### 2. Hover thrust is higher than expected

- At 0.48 collective thrust and 30 A it still did not lift (log 22).
- `THR_MDL_FAC = 0` (linear thrust model). Real props give thrust roughly ∝ command², so
  hover is probably around 0.55–0.7 of command for this loaded frame.
- `MPC_THR_HOVER = 0.5`, `MPC_USE_HTE = 1`: the estimator will learn the right value after
  ~20 s of real hover.
- **To do:** weigh the full vehicle with battery. Consider `THR_MDL_FAC ≈ 0.3` (not changed yet).

### 3. Centre of gravity is behind and right of centre

Motor commands while the vehicle was getting light (log 24, 15.5–17.4 s; same pattern in log 22):

| | Front (1+3) | Rear (2+4) | Left (2+3) | Right (1+4) |
|---|---|---|---|---|
| Log 24 | 0.717 | **0.862** | 0.741 | **0.839** |
| Log 22 (whole window) | 0.644 | **0.775** | 0.660 | **0.758** |

- The rear-right motor (4) always works hardest; the front-left motor (3) the least.
- Rough estimate: CG ~2–3 cm behind centre and ~1–2 cm right.
- Measured while partly on the legs, so treat it as approximate. Re-check with hover data.
- **Fix:** slide the battery forward and left (towards motor 3) until the frame balances on
  its centre.

### 4. Other observations

- **Yaw imbalance in log 22:** CCW motors (1+2) 0.872 vs CW (3+4) 0.547, yaw integrator up to
  +0.15. Probably controller wind-up against floor friction (log 24 is balanced), but check that
  every motor sits straight on its arm and that CW/CCW props are on the correct motors.
- **Vibration:** accel metric 11.4 m/s² (log 22) and 7.6 m/s² (log 24), warning level ~3.
  Likely ground contact; re-check in real flight and check props are tight and undamaged.
- **Attitude control** was steady (roll/pitch std < 0.6°) whenever the vehicle wasn't skidding.
- **Battery** fine: 15.8 V → 14.8 V under 30 A.
- **Vision fusion** worked during all three attempts (`cs_ev_*` fused 100 %, test ratios < 0.9).

### 5. VIO after the attempts

- At ~15:14 local, OpenVINS drifted ~90 m and jumped 6.4 m; after a restart it jumped again
  (1.4 m). The bridge's divergence guard stopped forwarding both times.
- The track-history image showed only ~30–40 tracked points per camera (`num_pts: 150`), a low
  camera looking mostly at plain floor, and a person's legs filling one side of the view.
  Moving objects and low texture are the most likely causes.
- While rocking on the floor, the vision height jumped ~30 cm (log 24, 18–20 s).
- The Pixhawk IMU at rest is healthy (|a| 9.805 m/s², std 0.005, gyro bias ~0.006 rad/s).

### 6. Link and power

- The Pi TX → Pixhawk RX wire was faulty earlier in the day (PX4 received 0 B/s). After
  rewiring, TELEM2 ran at 100 Hz with max gaps of 39–46 ms, plus one 333 ms gap.
- The telemetry-radio log download is ~1 KB/s; over USB the same three logs took 4 s.

## Code and config changes in this branch

- `vio_px4_bridge_node.py`: velocity sent as `VELOCITY_FRAME_BODY_FRD`; `reset_counter`
  increments when OpenVINS restarts (odometry gap > 0.5 s); a position jump > 1 m in one
  step marks VIO as diverged and stops forwarding until OpenVINS restarts.
- `src/open_vins/config/d435_px4/`: stereo D435 + Pixhawk IMU config from the Kalibr
  calibration, with `calib_cam_extrinsics: false` (online extrinsic calibration diverged).
- `scripts/vio/`: `ov_respawn.sh` (memory-capped OpenVINS restart loop), `vio_watch.py`,
  `dds_gapwatch.py`.
- `utility/flight_logs/`: log downloader, analysis scripts and today's logs.

## Recommended next steps

1. Move the battery forward/left; check balance. Charge fully.
2. Fly **outdoors on grass**, without VIO, in **Stabilized** (or Altitude) mode: raise the
   throttle briskly through 55–65 % until it lifts. Kill switch (ch6) under a finger.
3. Once it hovers for ~20 s, re-run the analysis on the new log to measure the real hover
   thrust and CG offset.
4. Then GPS Position mode outdoors (needs `EKF2_GPS_CTRL`, compass and barometer height
   re-enabled; back up the vision-only parameters first).
5. Return to VIO separately: test it carried by hand first, with a textured scene and no
   people in view.
