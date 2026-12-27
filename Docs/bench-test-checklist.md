# Bench Test Checklist & Open TODOs — BAP

Pre-flight / motor bench-test checklist for the RPi5 + Pixhawk 6C + D435 setup, plus the
open issues found during the 2026-12-25 hardware check and first motor bench test. Command
cheat sheet lives in [`setup.md`](setup.md).

## Current setup (as of 2026-12-25, after the motor bench test)

```
4S LiPo ──XT60──► PM02 (analog) ──► 4in1 ESC (Holybro BLHeli_S 20A, X500 V2 kit)
                          └──6-pin──► Pixhawk POWER1 (power + V/I sensing)
4in1 ESC ◄──JST-GH──► Pixhawk FMU PWM OUT 1–4 (AUX), DShot600
Pi 5 /dev/ttyAMA0 ◄──TELEM2 UART, 921600 (uXRCE-DDS)──► Pixhawk
Laptop QGC ◄──USB (MAVLink, SYS_USB_AUTO=2)──► Pixhawk
Laptop     ◄──telemetry radio (TELEM1, 57600)──► Pixhawk   (MAVLink shell / QGC)
SBUS receiver ──► Pixhawk RC IN (detected by the I/O processor)
D435 ──USB3──► Pi 5
```

Firmware: PX4 **v1.16.0** (`SYS_AUTOSTART` 4019, Holybro X500 V2).

## Hardware check results (2026-12-25)

| Item | Status |
|---|---|
| D435 (FW 5.17.0.10) | ✅ infra1/infra2 ~30 Hz, 640x480 mono8, on USB3 (5000M) |
| TELEM2 uXRCE-DDS on RPi5 | ✅ `/dev/ttyAMA0` @ 921600, no sudo needed (user is in `dialout`), 49–51 `/fmu/*` topics. Reconnects by itself ~10 s after an FMU reboot. |
| PX4 IMU (`sensor_combined`) | ✅ 100 Hz, \|a\| = 9.83 m/s², gyro bias < 0.4 °/s, low noise |
| Vehicle | ✅ Quadrotor, disarmed throughout the test |
| Battery cell count | ✅ `BAT1_N_CELLS` = 4 (matches 4S LiPo) |
| Battery voltage | ✅ 16.0 V (≈4.0 V/cell), `connected: true`, after reseating the PM02 cable in **POWER1**. ⚠️ Still to compare against a LiPo checker. |
| Battery current | ⚠️ ~0 A idle, but **can't resolve small loads**: motors at 7% read 0–0.6 A, mostly clamped to 0. The earlier "0.1 A after calibration" was taken with the PM cable unplugged, so it wasn't real. |
| Motor outputs | ✅ Motors 1–4 on **FMU PWM OUT (AUX) 1–4**, **DShot600** (`PWM_AUX_TIM0 = -3`). `PWM_MAIN_FUNC*` = 0. |
| Motor spin test | ✅ All 4 motors spin at 7% via `actuator_test` (disarmed). ⚠️ Position/direction not yet recorded, see below. |
| Safety button | ⚠️ `safety_off: true`, because `CBRK_IO_SAFETY = 22027` disables the switch. No hardware interlock on outputs. |
| RC | ✅ SBUS receiver on RC IN, Mode 1 transmitter. `RC_MAP_THROTTLE` 3, `RC_MAP_PITCH` 2. Flight modes on ch7 (Position / Altitude / Stabilized), kill switch ch6 (2026-12-27). |
| Preflight checks | ✅ Passing after the FMU reboot (no position/home, as expected on the bench) |
| Pi 5 PSU | ✅ 5 A negotiated, 5.10 V now. ⚠️ `get_throttled=0xf0000` = under-voltage, frequency capping, throttling **and** soft temperature limit have **all** happened since boot. Kernel logged under-voltage at 13:03. |
| Pi 5 SD card | ⚠️ `/usr/bin/ls` is corrupted (`dpkg --verify` md5 mismatch, segfaults). All other packaged files verify OK. Likely caused by the under-voltage events. |

### What went wrong during the motor test (and the fix)

1. QGC's **Motors** page sends `MAV_CMD_DO_MOTOR_TEST` (cmd 209), which PX4 1.16 rejects
   ("command 209 unsupported"). This QGC build has no Actuators page, so use the PX4
   shell instead: `actuator_test set -m <1-4> -v 0.07 -t 2`.
2. USB MAVLink was silent because `SYS_USB_AUTO = 0`. Now `2`. The telemetry radio also
   works for `mavlink_shell.py /dev/ttyUSB0 -b 57600`. Untick **SiK Radio** in QGC AutoConnect
   to keep the radio free for the shell.
3. The ESCs beeped constantly and didn't spin on **400 Hz PWM**, even after calibration. With
   **DShot600** on the FMU outputs they spin straight away, with no calibration needed.
4. Battery voltage read ~0 V until the PM02 6-pin cable was reseated in **POWER1**.

## Bench test checklist (props OFF, indoors)

### Before plugging in the LiPo

- [x] **Props off all motors**, including loose prop nuts/adapters
- [x] Frame strapped/weighted down (motor torque + gripper arm)
- [ ] LiPo: not puffy/damaged, cells balanced within ~0.05 V
- [ ] LiPo on a non-flammable surface (tile/metal tray/LiPo bag), away from sofa, carpet, curtains
- [ ] Sand bucket or dry-powder extinguisher within reach
- [ ] Pets/kids out of the room, window open
- [ ] Wiring: correct XT60 polarity, no exposed solder, motor/ESC wires clear of motor bells
- [ ] Wall supply into the FMU is **5 V only** if it goes into USB-C or POWER2. Never into the same XT60/power module as the LiPo. Never into the servo rail. (Not needed now that the LiPo powers POWER1.)
- [x] Common ground between ESC signal wires and the Pixhawk PWM header (4in1 JST-GH harness)
- [ ] Smoke stopper or inline fuse for the first power-up after wiring changes

### Power-up

- [ ] Safety glasses on, hand near the XT60
- [ ] Plug in; watch/smell for smoke, listen for normal ESC beeps
- [ ] QGC voltage (16.0 V) matches a LiPo checker/multimeter within ~0.1 V
- [x] QGC idle current ~0–1 A
- [x] ESC protocol: **DShot600**, so no PWM disarm threshold or ESC calibration needed

### Motor test

- [x] **Do not arm.** Use `actuator_test` from the PX4 shell (QGC Motors page is unsupported on PX4 1.16)
- [x] One motor at a time, 7%, 2 s (DShot value ≈ 241)
- [ ] Each motor: correct position per airframe diagram, correct spin direction, no grinding/wobble. **Observe and record below.**
- [ ] Short runs; feel motors/ESCs for heat between runs

Expected (PX4 Quadrotor X, `CA_ROTOR*` from airframe 4019):

| Motor | Position | Direction (from above) | Observed position | Observed direction | Smooth? |
|---|---|---|---|---|---|
| 1 | front-right | CCW | front-right ✅ | | |
| 2 | rear-left | CCW | | | |
| 3 | front-left | CW | | | |
| 4 | rear-right | CW | | | |

### Shutdown

- [ ] Unplug the LiPo first, then other power
- [ ] Never leave the LiPo charging or plugged in unattended

## Before first flight

- [ ] RC transmitter bound (SBUS receiver already detected), with a **kill switch** configured
- [x] FMU powered from the LiPo via the power module → POWER1 (not from Pi USB or a powerbank)
- [ ] Pi 5 powered from a 5 V / 5 A BEC off the LiPo
- [x] Preflight checks passing in QGC (bench). Re-check outdoors with GPS.
- [ ] Battery current sensing calibrated (`BAT1_A_PER_V`, and the zero offset) against a clamp meter or known load
- [ ] Outdoors, props on, clear area

## TODOs

- [x] ~~Verify battery voltage sensing with the LiPo plugged in~~: 16.0 V after reseating the cable in POWER1. Compare with a checker (see Power-up).
- [ ] **Confirm wall-supply port and voltage** if it's still used for bench FMU power (USB-C/POWER2 = 5 V only).
- [x] ~~Check motor order/direction, ESC protocol, `PWM_MAIN_DISARM`~~: ESC protocol is DShot600 on AUX 1–4. `PWM_MAIN_DISARM` doesn't exist in 1.16 (`PWM_AUX_DIS*` / DShot "0" instead). Motor order/direction still needs recording (table above).
- [x] ~~Check PX4 serial params~~: `MAV_0_CONFIG` 101 (TELEM1 radio), `SER_TEL1_BAUD` 57600, `MAV_1_CONFIG` 0, `UXRCE_DDS_CFG` 102, `SER_TEL2_BAUD` 921600, `SYS_USB_AUTO` 2 (changed from 0).
- [x] ~~Investigate: uXRCE-DDS client did not reconnect~~: after an **FMU** reboot it reconnects in ~10 s. Only an **Agent** restart while PX4 stays up still needs checking (relevant to the smoke test).
- [x] ~~Investigate: USB MAVLink silent~~: caused by `SYS_USB_AUTO = 0`. Set to 2 and rebooted.
- [ ] **mavlink-router on the Pi** is no longer needed in this layout: `sudo systemctl disable --now mavlink-router` (needs your sudo password). If ever needed again, `/etc/udev/rules.d/99-pixhawk.rules` must match `3185:0038` (Auterion IDs), not `1209:5741`:
  ```
  SUBSYSTEM=="tty", ATTRS{idVendor}=="3185", ATTRS{idProduct}=="0038", ATTRS{product}=="PX4 FMU v6C.x", SYMLINK+="ttyPixhawk"
  ```
- [x] ~~Update [`setup.md`](setup.md) uXRCE section~~: `/dev/ttyAMA0` @ 921600, no sudo, Jetson-only notes dropped, serial-param table corrected.
- [x] ~~Record the bench test as a rosbag~~: `~/bags/bench_motor_test_20261225_154520/` (MCAP, 150 MiB, 60 min, 15:45–16:45). Battery, IMU, attitude, vehicle status, failsafe flags, command acks. **Actuator outputs aren't exported over DDS**, so add `actuator_outputs`/`actuator_motors` (and `esc_status` with bidirectional DShot) to PX4's `dds_topics.yaml` for the predictive-maintenance dataset. Copy the bag off the Pi (SD card issues above).
- [ ] **Fix the Pi's SD card / PSU issue**: `sudo apt install --reinstall coreutils` fixes `ls`. Find out what caused the under-voltage (cable, PSU, D435 peak draw), and keep a backup image of the card.
- [ ] Optional: enable **bidirectional DShot** (`DSHOT_BIDIR_EN`) for per-motor RPM telemetry, useful for the ML dataset. BLHeli_S needs Bluejay firmware for this.
- [ ] Optional: `mavlink-anywhere-dashboard` crash-loops at boot until Tailscale is up (binds to its Tailscale IP). Cosmetic.

Parameter backup from before the output changes: `~/bags/pwm_params_before_20261225.txt`.


## Hover attempts 2026-12-27

Three attempts in Position mode; the drone never left the ground. Findings and next steps:
[`flight-test-2026-12-27.md`](flight-test-2026-12-27.md). Log analysis how-to:
[`flight-log-analysis.md`](flight-log-analysis.md).
