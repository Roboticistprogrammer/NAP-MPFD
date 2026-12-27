# Quick Reference — BAP

Commands for debugging/checking up on this workspace, day to day. For the full narrative
(what's done, what's pending, why decisions were made) see [`readme.md`](../readme.md) at the
workspace root — this file is just the copy-pasteable cheat sheet.

## Workspace sourcing

Needed before any `ros2`/`colcon` command in a fresh shell:

```bash
source /opt/ros/jazzy/setup.bash
source ~/workspaces/BAP/install/setup.bash
```

## RealSense D435 (infra1/infra2, R1)

```bash
ros2 launch dronex_vio_bringup d435_infra.launch.py
# override resolution/rate if needed, default is 640x480x30:
ros2 launch dronex_vio_bringup d435_infra.launch.py d435_infra_profile:=640x480x15
```

Check it's actually streaming:

```bash
ros2 topic list | grep d435i
ros2 topic hz /d435i/infra1/image_rect_raw
ros2 topic hz /d435i/infra2/image_rect_raw
```

Expect a clean **30 Hz** on both, std dev well under 1ms. Topics land flat under
`/d435i/...` (not the driver's default `/camera/camera/...` nesting) to match
`dronex_ws`'s sim bridge naming.

## MAVLink (Pixhawk 6C, GCS/laptop link — via USB)

Runs as a systemd service, nothing to start manually (set up and confirmed on the
Jetson; still to confirm on the Pi — see [Verify on the Pi](#verify-on-the-pi-rpi5-telem2)):

```bash
systemctl status mavlink-router.service
sudo systemctl restart mavlink-router.service   # if it ever needs a kick
```

From your laptop's QGroundControl: **UDP** to `<rpi-ip>:14550`, or **TCP** to
`<rpi-ip>:5760`. Get the Pi's current IP (it's DHCP, can change):

```bash
hostname -I
```

## uXRCE-DDS Agent (Pixhawk 6C, VIO link — via TELEM2)

Pixhawk TELEM2 is wired to the Raspberry Pi 5's UART, `/dev/ttyAMA0`, at 921600 baud
(the same command `scripts/smoke-test.bash` runs). On the Jetson this was
`/dev/ttyTHS1` — see Appendix A in [`readme.md`](../readme.md).

Confirmed on the RPi5 (2026-12-25): no `sudo` is needed because `skywarriors` is in `dialout`.
With the Agent up, 49–51 `/fmu/*` topics appear and `sensor_combined` runs at ~100 Hz. See
[Verify on the Pi](#verify-on-the-pi-rpi5-telem2) for what is and isn't confirmed yet.

Start:

```bash
MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600
```

Stop:

```bash
pkill -f MicroXRCEAgent
```

Once a session is up, check for PX4 topics on the ROS2 side:

```bash
ros2 topic list | grep fmu
ros2 topic hz /fmu/out/vehicle_imu
```

A healthy startup log looks like this — `create_client` → `establish_session` →
`create_participant` → repeated `create_topic`/`create_subscriber`/`create_datareader`:

```
info | Root.cpp           | create_client      | create              | client_key: 0x00000001, session_id: 0x81
info | SessionManager.hpp | establish_session   | session established | client_key: 0x00000001, address: 1
info | ProxyClient.cpp    | create_participant  | participant created | client_key: 0x00000001, participant_id: 0x001(1)
info | ProxyClient.cpp    | create_topic        | topic created       | ...
```

If it just sits at `logger setup | verbose_level: 4` with nothing after — PX4 either isn't
configured to talk on that port yet, or the connection just isn't up right now. Wait ~15s
(PX4's client retries on its own cycle) before assuming something's wrong.

**Current known-good PX4 config** (query/set via the param scripts below if these ever look
different):

| Param | Value | Meaning |
|---|---|---|
| `UXRCE_DDS_CFG` | `102` | TELEM2 |
| `SER_TEL2_BAUD` | `921600` | matches the Agent's `-b` above |
| `MAV_0_CONFIG` | `101` | MAVLink on TELEM1 (telemetry radio to laptop QGC) |
| `SER_TEL1_BAUD` | `57600` | radio baud |
| `MAV_1_CONFIG` | `0` | disabled |
| `SYS_USB_AUTO` | `2` | MAVLink always on USB (was `0`, which made USB completely silent) |

**Reconnect behaviour:** after a Pixhawk reboot the PX4 client re-establishes the session with
an already-running Agent within ~10 s (seen twice on 2026-12-25). The case that needed an FMU
power-cycle was the *Agent* being stopped/restarted while PX4 stayed up.

### Verify on the Pi (RPi5 TELEM2)

> Status as of 2026-12-27. Ticked items were confirmed on the RPi5. Unticked
> items are still to check.

- [x] `/dev/ttyAMA0` is the UART actually wired to TELEM2 (the 40-pin header's
      GPIO14/15 UART, not another of the Pi 5's UARTs). Check with
      `ls -l /dev/ttyAMA* /dev/serial*`.
- [x] That UART is enabled in `/boot/firmware/config.txt`: `enable_uart=1` plus
      `dtoverlay=uart0`.
- [ ] No serial login console on that UART — the Pi's equivalent of the Jetson's
      `nvgetty` problem. Check `raspi-config` → Interface Options → Serial Port
      (login shell: No, hardware: Yes), that `/boot/firmware/cmdline.txt` has no
      `console=serial0`/`console=ttyAMA0`, and that
      `systemctl is-active serial-getty@ttyAMA0.service` says `inactive`.
- [x] Wiring: TELEM2 TX → Pi RX, TELEM2 RX → Pi TX, GND → GND (the pin order
      was backwards once on the Jetson). A jumper loopback across the Pi's
      TX/RX pins proves the Pi side on its own, as was done on the Jetson.
      On 2026-12-27 the Pi TX → Pixhawk RX wire was the fault: PX4 received 0 B/s
      while Pixhawk → Pi worked, and the session dropped twice. Rewiring fixed it.
- [x] 921600 baud is reliable on this UART: 100 Hz `sensor_combined`, max gap ~46 ms
      over 15+ min under full VIO load (2026-12-27).
- [ ] `mavlink-router.service` is installed and running on the Pi (UDP 14550 /
      TCP 5760) — the param and shell snippets below connect through it.
      As of 2026-12-27 its unit fails on a dependency and it points at
      `/dev/ttyACM0`. Either fix it or disable it (`sudo systemctl disable --now
      mavlink-router`); the laptop reaches PX4 over the TELEM1 radio instead.
- [x] `SYS_USB_AUTO` is now `2` (MAVLink always on USB). The DDS session on TELEM2
      stays up with it, so the old `0` setting (Appendix A §4.3) is no longer needed.

## PX4 param read/set over MAVLink (no QGroundControl needed)

Useful for checking/fixing config from the Pi directly. **Gotcha:** MAVLink's
`PARAM_SET`/`PARAM_VALUE` carry INT32 params bit-reinterpreted as float32, not as a plain
float cast — the helpers below handle that correctly; don't skip it if writing your own.

```python
from pymavlink import mavutil
import time, struct

m = mavutil.mavlink_connection('tcp:127.0.0.1:5760')
m.wait_heartbeat(timeout=10)

def read_int(name):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    deadline = time.time() + 8
    while time.time() < deadline:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
        if msg and msg.param_id.rstrip('\x00') == name:
            return struct.unpack('<i', struct.pack('<f', msg.param_value))[0]
    return None

def set_int(name, value):
    fbits = struct.unpack('<f', struct.pack('<i', value))[0]
    m.mav.param_set_send(m.target_system, m.target_component, name.encode(), fbits,
                          mavutil.mavlink.MAV_PARAM_TYPE_INT32)
    deadline = time.time() + 8
    while time.time() < deadline:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
        if msg and msg.param_id.rstrip('\x00') == name:
            return struct.unpack('<i', struct.pack('<f', msg.param_value))[0]
    return None

print(read_int("UXRCE_DDS_CFG"))
```

## PX4 MAVLink shell (NuttX console, no serial cable needed)

Runs PX4's own shell over the existing MAVLink link — same thing QGroundControl's "MAVLink
Console" widget uses. Good for `dmesg`, `uxrce_dds_client status`, restarting modules, etc.
without needing a second physical connection.

```python
from pymavlink import mavutil
import time

m = mavutil.mavlink_connection('tcp:127.0.0.1:5760')
m.wait_heartbeat(timeout=10)

def shell_cmd(cmd, read_time=3):
    data = (cmd + "\n").encode()
    padded = list(data) + [0] * (70 - len(data))
    m.mav.serial_control_send(
        mavutil.mavlink.SERIAL_CONTROL_DEV_SHELL,
        mavutil.mavlink.SERIAL_CONTROL_FLAG_EXCLUSIVE | mavutil.mavlink.SERIAL_CONTROL_FLAG_RESPOND,
        0, 0, len(data), padded)
    out = b""
    deadline = time.time() + read_time
    while time.time() < deadline:
        msg = m.recv_match(type='SERIAL_CONTROL', blocking=True, timeout=0.5)
        if msg:
            out += bytes(msg.data[:msg.count])
    return out.decode(errors='replace')

print(shell_cmd("uxrce_dds_client status"))
print(shell_cmd("dmesg"))                          # PX4's own boot log
print(shell_cmd("echo TEST > /dev/ttyS3"))          # raw write, bypasses the DDS client entirely
```

`dmesg` is the fastest way to confirm which physical port maps to which NuttX device on
**this specific board** — don't assume, grep for it:

```python
full = shell_cmd("dmesg", read_time=6)
for line in full.splitlines():
    if "uxrce" in line.lower():
        print(line)
# Confirmed on this board: TELEM2 -> /dev/ttyS3, TELEM3 -> /dev/ttyS1
```

## Known gotchas (things that cost real time to figure out)

- **TELEM port ≠ obvious `ttyS` number.** Don't assume — confirm via `dmesg` (above) every
  time you're unsure which physical connector maps to which NuttX device on this board.
- **A serial login console can claim the companion computer's UART.** On the Jetson this
  was `nvgetty` (found and disabled, Appendix A §4.3). On the Pi, check the
  [Verify on the Pi](#verify-on-the-pi-rpi5-telem2) list above.
- **A momentary successful `MicroXRCEAgent` session doesn't mean the physical connection is
  reliable.** Loose jumper wires can connect just long enough to establish a session and then
  drop. If it worked once and now doesn't, physically re-check the connector before assuming
  a config regression.
- **PX4 needs a reboot** for `UXRCE_DDS_CFG`/`SER_TEL2_BAUD`-style params to take effect —
  these bind at module startup, not live.
