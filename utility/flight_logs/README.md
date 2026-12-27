# Flight-log tools

- `logdl.py` — download PX4 `.ulg` logs over MAVLink (USB or telemetry radio).
- `flight_analyze.py` — per-attempt summary: takeoff, motor balance / CG, thrust, attitude,
  vibration, battery, VIO fusion.
- `ulog_timeseries.py` — second-by-second view of a takeoff attempt.
- `logs/<date>/` — logs kept for reference.

How to use them: [`../../Docs/flight-log-analysis.md`](../../Docs/flight-log-analysis.md).
