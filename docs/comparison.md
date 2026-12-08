# Live A/B profiling

Use separate `Release-A` and `Release-B` runs at 80 MHz. Both presets select
provisional compass calibration 04. Inputs are real live measurements, not the
same recorded window; keep handling and conditions comparable.

After 10 seconds of uninterrupted TRACKING, firmware automatically measures the
next 10 seconds and prints one `PROFILE` summary per boot. No P command, replay
buffer, energy calculation or special GNSS fix is needed. Calibration/alignment,
sleep, unreliable heading or a rejected compass sample restart the unfinished
measurement. Keep the assembly roughly level and away from magnetic interference.

- B: RESET, rest for startup bias, then lift away from surfaces; do not press Enter.
- A: RESET, rest, then lift and point POTI north. Press Enter once to establish
  A's manual heading reference. No GPS fix is needed to measure heading processing;
  the separate home capture may remain waiting for GNSS.
- Hold normally until `PROFILE,A,...` or `PROFILE,B,...` appears, about 20 seconds
  after valid tracking starts. Record each build in a fresh log. Reset to repeat.

The DWT counter brackets `north_imu` and (B only) `north_mag`. Sensor reads,
GNSS parsing, LEDs and UART printing are excluded. Normal interrupts remain
enabled, so their time and timing overhead are included. Counts and summed cycles
are reported separately for IMU and compass; A has zero compass calls.

```powershell
python tools/profile_analysis.py captures/profile-a-01.txt captures/profile-b-01.txt
```

The tool reports mean cycles per call and total processing milliseconds over the
recorded interval: `time = cycles / frequency`. Compare sample counts as well as
totals. This measures algorithm cost, not complete MCU utilization, angular
accuracy or power. The report's energy estimate will be a separate, explicitly
stated calculation; there is no automated energy model in this project.

This follows LAB11's DWT/Release method and the kickoff slide's processing-only
boundary. Navigation, IMU bias reuse, A's continuous standby tracking and B's STOP2
behaviour remain unchanged. Earlier `PERF` and `WINDOW` captures are historical.
