# Find Home navigator

STM32 NUCLEO-L476RG + ETH PBL shield, LSM6DSV16BX IMU and HGLRC M100-5883
GNSS/QMC5883P compass. The STM32 runs navigation independently of the laptop.
Quaternion orientation tracks all three gyro axes; gravity correction stabilizes
roll/pitch and B uses tilt-compensated compass heading. The 3D viewer is a development tool.

## Build and flash

B (compass fusion) is the default. Use your existing VS Code Debug build/flash GUI:

```powershell
cmake --preset Debug -DFIND_HOME_GYRO_ONLY=OFF
cmake --build --preset Debug
```

For final outdoor/profiling captures, select `Release-B` or `Release-A` in VS Code.
Both presets explicitly select provisional calibration 04; see [test steps](docs/comparison.md).

For A (gyro only), change OFF to ON and rebuild/flash. A requires POTI facing
true north at the first Enter; it tracks rotation continuously even in standby.
The earlier standalone IMU/NORTH firmware modes have been removed.

After reset, rest the board on a level, nonmetallic support for about 3 seconds.
Gyro bias is measured once automatically and retained through sleep. Enter saves
home from ten good GNSS fixes, then Z for 3 seconds and darkness. Walk away;
Enter resumes navigation. Follow the green tip; red is its tail. Green O means
arrival within the provisional 5 m radius. RESET or loss of power erases home.
B uses STOP2; A continues tracking with its display off. See [operation](docs/navigation.md).

## Development viewer and capture

```powershell
conda activate find-home
python -m pip install -r tools/requirements.txt
python tools/imu_viewer.py --port COM3 --compass --accel-cal calibration/imu_accel.json --mag-cal calibration/mag.json --mag-axes=y,x,-z --log captures/session-new.txt
```

Close other COM3 monitors. RESET after opening the viewer to capture startup.
Use a new log filename. The viewer keeps the onboard heading curves, compass XYZ
plots, navigation readout and GNSS map. It also retains the earlier independent
Python 3D diagnostic: `--gyro-only`, `--no-bias`, or omitting `--accel-cal` change
that diagnostic only. Its quaternion estimate is separate from the onboard heading; FUSE/NAV show board results.
`--replay captures/session-new.txt` replaces `--port COM3`; `--demo` simulates IMU.
The `--compass` viewer option selects the combined 460800-baud protocol, including A.

For a plain capture: `python tools/sensor_capture.py --port COM3 --seconds 0 --log captures/sensors-new.txt`.
Calibration and measurements remain in `calibration/` and `captures/`; never delete
those to clean the source tree. [Recalibration](docs/compass_calibration.md) is
required after moving the compass. Its axis orientation is unchanged this time.

## Code and checks

Read [the short algorithm explanation and sources](docs/algorithms.md),
[wiring](docs/hardware.md), and [automatic live A/B profiling](docs/comparison.md).
`app.c` connects drivers, button, processing and telemetry. `heading.c` integrates
all three gyro axes with a quaternion; `north.c` adds compass correction; `navigator.c` saves home and calculates
its direction; `power.c` handles STOP2. HAL/CMSIS, startup, linker and CubeMX files
are the supplied platform support and are retained with their licenses.

There is one firmware smoke check and three small tooling checks:

```powershell
python -m pip install -r tests/requirements.txt
python tests/check_firmware.py
python -m unittest discover -s tests -q
```

The assignment requires a report written by you (1.5 pages plus half a page of
short C snippets), source code, and a video of at most 60 seconds. The kickoff
slides require A/B processing on the same input window and a complete-period
energy estimate. No report text is generated here.
