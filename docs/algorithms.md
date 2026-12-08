# Algorithms and sources

The STM32 tracks orientation with a quaternion and uses a complementary heading
filter. There is no Kalman filter or online calibration solver.

1. **Gyro bias:** average each gyro channel during 2 seconds of stationary samples
   after reset. Reject movement/noisy windows. Store the three averages in RAM;
   re-reference and STOP2 preserve them. Only reset/power loss starts over.
2. **A, gyro heading:** subtract the three biases, map gyro axes to board axes,
   and integrate the resulting rotation into a normalized quaternion. Gravity
   supplies a small roll/pitch correction when acceleration is near 1 g; it cannot
   correct yaw. Extract yaw from the horizontal projection of board forward.
   Heading is clockwise from manually established true north at first Enter.
   A keeps tracking during dark standby. Residual gyro error accumulates; an
   inaccurate initial north reference adds a fixed error.
3. **B, compass fusion:** apply saved magnetic correction, transform sensor axes
   to board axes. The quaternion supplies up: project forward and magnetic field
   onto the horizontal plane, then calculate `atan2(field_left, field_forward)`.
   This compensates tilt. After initial alignment,
   propagate heading with gyro yaw changes, then add `alpha * wrap(compass-heading)`.
   `alpha = dt/(5 seconds+dt)` gives a gradual correction. Use the shortest angular
   error through north. Reject unreasonable field strength, upside-down/near-vertical forward poses
   and >30-degree disagreement. Brief fallback lasts up to 2 s before heading is unavailable.
4. **Navigation:** average accepted home coordinates. Convert nearby latitude and
   longitude differences into north/east metres; longitude scale includes
   `cos(latitude)`. Distance is `hypot(north,east)` and true bearing is
   `atan2(east,north)`. This local approximation is intended for short field walks,
   not long-distance/global navigation. Subtract bearing from device heading and
   select one of eight arrow sectors, with 3 degrees of hysteresis.

Frames: +X buttons toward POTI, +Y left, +Z out of the component side. IMU sensor
axes -> board `(Y,-X,Z)`; compass -> board `(Y,X,-Z)`. Heading/bearing are clockwise
from north; relative target is counterclockwise from board forward. B adds the
configured east-positive magnetic declination (default 0); A's manual reference
is true north so it adds none. Units are g, degrees/s, milliseconds and metres.

**Calibration:** accelerometer calibration uses six-pose per-axis offset/scale.
Compass calibration is an offline ellipsoid fit: estimate a centre (hard-iron
offset), then a symmetric 3x3 matrix that makes the ellipsoid spherical (soft-iron
correction). Normalized least squares estimates the ellipsoid; an eigendecomposition
provides its matrix square root. The STM32 only subtracts the offset and multiplies
by the saved matrix. A separate capture must pass coverage and field-error checks.
Free rotations do not establish absolute field strength or compass-to-board rotation.
All historical measured JSON files remain intact.

**Code origin:** platform setup is the course STM32/CubeMX template and ST HAL/CMSIS
(with original notices/licenses). Application code and Python tools are project
implementations, not verbatim copies of the references below. Equations and
method references do not mean their source code was copied.

- [NXP AN4248](https://www.nxp.com/docs/en/application-note/AN4248.pdf): tilt-compensated
  arctangent heading, section 5/equation 23 min/max offset, and section 7.2 wrapping
  and low-pass filtering of angles. We use our forward/left/up sign convention.
- [NXP AN5019, section 6](https://www.nxp.com/docs/en/application-note/AN5019.pdf):
  hard/soft-iron ellipsoid model and symmetric inverse correction. Our fitter uses
  a normalized linear least-squares solver rather than NXP's exact implementation.
- [ST STOP2 example](https://github.com/STMicroelectronics/STM32CubeL4/tree/master/Projects/NUCLEO-L476RG/Examples/PWR/PWR_STOP2): wake/clock restoration pattern,
  adapted for shield Enter rather than the Nucleo user button.
- Sensor register settings and identities: datasheet links in [hardware](hardware.md).

The Python development viewer also uses quaternion integration and optional
accelerometer gravity feedback. `--gyro-only` disables that feedback; `--no-bias`
disables bias subtraction. These options affect only the diagnostic estimate.
Firmware A/B headings come directly from FUSE, not this viewer. Startup initializes
tilt from gravity; later references retain bias and only reset orientation.
