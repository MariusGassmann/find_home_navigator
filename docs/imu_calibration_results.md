# Preserved accelerometer calibration

Measured 17 November from `captures/six-poses.txt`: 8,999 samples over 148.733 s.
The capture hash, selected windows and original validation are preserved in
`calibration/imu_accel_report.json`; coefficients are `calibration/imu_accel.json`.
This is sensor-frame correction: `corrected = (raw_g - offset_g) * scale`.

| Axis | Offset [g] | Scale |
| --- | --- | --- |
| X | +0.010943 | 1.000705 |
| Y | -0.005445 | 0.998155 |
| Z | +0.052379 | 0.993573 |

The original axis-aligned ellipsoid fit accommodated imperfect poses. Its
within-capture magnitude RMS changed from 0.03638 g to 0.00201 g; this is consistency,
not independently measured absolute accuracy. Those coefficients remain in use.
The current replacement tool uses simple six-pose min/max calibration and will
not reproduce the old fit exactly. No new accelerometer calibration is required
just because the external compass moved. Gyro bias is a separate once-per-boot
stationary average and is not stored in these files.
