# Compass recalibration after moving the module

The module was moved without rotation: keep `--mag-axes=y,x,-z`. Use the final
rigid mounting, with cables fixed, away from nearby metal. Calibration cannot
correct a later change in position/orientation or external magnetic interference.
No GNSS fix is needed; the calibration can be done indoors away from interference.

Build/flash B first (`FIND_HOME_GYRO_ONLY=OFF`). Record two separate sets:

```powershell
python tools/sensor_capture.py --port COM3 --seconds 0 --log captures/mag-minmax-fit-01.txt
python tools/sensor_capture.py --port COM3 --seconds 0 --log captures/mag-minmax-check-01.txt
```

Run one command at a time. RESET after opening it. Slowly rotate the entire
assembly for 60-90 seconds, presenting each of its six faces upward and including
all intermediate orientations. Cover all three axes to calibrate the tilt-compensated compass. Ctrl+C ends the capture. Repeat in a different
order for validation; do not alter the mounting between the two recordings.

```powershell
python tools/mag_calibration.py captures/mag-minmax-fit-01.txt --validation captures/mag-minmax-check-01.txt --output calibration/mag-ellipsoid-v1.json --report captures/mag-ellipsoid-v1
```

This fits an ellipsoid to the raw XYZ samples: its centre gives the offset and
a symmetric matrix corrects axis scales and cross-axis distortion. A separate
recording validates coverage and field consistency. Acceptance requires RMS error
<=5%, 95th-percentile error <=10%, maximum error <=20%, and broad 3D coverage.
No samples are silently discarded. These checks do not establish heading accuracy.

The physical model is documented in [NXP AN5019, section 6](https://www.nxp.com/docs/en/application-note/AN5019.pdf).
Our normalized least-squares implementation follows that ellipsoid model; it is
not copied NXP code or their exact solver. The fitting runs only on the laptop;
the STM32 applies the resulting offset and 3x3 matrix.
If checks fail, inspect captures rather than loosening limits blindly.

After inspecting a passing result, select the same file for firmware and viewer:

```powershell
cmake --preset Debug -DFIND_HOME_GYRO_ONLY=OFF "-DFIND_HOME_MAG_CALIBRATION=calibration/mag-ellipsoid-v1.json"
cmake --build --preset Debug
python tools/imu_viewer.py --port COM3 --compass --accel-cal calibration/imu_accel.json --mag-cal calibration/mag-ellipsoid-v1.json --mag-axes=y,x,-z --log captures/tilt-validation-01.txt
```

Flash between building and starting the viewer. RESET, rest level for 3 seconds,
then perform slow turns, including gentle tilt, and compare compass/gyro/fused curves. Check sleep/
wake without another bias measurement, then repeat the short outdoor home test.
The older matrix calibration is still selected until the new file is measured.

Historical data is preserved: `calibration/mag.json` was fitted by the earlier
ellipsoid tool from v5 and validated against the original v6, with 3.76% validation
RMS. Original v6 raw data was accidentally overwritten; its original hash and
statistics remain in JSON/reports, but the replacement raw file cannot reproduce
those results. The new mounting requires new data regardless of the old fit.

A fixed mounting tilt is separate from this fit. It does not change vector
length, so it does not explain failed field-magnitude validation. The signed-axis
mapping assumes parallel compass/shield planes; arbitrary mounting tilt requires
a measured rotation matrix or parallel remounting before heading validation.

Current moved-mount recordings: pair 01 yields 14.1% training / 17.5% independent
validation RMS with the restored ellipsoid fitter and is rejected. Pair 02 fails
the fitted-field plausibility check. Reports are in `captures/mag-ellipsoid-01/`
and `captures/mag-ellipsoid-02/`; the existing firmware coefficients are unchanged.

For the current demo trial, `mag-ellipsoid-04-provisional.json` contains fit 04.
Training RMS is 1.97%; independent validation RMS is 8.42% and failed the original
limits. It is explicitly provisional, not validated. Debug B selects this file
with `FIND_HOME_ALLOW_PROVISIONAL_CALIBRATION=ON`. The viewer must select the same
JSON. Firmware magnetic rejection limits remain unchanged; verify a slow full
turn, return to the initial direction, and gentle tilt before outdoor use.
