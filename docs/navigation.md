# Operation

After RESET, rest the board approximately level on a nonmetallic support for
about 3 seconds. It measures stationary gyro bias once (2 s, at least 100 samples).
The red X means no home; check that the viewer's IMU calibration reaches 2/2 s.
Later sleep/wake cycles reuse this bias; a fresh power-up/reset measures it again.

Outside with a good GNSS fix, stand still and press Enter. Remain stationary
while ten distinct fixes establish home. Z is shown for 3 seconds, then darkness.
Enter wakes navigation. B reacquires tilt orientation and compass heading without
repeating bias measurement; hold roughly level briefly, without putting it down.
A starts from manually established true north at first Enter and keeps integrating
through dark standby, including tilted carrying. Enter pauses
navigation again. Home and bias survive sleep in RAM, but not RESET/power loss.

| LEDs | Meaning |
| --- | --- |
| Steady red X | No saved home |
| Blinking yellow X / yellow progress | Waiting for good fixes / collecting home |
| Green Z for 3 s, then dark | Entering sleep/standby |
| Blinking red X | GNSS position unavailable, stale or below quality limits |
| Yellow X | Heading unavailable: tilt, reference/alignment or rejected compass |
| Green tip, red tail | Direction home; no distance colours |
| Green O | Arrival confirmed; heading can still be unavailable |

Keep components facing up and forward away from vertical. Quaternion orientation
and tilt compensation support ordinary handheld tilt. Magnetic interference can still produce an incorrect plausible
heading. Move away from metal, laptop and powerbank. B can sleep/wake to reacquire
heading; A needs a new manual-north session after lost gyro tracking.

Home/navigation require fresh GGA quality 1/2/4/5, >=6 satellites, HDOP <=2.5,
age <=2 s. Home uses ten distinct UTC epochs, >=600 ms apart, within 5 m of the
first sample and final mean. Bad fixes clear progress; outliers restart it; timeout
is 120 s. Arrival requires three new fixes within 5 m and clears beyond 8 m.
These are consistency checks, not guaranteed GNSS accuracy near home.

B powers down IMU sampling, suspends compass, disables peripheral clocks and
enters STOP2 with RAM retained. PH0 Enter wakes it; clocks/sensors are restored.
GNSS, ST-LINK and other board hardware remain powered. Detach the debugger for
STOP2 tests. A uses ordinary WFI idle between tracking/communication work and
never enters STOP2. Both keep GNSS powered; powerbank auto-shutdown may erase home.

Field check: save home, sleep, walk 30 m, wake, verify the arrow counter-rotates
as you turn and gently tilt, return, and note where O appears. Repeat sleep/wake and
confirm home is unchanged and the 2 s bias measurement does not repeat. Use a new
capture filename. Repeat this check after the simplification and recalibration;
older successful runs are historical data, not verification of this revision.
