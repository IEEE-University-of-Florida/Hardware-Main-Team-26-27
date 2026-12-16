# OTOS calibration and validation

Record the firmware revision, board and sensor revision, mount height, surface, test date, and observer with the data. All results below are pending hardware measurements.

## Setup and capture

1. Confirm 3.3 V, ground, SDA and SCL, and pull-ups for the 100 kHz bus. Set the actual SDA and SCL GPIOs in **Hub hardware** under `idf.py menuconfig`. The OTOS address is `0x17`.
2. Measure the sensor's mounting offset from the robot origin. Set `HUB_OTOS_OFFSET_X_MM` positive forward, `HUB_OTOS_OFFSET_Y_MM` positive left, and `HUB_OTOS_OFFSET_YAW_MDEG` positive counterclockwise. Verify axes with a forward push, a leftward push, and a counterclockwise turn.
3. Start still and level. Each power-up checks the sensor, calibrates the IMU, writes the configured scalars and offset, and zeros tracking.
4. For calibration, enable `HUB_OTOS_CALIBRATION_PRINT` and choose `HUB_OTOS_LOG_INTERVAL` for the needed resolution. Capture records with the `OTOS_CAL,` marker from the UART0 console. Divide the integer position, angle, and rate fields by one million for SI units. A status value of zero indicates no defined warning or error on a healthy sample. Review nonzero values against the status bits before using those measurements. Disable calibration printing for a race-timing run.

## Scalar measurements

Start at `1000` for both scalar settings. Calibrate angular scale first. Rotate the chassis through multiple marked full turns in each direction on the race surface. Unwrap the recorded yaw across ±π and calculate `true rotation / reported rotation`. Average repeated runs and round the scalar times 1000 for `HUB_OTOS_ANGULAR_SCALAR_MILLI`. Reflash and verify both directions.

With the angular scalar applied, drive or push the robot along a measured 1 m straight path. Repeat in both directions. Calculate `true distance / reported distance`, average the ratios, and enter the rounded scalar times 1000 for `HUB_OTOS_LINEAR_SCALAR_MILLI`. Repeat the runs after reflashing.

| Calibration | Direction and count | Ground truth | OTOS reading | Applied setting | Verification |
| --- | --- | --- | --- | --- | --- |
| Angular scalar | TODO | TODO | TODO | TODO | TODO |
| Linear scalar | TODO | TODO | TODO | TODO | TODO |

## 1 m square, five runs

Mark four 1 m sides and a start heading. Traverse all four sides and return to that heading. Stop at the marker and record final XY error, yaw error, elapsed time, and tracking warnings. Repeat with the same firmware and mounting setup.

| Run | Lateral and forward error | Position error norm | Yaw error | Time | Warnings |
| --- | --- | --- | --- | --- | --- |
| 1 | TODO | TODO | TODO | TODO | TODO |
| 2 | TODO | TODO | TODO | TODO | TODO |
| 3 | TODO | TODO | TODO | TODO | TODO |
| 4 | TODO | TODO | TODO | TODO | TODO |
| 5 | TODO | TODO | TODO | TODO | TODO |

## Three-lap drift and USB debug rate

Use a marked reference position and heading on the actual course. Run three laps within the competition's 180-second window with no USB cable attached. Compare each crossing with the reference, then record final XY and yaw drift. Capture sensor timestamps and validity without introducing a host dependency. A separate debug run can capture a ROS bag and measure `/odom` with `ros2 topic hz /odom`. Plug and unplug USB during a debug run and verify the onboard consumer continues receiving current samples.

| Check | Setup or target | Observed result | Evidence |
| --- | --- | --- | --- |
| Three-lap drift | Three laps within 180 seconds, USB disconnected | TODO | TODO |
| `/odom` rate | Configured sensor rate, 50 Hz by default, USB connected | TODO | TODO |
| USB disconnect and reconnect | Onboard queue keeps updating during debug disconnect and reconnect | TODO | TODO |
