# Generic soccer with configurable floor sensors

Open `GenericTCSSoccer.ino` for an Arduino Mega 2560. Edit `RobotConfig.h` in this folder before uploading.

- Set `FLOOR_USE_TCS34725` to `true` for TCS34725 or `false` for APDS9960.
- The editable TCA channel defaults are CH0 front, CH1 back, CH2 left and CH3 right.
- The default motor pins follow the current `TCS Soccer/MegaTCSSoccer` sketch. Saved EEPROM motor directions take precedence.
- The IR receiver defaults are A0, A2, A4, A6, A8, A10, A12 and A14 in an evenly spaced clockwise ring. Edit `IR_PINS` if the physical order differs. This sketch requires conditioned analog receivers.

The green floor calibration is saved with the sensor type and channel assignment. Changing either causes a new calibration at startup. Keep the robot over green and still, with the ball away. Run with wheels lifted first and verify each floor position and motor direction. The original Generic Robot sketch and hardware tests keep their own configurations.

## IR visualiser

Upload `IRRingTest/IRRingTest.ino` to the Mega for the visualiser. The test keeps motor outputs LOW and streams the analog IR readings. Edit `IRRingTest/RobotConfig.h` to match the IR pins and motor pins in the main sketch's `RobotConfig.h`.

Close Serial Monitor, install the dependency with `python -m pip install pyserial`, then run `python ring_visualiser.py`. Choose or enter the COM port and click Connect. Keep the ball away during the three-second startup calibration. Use the calibration button to capture ambient again.

The visualiser shows a confirmed ball direction when the test reports detection. When a short pulse reaches the threshold before detection is confirmed, it shows a briefly held **Estimate**. This estimate is a display aid and does not change the soccer sketch's detection logic. The visualiser's `ESTIMATE_THRESHOLD` defaults to 8 and should match `IR_ACQUIRE_COUNTS` in the test config.

The IR test and soccer sketch hold brief signal peaks for up to 150 ms and use starting acquire/keep thresholds of 8/5 counts. In one stationary 50 cm IR-test trial, 116 of 123 readings confirmed the ball and 0 of 16 ball-away readings detected it. Recheck under field lighting and from every direction. The main sketch requires its own IR ambient calibration, which is saved in EEPROM.
