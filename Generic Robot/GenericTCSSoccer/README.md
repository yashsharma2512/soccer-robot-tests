# Generic soccer with configurable floor sensors

Open `GenericTCSSoccer.ino` for an Arduino Mega 2560. Edit `RobotConfig.h` in this folder before uploading.

- Set `FLOOR_USE_TCS34725` to `true` for TCS34725 or `false` for APDS9960.
- The editable TCA channel defaults are CH0 front, CH1 back, CH2 left and CH3 right.
- The default motor pins follow the current `TCS Soccer/MegaTCSSoccer` sketch. Saved EEPROM motor directions take precedence.
- The IR receiver defaults are inherited from Generic Robot, A0–A8 in an evenly spaced clockwise ring. Edit `IR_PINS` to match the actual conditioned analog receiver ring before using ball following. This sketch requires analog receivers.

The green floor calibration is saved with the sensor type and channel assignment. Changing either causes a new calibration at startup. Keep the robot over green and still, with the ball away. Run with wheels lifted first and verify each floor position and motor direction. The original Generic Robot sketch and hardware tests keep their own configurations.
