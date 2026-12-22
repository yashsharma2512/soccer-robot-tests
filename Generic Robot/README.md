# Generic Mega soccer robot

Install Arduino Mega board support and Adafruit NeoPixel. MPUHeadingTest also needs MPU6050_light.

Edit `GenericAPDSSoccer/RobotConfig.h` for motor pins and the ring. Receiver entries must be evenly spaced, starting at the front and continuing clockwise. Each is a conditioned analog output. The default is A0–A8, nine receivers.

Run `python3 sync_config.py` from this folder after editing the config. The Arduino sketches are under `hardware test`. Each test folder has its own copy because Arduino builds sketches separately. Open and upload the `.ino` in the desired folder.

- `MotorTest` uses Serial Monitor at 115200 baud with New Line. Lift the wheels. Commands 1–4 pulse FL, FR, BL, BR forward, 5–8 reverse. w/b move forward/back, a/d strafe, q/e turn. Each pulse is 500 ms at PWM 100. Send s to stop or p for saved motor directions.
- `APDSTest` scans mux channels 0–7. Open Serial Monitor at 115200 baud. Send b with sensors uncovered to capture a baseline, then cover one sensor and watch the Change column. Send r to rescan.
- `MPUHeadingTest` prints relative gyro yaw. Keep the robot still during startup. Send z to zero. Gyro yaw drifts and does not measure absolute field heading.
- `IRRingTest` calibrates ambient after a 3-second wait. Keep the ball away. It prints `RING,detected,angle,pin:raw:signal,...` at 115200 baud. Send k to recalibrate with the ball away.

For the visualiser, upload IRRingTest and close Arduino Serial Monitor so the port is free. Install pyserial with `python3 -m pip install pyserial`. On Linux, install your distribution's `python3-tk` package if Tkinter is missing. Run `python3 "hardware test/ring_visualiser.py"`, choose the serial port, and click Connect. Use Refresh after connecting a board. You can also type a port into the selector. Opening a serial port may reset the Mega, so leave the ball away while calibration runs.

The soccer sketch uses the four APDS sensors through the TCA9548A and its existing saved green and heading settings. Sensor channel assignments are in `GenericAPDSSoccer/VvskFloor.h`.


The main soccer sketch loads saved green, gyro bias, IR ambient, and heading from Mega EEPROM at startup. If green, gyro, or IR calibration is missing, it calibrates that item at startup. Keep the robot still, all four floor sensors over green, and the ball away on the first run. IR calibration waits three seconds before sampling. AUTO starts after required sensor readings are ready.

Serial Monitor uses 115200 baud and New Line. Send cal to stop and enter calibration mode, then c for gyro while still, g for green with all sensors over the field, k for IR ambient with the ball away, or h to save the current heading. Send a to resume. Calibration commands also work directly. Saved IR settings are invalidated when receiver pins, count, or signal polarity changes. Saved motor directions use EEPROM as before.

The gyro heading is relative to the startup orientation. For repeatable heading across a reset, start from the same physical facing. Saved gyro bias and IR ambient can drift with temperature or lighting, so use the calibration commands again when conditions change.

For a ball-following test without floor detection, send n. The robot can move across the boundary in this mode. Send s to stop or a to restore normal AUTO with floor detection. Reset also restores floor detection. Gyro and IR calibration and fresh IR readings are still required.
