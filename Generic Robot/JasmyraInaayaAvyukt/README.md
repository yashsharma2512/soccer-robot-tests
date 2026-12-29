# JasmyraInaayaAvyukt

Open JasmyraInaayaAvyukt.ino in Arduino IDE with RobotConfig.h and VvskFloor.h in the same folder. Select Arduino Mega 2560 and install Adafruit NeoPixel.

Motor pins, ring inputs, and IR thresholds are in RobotConfig.h. Floor mux channels are in VvskFloor.h, in front, left, back, right order. The ring inputs are evenly spaced from the front clockwise.

The hardware test folder contains standalone motor, APDS, MPU and IR tests plus a Python ring visualiser. After editing RobotConfig.h, run python3 sync_config.py from this folder to copy settings to the test sketches.

Serial Monitor runs at 115200 baud with New Line. Send cal for calibration mode, c for gyro, g for green, k for IR ambient, h to save the heading, a for normal AUTO, n for ball following without floor detection, and s to stop. The n mode permits the robot to cross the field boundary. Saved calibrations load from EEPROM on later starts. The heading is relative to the startup facing.

The visualiser requires pyserial and Tkinter. Upload IRRingTest, close Serial Monitor, run python3 "hardware test/ring_visualiser.py", select the port and connect. Keep the ball away while ambient calibration runs.
