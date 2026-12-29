# vvsK Mega soccer robot

Open vvsKCode.ino in Arduino IDE. Select Arduino Mega 2560 and install Adafruit NeoPixel. The MPU heading test requires MPU6050_light.

RobotConfig.h contains motor pins and six front-arc IR receiver pins in left-to-right order, with angle estimates -75, -45, -15, 15, 45 and 75 degrees. The angles are initial estimates and should be checked against the physical mounting. IR inputs use conditioned analog receiver outputs. The current thresholds remain 24 to acquire and 14 to keep tracking. The updated code holds brief IR pulses and requires confirmation before changing ball-detection state.

The floor APDS9960 sensors connect through a TCA9548A at 0x70. The order is front CH3, left CH2, back CH1, right CH0. The MPU uses SDA 20 and SCL 21. The NeoPixel floor light is on D15.

Green, IR ambient, gyro bias and relative heading are stored in Mega EEPROM. On boot the main code loads valid values and calibrates missing values. On a first boot keep the ball away, the robot still, and all floor sensors over green. A new IR pin list or polarity requires new IR calibration. The IR and gyro can need recalibration when lighting or temperature changes.

Serial Monitor runs at 115200 baud with New Line. Send cal to stop and show calibration commands, c for gyro, g for green, k for IR ambient, h to save heading, and a for normal AUTO. Heading is relative to the startup facing, so use the same facing after a reset. Send n for ball-following without floor detection and s to stop. The robot can cross the boundary in n mode. Send i for IR readings, l for floor readings, d1 to d4 to flip and save a motor direction, and t1f to t4f or t1r to t4r for individual wheel pulses.

The hardware test folder includes MotorTest, APDSTest, MPUHeadingTest, IRRingTest and ring_visualiser.py. Upload each sketch from its own folder. After changing RobotConfig.h, run python3 sync_config.py from the vvsKCode folder to copy the settings into the tests. The standalone IR test calibrates its background at startup and reports live values; it does not save its calibration into the main sketch.

For the visualiser install pyserial, upload IRRingTest, and close Arduino Serial Monitor. Run python3 "hardware test/ring_visualiser.py", choose the port and connect. Opening the port can reset the Mega, so keep the ball away during calibration. Tkinter is required.
