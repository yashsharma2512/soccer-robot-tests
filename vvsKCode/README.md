# vvsK Code

Open [vvsKCode.ino](vvsKCode.ino) in Arduino IDE. Select **Arduino Mega or Mega 2560** with **ATmega2560** and install **Adafruit NeoPixel**. The sketch follows the ball with six analog IR receivers, searches when the ball disappears, holds MPU heading, and uses APDS readings to escape the boundary.

| Wheel | Input A | Input B |
| --- | --- | --- |
| Front left (FL) | D7 | D9 |
| Front right (FR) | D2 | D4 |
| Rear left (RL) | D3 | D5 |
| Rear right (RR) | D8 | D10 |

Rear left is called `BL` and rear right `BR` in the sketch. It loads the Mega's saved motor directions and defaults to reversing rear left when no direction settings are stored.

Use **D20 SDA** and **D21 SCL**. The MPU at `0x68` connects to the main bus. The TCA9548A at `0x70` has APDS9960 sensors at `0x39` on **CH3 front, CH2 left, CH1 back, CH0 right**. The sketch accepts APDS IDs `0xAB`, `0x9C`, `0x9E` and `0xA8`. The white ground strip uses **D15**.

Connect the six analog receiver outputs to **A0, A2, A4, A6, A8, A10**, in order from far left to far right as viewed by the robot. Each input needs a conditioned signal voltage in the Mega ADC range and a common ground. For a pulsed ball, use receiver outputs that provide the detected signal level, such as an envelope output. The sketch subtracts an ambient baseline and estimates the direction from the strongest receiver and its neighbours. Set `IR_HIGHER_WITH_BALL` to `false` if the raw readings fall when the ball approaches. The starting detection thresholds are 24 counts to acquire and 14 to hold, after ambient and noise subtraction. [Mega pinout](https://docs.arduino.cc/static/edb006e0a180e80b9ea9cf8b4859dcd4/A000067-full-pinout.pdf) · [Photodiode signal conditioning](https://www.ti.com/content/dam/videos/external-videos/en-us/8/3816841626001/6257764527001.mp4/subassets/how-to-design-analog-front-end-in-vitro-diagnostic-applications-presentation.pdf#page=7)

Keep the robot still with the ball out of view at startup. On the first run, put all four floor sensors over green. The sketch gives you three seconds before sampling and saves the four references in EEPROM after a successful calibration. Later boots load those references. The gyro and IR ambient calibration still run at startup. AUTO waits for fresh readings from all four floor sensors and the IR sampler.

The [MPU drive test](../test/vvsKMotorMPUTest/) and main sketch share green calibration and heading on the same Mega. Both sketch folders include their own copy of `VvskFloor.h` so either folder can be opened directly in Arduino IDE. The drive test also requires **MPU6050_light**. Its automatic drive escapes away from the floor sensor that sees a boundary, then resumes heading drive on green. Missing or stale floor readings pause automatic movement. Single-wheel and timed manual pulses remain available for bench testing.

In either sketch, send `s`, turn the powered robot to the desired heading, then send `h` to save it. Send `v` to sample and save green or `l` to inspect each sensor. Resume with `a` in the main sketch or `g` in the drive test. The saved angle is an offset from the facing at boot. Start from the same physical orientation to repeat a field heading, since the MPU cannot sense rotation while powered off.

Use Serial Monitor at **115200 baud** with **New Line**. Send `s` to stop and `i` to check IR readings as raw ADC counts and baseline-corrected signal. Move the ball from left to right and check that the estimated position moves from about 5000 toward 0. Send `k` to recalibrate IR ambient with the ball away, `l` to see APDS readings, `g` to recalibrate green, or `a` to resume play. Wheel tests are `t1f` through `t4f` for FL, FR, RL and RR, and `t1r` through `t4r` for reverse.
