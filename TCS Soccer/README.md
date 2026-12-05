# TCS34725 soccer for Arduino Mega

Open [MegaTCSSoccer.ino](MegaTCSSoccer/MegaTCSSoccer.ino) and select **Arduino Mega or Mega 2560** with **ATmega2560**. Install **Adafruit NeoPixel** in the Arduino IDE. The sketch uses Wire to read the TCS34725 and EEPROM for motor directions and green calibration.

## Wiring

Connect the TCA9548A at `0x70` to **D20 (SDA)** and **D21 (SCL)**. Connect one **TCS34725 at `0x29`** to each channel.

| Sensor | TCA9548A channel |
| --- | --- |
| Front | CH0 |
| Left | CH1 |
| Back | CH3 |
| Right | CH2 |

Follow the power and logic-level specifications for your breakout. The TCS34725 chip uses a 2.7–3.6 V supply. A suitable breakout or correctly configured TCA9548A level translation connects the sensor to the Mega I²C bus. [TCS34725 specifications](https://ams-osram.com/products/sensor-solutions/ambient-light-color-spectral-proximity-sensors/ams-tcs34725-color-sensor) · [TCA9548A datasheet](https://www.ti.com/lit/ds/symlink/tca9548a.pdf)

| Motor | Input A | Input B |
| --- | --- | --- |
| Front left | D2 | D3 |
| Front right | D4 | D5 |
| Back left | D6 | D7 |
| Back right | D8 | D9 |

Keep motor power off during upload and reset. These pins are also used by [MegaTCSMotorTest](MegaTCSMotorTest/MegaTCSMotorTest.ino). Motor directions saved in EEPROM are retained; check each wheel with the robot raised after rewiring.

HiTechnic IR (`0x08`) and MPU (`0x68`) connect to the main I²C rails. The ground NeoPixel strip uses **D15**.

## Startup and sensor check

Serial Monitor: **115200 baud**, **New Line**. Startup reports each TCS channel, green calibration, HiTechnic IR and MPU I²C response, and gyro calibration status. During AUTO, the IR report includes direction, derived strength, all five detector values, yaw, gyro status, and errors. Live TCS reports cycle through one sensor every 250 ms, showing R, G, B, clear and GREEN/LINE status; NO DATA indicates an unavailable or stale reading. The NeoPixel is configured but has no status feedback. In MANUAL the TCS reports continue; IR and yaw reports resume in AUTO.

1. On the first run, place all four sensors over green. The sketch calibrates green and saves the references in EEPROM. On later starts it loads valid stored references and skips green calibration. Keep the robot still while the gyro calibrates at each startup.
2. AUTO begins after all four TCS sensors provide fresh readings. It pauses the drive if any reading drops out. The serial monitor says whether green values were loaded or newly calibrated.
3. To replace the saved green values, place all four sensors over green, send `g` through Serial Monitor at **115200 baud** with **New Line**, then send `a` to resume AUTO. Calibration is saved only when all four sensors succeed. Send `s` and then `l` to inspect `GREEN` over turf and `LINE` over tape.

If the robot stalls when IR direction is 5, send `f` with the wheels raised. It commands pure forward (`vy=255`, `vx=0`, no gyro correction) for 700 ms, then stops and stays in MANUAL until `a`. If this test does not move the robot forward, check the saved motor directions with `p` and test each wheel with `t1f` through `t4f`; `d1` through `d4` flip and save a wheel direction. The normal IR report includes `lineEvents` and `tcsWaitEvents` counts for each 200 ms period.

The sensors integrate in parallel at **9.6 ms** integration time, plus sensor overhead. The sketch schedules mux reads one at a time and reads status and RGBC in a single I²C transaction. Measure detection at the mounted height and intended speed. [TCS3472 timing and register reference](https://cdn-shop.adafruit.com/datasheets/TCS34725.pdf)

The initial gain is **1×**. If the readings clip at the top of the range, adjust `TCS_LIGHT_BRIGHTNESS` or your breakout’s illumination. If the readings are too dim, `TCS_GAIN = 0x01` selects **4×**. Recalibrate over green after changing the lighting, height or gain.

Ball following samples IR every 20 ms and needs two valid readings to confirm the ball. It keeps a wider center deadzone against direction 4/5/6 noise. Active FOLLOW, line escape, and backward search use full available PWM (255), with no speed ramp. The forward/sideways ratio still changes with ball position, so individual wheel PWM values can differ during strafing or heading correction. One missed IR sample is tolerated; a confirmed loss holds the last drive vector during the 120 ms grace period. After that the robot reverses diagonally away from the last ball side until IR finds the ball again. A 2° gyro deadband avoids tiny heading corrections. The IR report includes `vx`, `vy`, `w` (turn correction), and `yaw`. Missing TCS data and five failed IR transactions still stop the motors; those safety stops are unchanged.

The gyro is now sampled at 100 Hz, leaving I²C time for the TCS and IR sensors. Failed MPU reads are discarded; they no longer look like a real zero-rate sample. The serial report shows `gyro=OK/OFF` and cumulative `gyroErrors`. If fewer than 600 of the 800 calibration samples succeed, heading correction stays off while ball following continues; send `c` with the robot still to retry calibration, then `a` for AUTO. Repeated `gyroErrors`, `tcsWaitEvents`, or a rapidly changing `w` value during `FOLLOW dir=5` identify different causes of continued jitter.

The green color tolerance is **0.05**. A reading at least **1.50×** as bright as its green calibration is also treated as a line. Check `l` over several green and white spots with the motors stopped: green should have `distance <= 0.05` and `C/green < 1.50`; white should exceed one of these limits. Recalibrate with `g` after changing sensor height, lighting, gain, or the field surface. The saved values include a checksum and sensor channel/settings markers, so incompatible or damaged EEPROM data triggers a fresh calibration.

Other Serial commands carry over from the Mega OG sketch. [Mega motor and gyro commands](../OG%20test%20Mega/README.md#optional-serial-commands)
