# TCS34725 soccer for Arduino Mega

Open [MegaTCSSoccer.ino](MegaTCSSoccer/MegaTCSSoccer.ino) and select **Arduino Mega or Mega 2560** with **ATmega2560**. Install **Adafruit NeoPixel** in the Arduino IDE. The sketch uses Wire to read the TCS34725 and EEPROM for the motor direction settings.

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
| Front left | D9 | D7 |
| Front right | D5 | D6 |
| Back left | D11 | D13 |
| Back right | D10 | D12 |

Keep motor power off during upload and reset. The Mega bootloader can pulse D13. [Arduino bootloader source](https://github.com/arduino/ArduinoCore-avr/blob/master/bootloaders/stk500v2/stk500boot.c)

HiTechnic IR (`0x08`) and MPU (`0x68`) connect to the main I²C rails. The ground NeoPixel strip uses **D15**.

## Startup and sensor check

1. Place all four sensors over green and keep the robot still at startup. The sketch captures green and calibrates the gyro automatically.
2. AUTO begins when all four sensors have valid green references and recent readings. It pauses the drive if any of the four readings drops out.
3. For a stationary check, send `s` through Serial Monitor at **115200 baud** with **New Line**. Send `l` to read all four sensors. Compare `GREEN` over turf and `LINE` over the actual tape. The output also shows `C/green` (clear brightness relative to calibration), `distance` (normalized color distance), and `SATURATED` when a channel clips. Send `g` to recalibrate over green, then `a` to resume AUTO.

If the robot stalls when IR direction is 5, send `f` with the wheels raised. It commands pure forward (`vy=170`, `vx=0`, no gyro correction) for 700 ms, then stops and stays in MANUAL until `a`. If this test does not move the robot forward, check the saved motor directions with `p` and test each wheel with `t1f` through `t4f`; `d1` through `d4` flip and save a wheel direction. The normal IR report now includes `lineEvents` and `tcsWaitEvents` counts for each 200 ms period, so brief line or TCS interruptions appear even if the sampled state says `FOLLOW`.

The sensors integrate in parallel at **9.6 ms** integration time, plus sensor overhead. The sketch schedules mux reads one at a time and reads status and RGBC in a single I²C transaction. Measure detection at the mounted height and intended speed. [TCS3472 timing and register reference](https://cdn-shop.adafruit.com/datasheets/TCS34725.pdf)

The initial gain is **1×**. If the readings clip at the top of the range, adjust `TCS_LIGHT_BRIGHTNESS` or your breakout’s illumination. If the readings are too dim, `TCS_GAIN = 0x01` selects **4×**. Recalibrate over green after changing the lighting, height or gain.

Ball following keeps the ESP32 Wi-Fi sketch's core algorithm: IR is sampled every 20 ms, two valid readings confirm the ball, and forward drive falls as the ball moves to either side. This TCS version uses a wider center deadzone and ramps the FOLLOW forward/sideways command over roughly 140 ms, so direction 4/5/6 noise does not keep jerking the wheels when the ball is ahead. A 2° gyro deadband avoids tiny heading corrections. One missed IR sample is tolerated; a confirmed loss keeps 80% of the last forward command during the 120 ms grace period instead of braking to zero. The IR report includes actual `vx`, `vy`, `w` (turn correction), and `yaw`, so a smooth `f` test can be compared with AUTO. After the grace period the robot keeps reversing diagonally away from the ball's last seen side, without turning or sweeping, until IR sees the ball again. TCS line escape overrides this movement immediately, missing TCS data stops the motors, and five failed IR transactions stop the motors until communication recovers. Steering alone cannot guarantee that the robot will miss its own goal; test the actual field geometry and line sensors.

The gyro is now sampled at 100 Hz, leaving I²C time for the TCS and IR sensors. Failed MPU reads are discarded; they no longer look like a real zero-rate sample. The serial report shows `gyro=OK/OFF` and cumulative `gyroErrors`. If fewer than 600 of the 800 calibration samples succeed, heading correction stays off while ball following continues; send `c` with the robot still to retry calibration, then `a` for AUTO. Repeated `gyroErrors`, `tcsWaitEvents`, or a rapidly changing `w` value during `FOLLOW dir=5` identify different causes of continued jitter.

The green color tolerance is now **0.05** (previously 0.08). A reading at least **1.50×** as bright as its green calibration is also treated as a line. Check `l` over several green and white spots with the motors stopped: green should have `distance <= 0.05` and `C/green < 1.50`; white should exceed one of these limits. If ordinary green triggers `LINE`, tune these constants from your readings instead of increasing sensor gain blindly.

Other Serial commands carry over from the Mega OG sketch. [Mega motor and gyro commands](../OG%20test%20Mega/README.md#optional-serial-commands)
