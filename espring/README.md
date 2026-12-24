# ESPRing soccer

Open `espring.ino` in Arduino IDE with `IrRing.h` in the same folder. Select **ESP32 Dev Module** for the classic ESP32-WROOM-32. The sketch uses Arduino-ESP32 3.x and Adafruit NeoPixel.

## Separate sensor tests

Both tests are inside this `espring` folder. Open and upload one test sketch at a time with **ESP32 Dev Module** selected. Each test sets FL 25/26, FR 16/17, BL 27/14 and BR 18/19 LOW when it starts. Keep motor power off during uploading and reset.

| Test | Arduino sketch | View readings |
| --- | --- | --- |
| Six front IR sensors | [IRFrontTest.ino](IRFrontTest/IRFrontTest.ino) | Run `ir_visualiser.py` in this folder and select the COM port |
| APDS9960 through TCA9548A | [APDSTCATest.ino](APDSTCATest/APDSTCATest.ino) | Serial Monitor at 115200 baud |

For the IR test, keep `IRFrontTest/IrRing.h` beside its sketch. The test uses the same front receiver settings as the soccer sketch. Keep the ball away during its three-second startup countdown and ambient capture. The Python window shows `IR_TEST`. Its calibration button or Serial command `k` repeats the capture.

For the APDS/TCA test, connect SDA to GPIO21, SCL to GPIO22 and share GND. The TCA address defaults to `0x70`, editable at the top of the test. It checks the mux readback, scans CH0–CH7 for APDS devices at `0x39`, accepts the robot's `0x9E` IDs, and prints Clear/Red/Green/Blue values and read/saturation errors. The channel labels are CH3 front, CH2 left, CH1 back and CH0 right. Send `r` to rescan after a wiring change. Move each sensor over green and white under consistent illumination and compare its readings.

## Wiring

The six IR receivers cover the front of the robot. Connect them in order from the robot's far right to its far left.

| Receiver | ESP32 analog input |
| --- | --- |
| 1 — Far right | GPIO33 |
| 2 — Right | GPIO32 |
| 3 — Centre right | GPIO35 |
| 4 — Centre left | GPIO34 |
| 5 — Left | SN (GPIO39) |
| 6 — Far left | SP (GPIO36) |

The starting bearing estimates are +75°, +45°, +15°, −15°, −45° and −75°. Edit `anglesDegrees` in `IrRing.h` to match the mounting angles, using positive angles for right and negative angles for left, within ±90°. The middle pair together represents straight ahead. The direction estimate combines the strongest receiver with its immediate neighbours.

Connect the receiver ground to ESP32 GND. Each input needs a conditioned analog signal within 0–3.3 V. For a pulsed ball, the receiver circuit should output a voltage proportional to the received pulse strength. The sketch measures that voltage. Check the raw values with a ball close to each receiver. If they go down, set `higherWithBall` to `false` in `IrRing.h`.

| Motor | Driver input A | Driver input B |
| --- | --- | --- |
| FL | GPIO25 | GPIO26 |
| FR | GPIO16 | GPIO17 |
| BL | GPIO27 | GPIO14 |
| BR | GPIO18 | GPIO19 |

Rewire with power off, then upload the matching updated sketch before applying motor power. These motor GPIOs support outputs on the classic ESP32-WROOM-32. [Espressif pinout](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32/esp32-devkitc/user_guide.html)

The MPU and TCA9548A use GPIO21 (SDA) and GPIO22 (SCL). The APDS9960 channels are CH3 front, CH2 left, CH1 back and CH0 right. The existing floor illumination data signal uses GPIO15.

Motor noise, supply drops and ground wiring can affect I2C reliability. The wiring changes still need testing on the robot.

- Use a regulated 5 V supply with at least 1 A capacity for the ESP32 and logic sensors. Budget separately for the NeoPixels. The MDD3A's `5Vo` output is rated at 200 mA, while Espressif recommends a supply capable of at least 500 mA for the ESP32 chip. For USB bench testing, use USB as the ESP32's power source and disconnect its external 5 V feed. [Cytron specifications](https://www.cytron.io/p-3amp-4v-16v-dc-motor-driver-2-channels), [ESP32 power guidance](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32/schematic-checklist.html), [DevKit power inputs](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32/esp32-devkitc/user_guide.html#power-supply-options)
- Connect ESP32, sensors, regulator and both driver grounds. Give the motor drivers direct power returns to battery negative, with a separate logic-ground branch to the common ground point. [Power and ground connections](https://www.pololu.com/docs/0J25/3.a)
- Use short, twisted motor-wire pairs sized for motor current, and route them away from SDA/SCL and sensor wires. Solder one **100 nF non-polar ceramic capacitor across each brushed motor's terminals**, close to the motor. [Motor-noise guidance](https://www.pololu.com/docs/0J55/3.c)
- Keep SDA/SCL wiring short, use 3.3 V pull-ups on the ESP32 side, and retain the 100 kHz I2C clock while diagnosing faults.

## First run

1. Place the stationary robot over green with the ball out of view before powering it on. The sketch captures gyro bias, green floor values and IR ambient readings at startup.
2. Join the `ESPRing` Wi-Fi AP with password `soccer123` and use [the robot dashboard](http://192.168.4.1/). Switch to **MANUAL** to inspect sensor readings with the drive stopped.
3. Move the ball across the front. The bearing should be positive on the right, near zero at the centre, and negative on the left. The dashboard shows sensor 6 at the left and sensor 1 at the right, as viewed from above facing forward. Use **Calibrate IR ambient** with the ball out of view after a lighting change. This stops the motors and leaves the robot in MANUAL. The IR ambient baseline is captured again at each boot.
4. Switch to **AUTO** when ready. White-line escape takes priority. AUTO shows `FLOOR_WAIT` and stops if green calibration or fresh floor readings are missing. With no ball, the inherited diagonal reverse search resumes after a short hold.

## Python IR visualiser

Upload `IRFrontTest/IRFrontTest.ino` for the separate IR test, or `espring.ino` for soccer. Keep the matching `IrRing.h` beside the uploaded sketch. Both stream the six front receivers at 115200 baud.

Install the Python dependency and launch the visualiser from this folder.

```powershell
python -m pip install pyserial
python ir_visualiser.py
```

Choose your COM port in the window, or type it into the selector. Use **Refresh** after plugging in the ESP32, then **Connect**. Close Arduino Serial Monitor before connecting so it releases the port. Python 3.10 or later with Tkinter is required. The standard Windows Python installer includes Tkinter.

The view places sensor 6 at the left and sensor 1 at the right. It shows GPIO/SP/SN labels, raw ADC values, the ambient baseline, corrected signal bars, ball bearing and the current robot mode. Missing data is marked stale after one second. The COM-port selector supports disconnecting and selecting another board.

The robot normally starts in AUTO, and opening a serial port can reset it. Lift the wheels for sensor inspection and keep the ball away during startup calibration. **Stop motors** selects MANUAL. **Calibrate IR ambient** also stops the motors and captures the baseline with the ball away. Resume AUTO explicitly from the AP dashboard when ready.

The same controls work in Serial Monitor. Send `s` to stop or `k` to capture IR ambient. The telemetry format is `IRFRONT,detected,angle,state,acquire,keep,pin:raw:signal:ambient,...`, with six receiver fields ordered far right to far left.
