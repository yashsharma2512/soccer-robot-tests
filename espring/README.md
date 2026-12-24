# ESPRing soccer

Open `espring.ino` in Arduino IDE with `IrRing.h` in the same folder. Select **ESP32 Dev Module** for the classic ESP32-WROOM-32. The sketch uses Arduino-ESP32 3.x and Adafruit NeoPixel.

## Wiring

The six IR receivers cover the front of the robot. Connect them in order from the robot's far right to its far left.

| Receiver | ESP32 analog input |
| --- | --- |
| 1 — Far right | SP (GPIO36) |
| 2 — Right | SN (GPIO39) |
| 3 — Centre right | GPIO34 |
| 4 — Centre left | GPIO35 |
| 5 — Left | GPIO32 |
| 6 — Far left | GPIO33 |

The starting bearing estimates are +75°, +45°, +15°, −15°, −45° and −75°. Edit `anglesDegrees` in `IrRing.h` to match the mounting angles, using positive angles for right and negative angles for left, within ±90°. The middle pair together represents straight ahead. The direction estimate combines the strongest receiver with its immediate neighbours.

Connect the receiver ground to ESP32 GND. Each input needs a conditioned analog signal within 0–3.3 V. For a pulsed ball, the receiver circuit should output a voltage proportional to the received pulse strength. The sketch measures that voltage. Check the raw values with a ball close to each receiver. If they go down, set `higherWithBall` to `false` in `IrRing.h`.

| Motor | Driver input A | Driver input B |
| --- | --- | --- |
| FL | GPIO25 | GPIO26 |
| FR | GPIO16 | GPIO17 |
| BL | **GPIO27** | **GPIO14** |
| BR | GPIO18 | GPIO19 |

Connect the ESP32 and motor driver grounds. GPIO14 has a weak internal pull-up at reset, so keep the motor supply off when uploading, especially when checking for startup movement.

The MPU and TCA9548A use GPIO21 (SDA) and GPIO22 (SCL). The APDS9960 channels are CH3 front, CH2 left, CH1 back and CH0 right. The existing floor illumination data signal uses GPIO15.

## First run

1. Place the stationary robot over green with the ball out of view before powering it on. The sketch captures gyro bias, green floor values and IR ambient readings at startup.
2. Join the `ESPRing` Wi-Fi AP with password `soccer123` and use [the robot dashboard](http://192.168.4.1/). Switch to **MANUAL** to inspect sensor readings with the drive stopped.
3. Move the ball across the front. The bearing should be positive on the right, near zero at the centre, and negative on the left. The dashboard shows sensor 6 at the left and sensor 1 at the right, as viewed from above facing forward. Use **Calibrate IR ambient** with the ball out of view after a lighting change. This stops the motors and leaves the robot in MANUAL. The IR ambient baseline is captured again at each boot.
4. Switch to **AUTO** when ready. White-line escape takes priority. AUTO shows `FLOOR_WAIT` and stops if green calibration or fresh floor readings are missing. With no ball, the inherited diagonal reverse search resumes after a short hold.
