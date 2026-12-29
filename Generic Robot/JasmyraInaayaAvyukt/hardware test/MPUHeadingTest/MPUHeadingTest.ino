#include <Wire.h>
#include <MPU6050_light.h>
#include "RobotConfig.h"

#if !defined(__AVR_ATmega2560__)
#error Select Arduino Mega 2560.
#endif

MPU6050 mpu(Wire);
float zeroHeading = 0;
bool ready = false;

void setup() {
  const uint8_t pins[] = {FL_PWM_A, FL_PWM_B, FR_PWM_A, FR_PWM_B, BL_PWM_A, BL_PWM_B, BR_PWM_A, BR_PWM_B};
  for (uint8_t pin : pins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);
  Serial.println(F("Keep robot still while the gyro calibrates."));
  delay(1000);
  if (mpu.begin() || Wire.getWireTimeoutFlag()) {
    Serial.println(F("MPU init failed. Check power, address 0x68, SDA 20, SCL 21."));
    return;
  }
  mpu.calcOffsets(true, false);
  mpu.update();
  if (Wire.getWireTimeoutFlag()) {
    Serial.println(F("MPU timeout during calibration."));
    return;
  }
  zeroHeading = mpu.getAngleZ();
  ready = true;
  Serial.println(F("Ready. Turn robot and watch relative yaw. Send z to zero."));
}

void loop() {
  if (!ready) return;
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission() != 0 || Wire.getWireTimeoutFlag()) {
    ready = false;
    Serial.println(F("MPU communication failed. Reset to retry."));
    return;
  }
  mpu.update();
  if (Wire.getWireTimeoutFlag()) {
    ready = false;
    Serial.println(F("MPU timeout. Reset to retry."));
    return;
  }
  if (Serial.available() && Serial.read() == 'z') zeroHeading = mpu.getAngleZ();
  static unsigned long lastReport = 0;
  if (millis() - lastReport >= 200) {
    lastReport = millis();
    Serial.print(F("yaw_deg="));
    Serial.println(mpu.getAngleZ() - zeroHeading, 1);
  }
}
