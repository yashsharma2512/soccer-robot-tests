// vvsK APDS9960 channel finder. Mega SDA D20, SCL D21. Serial: 115200.
// Hold all wheels off. Cover one sensor at a time and watch its clear count.
#include <Wire.h>
#include "RobotConfig.h"

#include <Adafruit_NeoPixel.h>

#if !defined(__AVR_ATmega2560__)
#error Select Arduino Mega 2560.
#endif

constexpr uint8_t TCA_ADDR = 0x70, APDS_ADDR = 0x39;
constexpr uint8_t APDS_ATIME = 0xFC, APDS_GAIN = 0x01;
const uint8_t motorPins[] = {FL_PWM_A, FL_PWM_B, FR_PWM_A, FR_PWM_B, BL_PWM_A, BL_PWM_B, BR_PWM_A, BR_PWM_B};
Adafruit_NeoPixel lights(16, 15, NEO_GRB + NEO_KHZ800);
bool ready[8], haveBaseline[8];
uint16_t baseline[8];
unsigned long lastReport;
bool captureBaseline;
uint8_t sensorCount;

bool apdsSetMux(uint8_t mask) {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(mask);
  return Wire.endTransmission() == 0;
}

bool apdsWriteRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(APDS_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool apdsReadRegisters(uint8_t reg, uint8_t *data, uint8_t count) {
  Wire.beginTransmission(APDS_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(APDS_ADDR, count) != count) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < count; ++i) data[i] = uint8_t(Wire.read());
  return true;
}

bool apdsStartContinuous() {
  // Disable gesture/proximity. Enable only power and the colour engine.
  if (!apdsWriteRegister(0x80, 0) || !apdsWriteRegister(0xAB, 0) ||
      !apdsWriteRegister(0x81, APDS_ATIME) || !apdsWriteRegister(0x8F, APDS_GAIN) ||
      !apdsWriteRegister(0x8D, 0x60) || !apdsWriteRegister(0x90, 0x41) ||
      !apdsWriteRegister(0x9F, 0) || !apdsWriteRegister(0x80, 1)) return false;
  delay(10);
  if (!apdsWriteRegister(0x80, 3)) return false;
  uint8_t enabled = 0, integration = 0, gain = 0;
  return apdsReadRegisters(0x80, &enabled, 1) && enabled == 3 &&
         apdsReadRegisters(0x81, &integration, 1) && integration == APDS_ATIME &&
         apdsReadRegisters(0x8F, &gain, 1) && gain == APDS_GAIN;
}

void scanChannels() {
  sensorCount = 0;
  memset(ready, 0, sizeof(ready));
  memset(haveBaseline, 0, sizeof(haveBaseline));
  captureBaseline = true;
  Wire.clearWireTimeoutFlag();
  if (!apdsSetMux(0)) {
    Serial.println(F("Mux 0x70 unavailable. Check power and SDA/SCL, then send r."));
    return;
  }
  Wire.beginTransmission(APDS_ADDR);
  uint8_t upstream = Wire.endTransmission();
  if (upstream == 0) {
    Serial.println(F("0x39 responds with all channels off. Check for a sensor wired upstream, then send r."));
    return;
  }
  if (upstream != 2) {
    Serial.println(F("Upstream I2C error. Check wiring, then send r."));
    return;
  }
  for (uint8_t ch = 0; ch < 8; ++ch) {
    Serial.print(F("CH")); Serial.print(ch); Serial.print(' ');
    if (!apdsSetMux(1U << ch)) {
      Serial.println(F("mux error"));
      continue;
    }
    Wire.beginTransmission(APDS_ADDR);
    uint8_t status = Wire.endTransmission();
    if (status == 2) {
      Serial.println(F("empty"));
      continue;
    }
    uint8_t id;
    if (status || !apdsReadRegisters(0x92, &id, 1)) {
      Serial.println(F("I2C read error"));
      continue;
    }
    Serial.print(F("ID=0x")); Serial.print(id, HEX);
    if (id != 0xAB && id != 0x9C && id != 0x9E && id != 0xA8) {
      Serial.println(F(" unrecognized ID"));
      continue;
    }
    ready[ch] = apdsStartContinuous();
    if (ready[ch]) ++sensorCount;
    Serial.println(ready[ch] ? F(" ready") : F(" setup error"));
  }
  apdsSetMux(0);
  if (!sensorCount) Serial.println(F("No ready sensors. Check wiring and send r to rescan."));
  lastReport = millis();  // Allow a full colour conversion before the first baseline.
}

uint16_t countAt(const uint8_t *p) {
  return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

void printReadings() {
  Serial.println(F("CH\tClear\tChange\tRed\tGreen\tBlue"));
  for (uint8_t ch = 0; ch < 8; ++ch) {
    if (!ready[ch]) continue;
    Serial.print(ch); Serial.print('\t');
    uint8_t status, data[8];
    if (!apdsSetMux(1U << ch) || !apdsReadRegisters(0x93, &status, 1)) {
      Serial.println(F("I2C error"));
      continue;
    }
    if (!(status & 1)) {
      Serial.println(F("waiting"));
      continue;
    }
    if (!apdsReadRegisters(0x94, data, sizeof(data))) {
      Serial.println(F("colour read error"));
      continue;
    }
    uint16_t clear = countAt(data);
    if (captureBaseline || !haveBaseline[ch]) {
      baseline[ch] = clear;
      haveBaseline[ch] = true;
    }
    Serial.print(clear); Serial.print('\t');
    Serial.print(long(clear) - baseline[ch]);
    for (uint8_t i = 2; i < sizeof(data); i += 2) {
      Serial.print('\t'); Serial.print(countAt(data + i));
    }
    Serial.println();
  }
  apdsSetMux(0);
  captureBaseline = false;
}

void setup() {
  for (uint8_t pin : motorPins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);
  lights.begin();
  lights.fill(lights.Color(255, 255, 255));
  lights.show();
  delay(120);
  Serial.println(F("Uncover all sensors. b = baseline, r = rescan CH0-CH7."));
  scanChannels();
}

void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'r') scanChannels();
    if (cmd == 'b') {
      memset(haveBaseline, 0, sizeof(haveBaseline));
      captureBaseline = true;
    }
  }
  if (sensorCount && millis() - lastReport >= 400) {
    lastReport = millis();
    printReadings();
  }
}
