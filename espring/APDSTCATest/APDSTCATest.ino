// ESP32-WROOM-32 + TCA9548A + one APDS9960 per occupied channel.
// SDA GPIO21, SCL GPIO22. Serial Monitor: 115200 baud. Send r to rescan.
#include <Arduino.h>
#include <Wire.h>

#if !defined(ARDUINO_ARCH_ESP32) || !defined(CONFIG_IDF_TARGET_ESP32)
#error Select ESP32 Dev Module for the classic ESP32-WROOM-32.
#endif

const uint8_t TCA_ADDRESS = 0x70; // Change if A0/A1/A2 select 0x71..0x77.
const uint8_t APDS_ADDRESS = 0x39;
const uint8_t ATIME_VALUE = 0xFC; // Four 2.78 ms steps, about 11 ms.
const uint8_t GAIN_VALUE = 1;     // 0=1x, 1=4x, 2=16x, 3=64x.
// FL 25/26, FR 16/17, BL 27/14, BR 18/19.
const uint8_t MOTOR_PINS[] = {25, 26, 16, 17, 27, 14, 18, 19};
const uint32_t ADC_LIMIT = (256UL - ATIME_VALUE) * 1025UL;
const uint16_t SATURATION_COUNT = ADC_LIMIT < 65535UL ? ADC_LIMIT : 65535UL;
const __FlashStringHelper *channelPosition(uint8_t channel) {
  switch (channel) {
    case 3: return F("Front");
    case 2: return F("Left");
    case 1: return F("Back");
    case 0: return F("Right");
    default: return F("Spare");
  }
}

void printChannel(uint8_t channel) {
  Serial.print(F("CH"));
  Serial.print(channel);
  Serial.print(' ');
  Serial.print(channelPosition(channel));
}


bool present[8] = {};
bool muxReady = false;
uint32_t lastReport = 0;

uint8_t ping(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission();
}

bool setMux(uint8_t mask) {
  Wire.beginTransmission(TCA_ADDRESS);
  Wire.write(mask);
  if (Wire.endTransmission() != 0) return false;
  uint8_t received = Wire.requestFrom(TCA_ADDRESS, uint8_t(1));
  if (received != 1) {
    while (Wire.available()) Wire.read();
    return false;
  }
  return uint8_t(Wire.read()) == mask;
}

bool readAPDS(uint8_t reg, uint8_t *data, uint8_t count) {
  Wire.beginTransmission(APDS_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t received = Wire.requestFrom(APDS_ADDRESS, count);
  if (received != count) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < count; ++i) data[i] = Wire.read();
  return true;
}

bool writeAPDS(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(APDS_ADDRESS);
  Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool initAPDS() {
  // Disable gesture/proximity. Enable only power and the colour engine.
  if (!writeAPDS(0x80, 0) || !writeAPDS(0xAB, 0) ||
      !writeAPDS(0x81, ATIME_VALUE) || !writeAPDS(0x8F, GAIN_VALUE) ||
      !writeAPDS(0x8D, 0x60) || !writeAPDS(0x90, 0x41) ||
      !writeAPDS(0x9F, 0) || !writeAPDS(0x80, 1)) return false;
  delay(10);
  if (!writeAPDS(0x80, 3)) return false;
  uint8_t enabled = 0, integration = 0, gain = 0;
  return readAPDS(0x80, &enabled, 1) && enabled == 3 &&
         readAPDS(0x81, &integration, 1) && integration == ATIME_VALUE &&
         readAPDS(0x8F, &gain, 1) && gain == GAIN_VALUE;
}

void muxFault() {
  muxReady = false;
  Serial.println(F("MUX ERROR: check power/wiring/reset; send r to rescan."));
}

void scanSensors() {
  muxReady = false;
  for (uint8_t ch = 0; ch < 8; ++ch) present[ch] = false;
  Serial.print(F("Testing TCA at 0x")); Serial.println(TCA_ADDRESS, HEX);
  if (!setMux(0)) { muxFault(); return; }
  uint8_t upstream = ping(APDS_ADDRESS);
  if (upstream == 0) {
    Serial.println(F("Device 0x39 found with all channels OFF."));
    Serial.println(F("Move each APDS sensor to a separate mux channel."));
    return;
  }
  if (upstream != 2) { muxFault(); return; }

  uint8_t found = 0;
  for (uint8_t ch = 0; ch < 8; ++ch) {
    if (!setMux(uint8_t(1U << ch))) { muxFault(); return; }
    printChannel(ch); Serial.print(F("  "));
    uint8_t error = ping(APDS_ADDRESS);
    if (error == 2) { Serial.println(F("empty (no 0x39)")); continue; }
    if (error != 0) { Serial.println(F("I2C bus error")); continue; }
    uint8_t id = 0;
    if (!readAPDS(0x92, &id, 1)) { Serial.println(F("ID read failed")); continue; }
    Serial.print(F("ID=0x")); Serial.print(id, HEX);
    // Accept 0x9E from this robot's earlier APDS tests.
    if (id != 0xAB && id != 0x9C && id != 0x9E) {
      Serial.println(F(" unsupported ID")); continue;
    }
    if (!initAPDS()) { Serial.println(F(" configuration failed")); continue; }
    present[ch] = true;
    ++found;
    Serial.println(F(" READY"));
  }
  if (!setMux(0)) { muxFault(); return; }
  muxReady = true;
  Serial.print(F("Found ")); Serial.print(found);
  Serial.println(F(" APDS channel(s). Move each sensor over field, then white tape."));
  Serial.println(F("Channel\tClear\tRed\tGreen\tBlue\tStatus"));
}

uint16_t littleEndian(const uint8_t *data) {
  return uint16_t(data[0]) | (uint16_t(data[1]) << 8);
}

void setup() {
  for (uint8_t i = 0; i < sizeof(MOTOR_PINS); ++i) {
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
  }
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(100000);
  Wire.setTimeOut(25);
  delay(100);
  Serial.println(F("ESP32 APDS/TCA TEST | SDA GPIO21 SCL GPIO22 | Motors LOW | r to rescan"));
  scanSensors();
}

void loop() {
  for (uint8_t budget = 0; budget < 32 && Serial.available(); ++budget) {
    char command = Serial.read();
    if (command == 'r' || command == 'R') scanSensors();
  }
  if (!muxReady || uint32_t(millis() - lastReport) < 500) return;
  lastReport = millis();
  for (uint8_t ch = 0; ch < 8; ++ch) {
    if (!present[ch]) continue;
    if (!setMux(uint8_t(1U << ch))) { muxFault(); return; }
    printChannel(ch); Serial.print('\t');
    uint8_t status = 0, data[8];
    if (!readAPDS(0x93, &status, 1)) {
      Serial.println(F("I2C READ FAILED")); continue;
    }
    if (!(status & 1)) { Serial.println(F("NOT READY")); continue; }
    if (!readAPDS(0x94, data, 8)) {
      Serial.println(F("RGBC READ FAILED")); continue;
    }
    uint16_t clear = littleEndian(data), red = littleEndian(data + 2);
    uint16_t green = littleEndian(data + 4), blue = littleEndian(data + 6);
    Serial.print(clear); Serial.print('\t');
    Serial.print(red); Serial.print('\t');
    Serial.print(green); Serial.print('\t');
    Serial.print(blue); Serial.print('\t');
    const bool saturated = (status & 0x80) ||
                           clear >= SATURATION_COUNT || red >= SATURATION_COUNT ||
                           green >= SATURATION_COUNT || blue >= SATURATION_COUNT;
    Serial.println(saturated ? F("SATURATED: reduce gain/light") : F("OK"));
    if (status & 0x80) {
      Wire.beginTransmission(APDS_ADDRESS); Wire.write(uint8_t(0xE6));
      if (Wire.endTransmission() != 0)
        Serial.println(F("Saturation flag clear failed; send r."));
    }
  }
  if (!setMux(0)) muxFault();
}
