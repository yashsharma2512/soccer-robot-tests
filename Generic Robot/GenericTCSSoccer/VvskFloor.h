#pragma once
// Keep this sketch-local header identical in both standalone vvsK sketch folders.
#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>
#include <Adafruit_NeoPixel.h>
#include <stddef.h>
#include <string.h>
#include <math.h>

struct ApdsColor {
  uint16_t clear;
  uint16_t red;
  uint16_t green;
  uint16_t blue;
  bool saturated;
};

enum class ColorRead : uint8_t { Ready, Waiting, Failed };

// APDS9960 x4 on a TCA9548A. The ground strip is on Mega D15.
constexpr uint8_t TCA_ADDR = 0x70;
constexpr uint8_t APDS_ADDR = FLOOR_USE_TCS34725 ? 0x29 : 0x39;
constexpr uint8_t APDS_ENABLE_REG = FLOOR_USE_TCS34725 ? 0x00 : 0x80;
constexpr uint8_t APDS_ATIME_REG = FLOOR_USE_TCS34725 ? 0x01 : 0x81;
constexpr uint8_t APDS_CONTROL_REG = FLOOR_USE_TCS34725 ? 0x0F : 0x8F;
constexpr uint8_t APDS_ID_REG = FLOOR_USE_TCS34725 ? 0x12 : 0x92;
constexpr uint8_t APDS_STATUS_REG = FLOOR_USE_TCS34725 ? 0x13 : 0x93;
constexpr uint8_t APDS_COLOR_REG = FLOOR_USE_TCS34725 ? 0x14 : 0x94;
constexpr uint8_t APDS_AVALID = 0x01;
constexpr uint8_t APDS_CPSAT = 0x80;
constexpr uint8_t APDS_PON = 0x01;
constexpr uint8_t APDS_AEN = 0x02;

constexpr uint8_t APDS_ATIME = 0xFC;  // Four 2.78 ms integration steps.
constexpr uint8_t APDS_GAIN = FLOOR_USE_TCS34725 ? 0x00 : 0x01;
constexpr uint8_t APDS_LIGHT_BRIGHTNESS = 255;
constexpr uint8_t APDS_CAL_SAMPLES = 4;
constexpr unsigned long APDS_CAL_SPACING_MS = FLOOR_USE_TCS34725 ? ((256UL - APDS_ATIME) * 24 + 9) / 10 + 5 : ((256UL - APDS_ATIME) * 278 + 99) / 100 + 5;
constexpr uint32_t APDS_FULL_SCALE = (256UL - APDS_ATIME) * (FLOOR_USE_TCS34725 ? 1024UL : 1025UL);
constexpr uint16_t APDS_SATURATION = APDS_FULL_SCALE < 65535UL ? APDS_FULL_SCALE : 65535UL;
constexpr unsigned long APDS_POLL_INTERVAL_US = 2500;
constexpr unsigned long APDS_MAX_AGE_MS = 60;
constexpr float APDS_GREEN_TOLERANCE = FLOOR_USE_TCS34725 ? 0.05f : 0.08f;
constexpr float APDS_MIN_BRIGHTNESS_RATIO = 0.30f;
constexpr float APDS_MAX_BRIGHTNESS_RATIO = FLOOR_USE_TCS34725 ? 1.50f : 3.00f;
constexpr int LINE_ESCAPE_SPEED = 165;

const uint8_t apdsChannels[] = {FLOOR_FRONT_CHANNEL, FLOOR_LEFT_CHANNEL, FLOOR_BACK_CHANNEL, FLOOR_RIGHT_CHANNEL};
const char *const apdsNames[] = {"FRONT", "LEFT", "BACK", "RIGHT"};
constexpr uint8_t apdsCount = sizeof(apdsChannels);
Adafruit_NeoPixel apdsPixels(16, 15, NEO_GRB + NEO_KHZ800);

struct GreenReference {
  float red;
  float green;
  float blue;
  float clear;
};

struct ApdsReading {
  ApdsColor color;
  unsigned long lastUpdate;
  bool available;
  bool white;
};

GreenReference apdsGreen[apdsCount];
ApdsReading apdsLive[apdsCount];
bool apdsHardwareReady = false;
bool apdsCalibrationComplete = false;
uint8_t apdsRoundRobinIndex = 0;
unsigned long lastApdsPollUs = 0;

// Independent two-slot records. Write the new slot's marker last so a reset
// during a save leaves the previous calibration available.
namespace VvskSettings {
constexpr int greenBase = 256, headingBase = 512;
constexpr uint8_t marker = 0xBA;

template<class T> struct Slot {
  uint8_t version, sequence;
  T data;
  uint16_t crc;
};

static uint16_t checksum(const void *ptr, size_t size) {
  const uint8_t *p = static_cast<const uint8_t *>(ptr);
  uint16_t crc = 0xFFFF;
  while (size--) {
    crc ^= uint16_t(*p++) << 8;
    for (uint8_t i = 0; i < 8; ++i)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

template<class T> bool readSlot(int address, Slot<T> &slot) {
  if (EEPROM.read(address) != marker) return false;
  EEPROM.get(address + 1, slot);
  return slot.version == 1 && slot.crc == checksum(&slot, offsetof(Slot<T>, crc));
}

template<class T> int latest(int base, Slot<T> &slot) {
  Slot<T> second;
  bool firstOK = readSlot(base, slot);
  int other = base + 1 + sizeof(slot);
  if (readSlot(other, second) && (!firstOK || uint8_t(second.sequence - slot.sequence) == 1)) {
    slot = second;
    return other;
  }
  return firstOK ? base : -1;
}

template<class T> bool save(int base, const T &data) {
  Slot<T> slot = {};
  int current = latest(base, slot);
  if (current >= 0 && memcmp(&slot.data, &data, sizeof(data)) == 0) return true;
  int dest = current == base ? base + 1 + sizeof(slot) : base;
  slot.version = 1;
  slot.sequence = current < 0 ? 0 : uint8_t(slot.sequence + 1);
  slot.data = data;
  slot.crc = checksum(&slot, offsetof(Slot<T>, crc));
  EEPROM.update(dest, 0);
  EEPROM.put(dest + 1, slot);
  Slot<T> check;
  EEPROM.get(dest + 1, check);
  if (memcmp(&slot, &check, sizeof(slot)) != 0) return false;
  EEPROM.update(dest, marker);
  return readSlot(dest, check);
}

struct Floor {
  GreenReference refs[apdsCount];
  uint8_t channels[apdsCount], integration, gain, brightness, sensorType;
};
static_assert(greenBase + 2 * (1 + sizeof(Slot<Floor>)) <= headingBase, "EEPROM overlap");

bool saveFloor() {
  Floor floor = {};
  memcpy(floor.refs, apdsGreen, sizeof(apdsGreen));
  memcpy(floor.channels, apdsChannels, apdsCount);
  floor.sensorType = FLOOR_USE_TCS34725 ? 1 : 2;
  floor.integration = APDS_ATIME;
  floor.gain = APDS_GAIN;
  floor.brightness = APDS_LIGHT_BRIGHTNESS;
  return save(greenBase, floor);
}

bool loadFloor() {
  Slot<Floor> slot;
  if (latest(greenBase, slot) < 0) return false;
  const Floor &f = slot.data;
  if (f.sensorType != (FLOOR_USE_TCS34725 ? 1 : 2) || memcmp(f.channels, apdsChannels, apdsCount) || f.integration != APDS_ATIME ||
      f.gain != APDS_GAIN || f.brightness != APDS_LIGHT_BRIGHTNESS) return false;
  for (const GreenReference &r : f.refs) {
    if (!(r.clear > 0 && r.clear < APDS_SATURATION &&
          r.red >= 0 && r.green >= 0 && r.blue >= 0 &&
          fabsf(r.red + r.green + r.blue - 1.0f) < 0.01f)) return false;
  }
  memcpy(apdsGreen, f.refs, sizeof(apdsGreen));
  return true;
}

float wrap(float angle) {
  angle = fmodf(angle, 360.0f);
  if (angle > 180) angle -= 360;
  if (angle < -180) angle += 360;
  return angle;
}

bool saveHeading(float degrees) {
  return isfinite(degrees) && save(headingBase, wrap(degrees));
}

float startupHeading() {
  Slot<float> slot;
  if (latest(headingBase, slot) >= 0 && fabsf(slot.data) <= 180) {
    Serial.print(F("Loaded heading offset: "));
    Serial.println(slot.data, 1);
    return slot.data;
  }
  Serial.println(saveHeading(0) ? F("Saved initial heading offset: 0") : F("Heading EEPROM save failed."));
  return 0;
}
}  // namespace VvskSettings

bool apdsSetMux(uint8_t mask) {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(mask);
  return Wire.endTransmission() == 0;
}

bool apdsWriteRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(APDS_ADDR);
  Wire.write(FLOOR_USE_TCS34725 ? uint8_t(0x80 | reg) : reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool apdsReadRegisters(uint8_t reg, uint8_t *data, uint8_t count) {
  Wire.beginTransmission(APDS_ADDR);
  Wire.write(FLOOR_USE_TCS34725 ? uint8_t(0x80 | (count > 1 ? 0x20 : 0) | reg) : reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(APDS_ADDR, count) != count) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < count; ++i) data[i] = uint8_t(Wire.read());
  return true;
}

bool apdsStartContinuous() {
  if (FLOOR_USE_TCS34725) {
    if (!apdsWriteRegister(APDS_ENABLE_REG, 0) ||
        !apdsWriteRegister(APDS_ATIME_REG, APDS_ATIME) ||
        !apdsWriteRegister(APDS_CONTROL_REG, APDS_GAIN) ||
        !apdsWriteRegister(APDS_ENABLE_REG, APDS_PON)) return false;
    delay(3);
    return apdsWriteRegister(APDS_ENABLE_REG, APDS_PON | APDS_AEN);
  }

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

bool initializeApdsSensors() {
  if (!apdsSetMux(0)) {
    Serial.println(F("TCA9548A unavailable at 0x70."));
    return false;
  }
  bool ready = true;
  for (uint8_t i = 0; i < apdsCount; ++i) {
    apdsLive[i].available = false;
    Serial.print(apdsNames[i]);
    Serial.print(F(" CH"));
    Serial.print(apdsChannels[i]);
    uint8_t id = 0;
    const bool selected = apdsSetMux(uint8_t(1U << apdsChannels[i]));
    const bool readId = selected && apdsReadRegisters(APDS_ID_REG, &id, 1);
    // Select IDs for the configured sensor.
    const bool supported = FLOOR_USE_TCS34725 ? (id == 0x44 || id == 0x10 || id == 0x4D) : (id == 0xAB || id == 0x9C || id == 0x9E || id == 0xA8);
    const bool started = readId && supported && apdsStartContinuous();
    if (readId) {
      Serial.print(F(" ID=0x"));
      Serial.print(id, HEX);
    }
    Serial.println(started ? F(" ready") : F(" floor sensor initialization failed"));
    if (!started) ready = false;
  }
  return apdsSetMux(0) && ready;
}

uint16_t apdsWord(const uint8_t *bytes) {
  return uint16_t(bytes[0]) | (uint16_t(bytes[1]) << 8);
}

ColorRead apdsReadColor(uint8_t sensor, ApdsColor &color) {
  const bool selected = apdsSetMux(uint8_t(1U << apdsChannels[sensor]));
  uint8_t status = 0;
  uint8_t bytes[8];
  bool ok = selected && apdsReadRegisters(APDS_STATUS_REG, &status, 1);
  const bool hasSample = ok && (status & APDS_AVALID);
  if (hasSample) ok = apdsReadRegisters(APDS_COLOR_REG, bytes, sizeof(bytes));
  if (!FLOOR_USE_TCS34725 && ok && (status & APDS_CPSAT)) {
    Wire.beginTransmission(APDS_ADDR);
    Wire.write(uint8_t(0xE6));  // Clear the latched saturation bit for the next sample.
    ok = Wire.endTransmission() == 0;
  }
  const bool deselected = apdsSetMux(0);
  if (!ok || !deselected) return ColorRead::Failed;
  if (!hasSample) return ColorRead::Waiting;

  color.clear = apdsWord(bytes);
  color.red = apdsWord(bytes + 2);
  color.green = apdsWord(bytes + 4);
  color.blue = apdsWord(bytes + 6);
  color.saturated = (!FLOOR_USE_TCS34725 && (status & APDS_CPSAT)) || color.clear >= APDS_SATURATION ||
                    color.red >= APDS_SATURATION || color.green >= APDS_SATURATION ||
                    color.blue >= APDS_SATURATION;
  return ColorRead::Ready;
}

bool apdsMatchesGreen(uint8_t sensor, const ApdsColor &color) {
  if (color.clear == 0 || color.saturated) return false;
  const GreenReference &reference = apdsGreen[sensor];
  const float brightnessRatio = color.clear / reference.clear;
  if (brightnessRatio < APDS_MIN_BRIGHTNESS_RATIO || brightnessRatio > APDS_MAX_BRIGHTNESS_RATIO) {
    return false;
  }
  const float total = float(color.red) + color.green + color.blue;
  if (total == 0) return false;
  const float redDifference = color.red / total - reference.red;
  const float greenDifference = color.green / total - reference.green;
  const float blueDifference = color.blue / total - reference.blue;
  const float distanceSquared = redDifference * redDifference + greenDifference * greenDifference +
                                blueDifference * blueDifference;
  return distanceSquared <= APDS_GREEN_TOLERANCE * APDS_GREEN_TOLERANCE;
}

void serviceAPDS() {
  const unsigned long now = micros();
  if (!apdsHardwareReady || now - lastApdsPollUs < APDS_POLL_INTERVAL_US) return;
  lastApdsPollUs = now;
  const uint8_t sensor = apdsRoundRobinIndex;
  apdsRoundRobinIndex = (sensor + 1) % apdsCount;
  ApdsReading &reading = apdsLive[sensor];
  const ColorRead result = apdsReadColor(sensor, reading.color);
  if (result == ColorRead::Failed) reading.available = false;
  // A poll can occur before the next conversion. Retain the last sample until it expires.
  if (result == ColorRead::Ready) {
    reading.available = true;
    reading.white = apdsCalibrationComplete && !apdsMatchesGreen(sensor, reading.color);
    reading.lastUpdate = millis();
  }
}

bool apdsReadingsReady() {
  if (!apdsCalibrationComplete) return false;
  const unsigned long now = millis();
  for (uint8_t i = 0; i < apdsCount; ++i) {
    if (!apdsLive[i].available || now - apdsLive[i].lastUpdate > APDS_MAX_AGE_MS) return false;
  }
  return true;
}

void calibrateApdsGreen() {
  apdsCalibrationComplete = false;
  apdsHardwareReady = initializeApdsSensors();
  if (!apdsHardwareReady) {
    Serial.println(F("GREEN calibration unavailable. Check all four floor sensors and recalibrate."));
    return;
  }

  Serial.println(F("Calibrating GREEN. Keep all four sensors over the green field."));
  delay(3000);  // Allow time to place the robot on the field.
  bool complete = true;
  for (uint8_t sensor = 0; sensor < apdsCount; ++sensor) {
    GreenReference sum = {};
    uint8_t accepted = 0;
    for (uint8_t sample = 0; sample < APDS_CAL_SAMPLES; ++sample) {
      delay(APDS_CAL_SPACING_MS);
      ApdsColor color;
      if (apdsReadColor(sensor, color) != ColorRead::Ready || color.clear == 0 || color.saturated) continue;
      const float total = float(color.red) + color.green + color.blue;
      if (total == 0) continue;
      sum.red += color.red / total;
      sum.green += color.green / total;
      sum.blue += color.blue / total;
      sum.clear += color.clear;
      ++accepted;
    }
    Serial.print(apdsNames[sensor]);
    if (accepted < 2) {
      Serial.println(F(" calibration failed. Check light level and sensor connection."));
      complete = false;
      continue;
    }
    apdsGreen[sensor] = {sum.red / accepted, sum.green / accepted,
                        sum.blue / accepted, sum.clear / accepted};
    Serial.print(F(" green clear reference="));
    Serial.println(apdsGreen[sensor].clear, 1);
  }
  apdsCalibrationComplete = complete;
  if (complete && !VvskSettings::saveFloor()) {
    apdsCalibrationComplete = false;
    complete = false;
    Serial.println(F("GREEN EEPROM save failed."));
  }
  Serial.println(complete ? F("GREEN calibration complete.") : F("GREEN calibration failed. AUTO held."));
}

void printApdsReadings() {
  const unsigned long now = millis();
  for (uint8_t i = 0; i < apdsCount; ++i) {
    Serial.print(apdsNames[i]);
    Serial.print(F(" CH"));
    Serial.print(apdsChannels[i]);
    const ApdsReading &reading = apdsLive[i];
    if (!reading.available || now - reading.lastUpdate > APDS_MAX_AGE_MS) {
      Serial.println(F(" NO DATA"));
      continue;
    }
    Serial.print(F(" R="));
    Serial.print(reading.color.red);
    Serial.print(F(" G="));
    Serial.print(reading.color.green);
    Serial.print(F(" B="));
    Serial.print(reading.color.blue);
    Serial.print(F(" C="));
    Serial.print(reading.color.clear);
    if (!apdsCalibrationComplete) {
      Serial.println(F(" UNCALIBRATED"));
    } else {
      Serial.println(reading.white ? F(" LINE") : F(" GREEN"));
    }
  }
}


void beginFloor() {
  apdsPixels.begin();
  apdsPixels.setBrightness(APDS_LIGHT_BRIGHTNESS);
  apdsPixels.fill(apdsPixels.Color(255, 255, 255));
  apdsPixels.show();
  delay(120);
  if (VvskSettings::loadFloor()) {
    apdsHardwareReady = initializeApdsSensors();
    apdsCalibrationComplete = apdsHardwareReady;
    Serial.println(apdsHardwareReady ? F("Loaded saved GREEN.") : F("Floor sensors unavailable."));
  } else {
    calibrateApdsGreen();
  }
}

// Call only with four fresh readings (front, left, back, right).
bool floorEscape(int &forward, int &right) {
  forward = LINE_ESCAPE_SPEED * (int(apdsLive[2].white) - int(apdsLive[0].white));
  right = LINE_ESCAPE_SPEED * (int(apdsLive[1].white) - int(apdsLive[3].white));
  if (forward || right) return true;
  if (!(apdsLive[0].white || apdsLive[1].white)) return false;
  forward = -LINE_ESCAPE_SPEED;  // Preserve the vvsK fallback for opposing hits.
  return true;
}
