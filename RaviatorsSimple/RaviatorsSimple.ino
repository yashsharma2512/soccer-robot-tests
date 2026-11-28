#include <EEPROM.h>
#include <Adafruit_NeoPixel.h>
#include <stddef.h>

struct TcsColor;
struct GreenReference;
struct StoredGreenCalibration;
#include <Wire.h>
#include <MPU6050_light.h>

MPU6050 mpu(Wire);
// Wheel order: front-left, front-right, back-left, back-right
const byte pinA[] = {9, 5, 11, 10};
const byte pinB[] = {7, 6, 13, 12};
const int FORWARD_PWM = 255;
const int STRAFE_PWM = 180;
const int REVERSE_PWM = 170;
const uint8_t IR_ADDR = 0x08;
const unsigned long IR_INTERVAL_MS = 20, LOST_GRACE_MS = 120;
const int GYRO_SIGN = 1;  // Same correction sign as the TCS soccer sketch
byte reverseMask = 0x04;
int forward = 0, right = 0;
float heading = 0;
unsigned long lastUpdate = 0;
bool autoMode = false, tracking = false;
unsigned long lastIR = 0, lastSeen = 0;
uint8_t previousDir = 5, olderDir = 5;
int searchSide = -1;  // Default to back-left until a side is seen.

void drive(int forwardPwm, int rightPwm, int turn) {
  int wheel[] = {forwardPwm + rightPwm + turn, forwardPwm - rightPwm - turn,
                 forwardPwm - rightPwm + turn, forwardPwm + rightPwm - turn};
  int peak = 255;
  for (int v : wheel) peak = max(peak, abs(v));
  for (byte i = 0; i < 4; ++i) {
    // Keep the steering ratio and avoid 16-bit overflow on the Mega.
    int v = wheel[i] * 255L / peak;
    if (bitRead(reverseMask, i)) v = -v;
    if (v >= 0) {
      analogWrite(pinB[i], 0);
      analogWrite(pinA[i], v);
    } else {
      analogWrite(pinA[i], 0);
      analogWrite(pinB[i], -v);
    }
  }
}

void stopMotors() {
  forward = right = 0;
  drive(0, 0, 0);
}

// HiTechnic IR Seeker V2: AC direction followed by five AC strengths.
bool readBall(uint8_t &direction) {
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(IR_ADDR);
  Wire.write(uint8_t(0x49));
  if (Wire.endTransmission() != 0 || Wire.getWireTimeoutFlag() ||
      Wire.requestFrom(IR_ADDR, uint8_t(6)) != 6 || Wire.getWireTimeoutFlag()) {
    while (Wire.available()) Wire.read();
    Wire.clearWireTimeoutFlag();
    return false;
  }
  direction = Wire.read();
  uint8_t strength[5];
  for (byte &s : strength) s = Wire.read();
  if (direction > 9) return false;
  if (direction) {
    byte i = (direction - 1) / 2;
    int signal = strength[i];
    if ((direction & 1) == 0) signal = (signal + strength[i + 1]) / 2;
    if (!signal) direction = 0;
  }
  return true;
}

void followBall(unsigned long now) {
  if (now - lastIR < IR_INTERVAL_MS) return;
  lastIR = now;
  uint8_t dir;
  if (!readBall(dir)) {
    if (forward || right) Serial.println(F("IR read failed"));
    tracking = false;
    forward = right = 0;
    return;
  }
  if (!dir) {
    if (tracking && now - lastSeen <= LOST_GRACE_MS) return;
    tracking = false;
    forward = -REVERSE_PWM;
    right = searchSide * 60;
    return;
  }

  if (!tracking) olderDir = previousDir = dir;
  // Use the middle of three readings to suppress a single stray sector.
  int sector = constrain(dir, min(olderDir, previousDir), max(olderDir, previousDir));
  olderDir = previousDir;
  previousDir = dir;
  tracking = true;
  lastSeen = now;
  int offset = sector - 5;  // Negative = left, positive = right.
  if (offset) searchSide = offset < 0 ? 1 : -1;
  forward = FORWARD_PWM * (4 - abs(offset)) / 4;
  right = STRAFE_PWM * offset / 4;
}

void gyroFault() {
  stopMotors();
  Serial.println(F("MPU fault. Check wiring and press RESET."));
  while (true) delay(100);
}

struct TcsColor {
  uint16_t clear;
  uint16_t red;
  uint16_t green;
  uint16_t blue;
};

// TCS34725 x4 on a TCA9548A. The ground strip is on Mega D15.
constexpr uint8_t TCA_ADDR = 0x70;
constexpr uint8_t TCS_ADDR = 0x29;
constexpr uint8_t TCS_COMMAND = 0x80;
constexpr uint8_t TCS_AUTO_INCREMENT = 0x20;
constexpr uint8_t TCS_ENABLE_REG = 0x00;
constexpr uint8_t TCS_ATIME_REG = 0x01;
constexpr uint8_t TCS_CONTROL_REG = 0x0F;
constexpr uint8_t TCS_ID_REG = 0x12;
constexpr uint8_t TCS_STATUS_REG = 0x13;
constexpr uint8_t TCS_AVALID = 0x01;
constexpr uint8_t TCS_PON = 0x01;
constexpr uint8_t TCS_AEN = 0x02;

constexpr uint8_t TCS_ATIME = 0xFC;  // Four 2.4 ms integration steps.
constexpr uint8_t TCS_GAIN = 0x00;   // 1x. Use 0x01 for 4x if readings are too dim.
constexpr uint8_t TCS_LIGHT_BRIGHTNESS = 255;
constexpr uint8_t TCS_CAL_SAMPLES = 4;
constexpr unsigned long TCS_CAL_SPACING_MS = ((256UL - TCS_ATIME) * 24 + 9) / 10 + 5;
constexpr uint32_t TCS_FULL_SCALE = (256UL - TCS_ATIME) * 1024UL;
constexpr uint16_t TCS_SATURATION = TCS_FULL_SCALE < 65535UL ? TCS_FULL_SCALE : 65535UL;
constexpr unsigned long TCS_POLL_INTERVAL_US = 2500;
constexpr unsigned long TCS_MAX_AGE_MS = 60;
// Smaller distance catches tape whose colour is closer to the green reference.
constexpr float TCS_GREEN_TOLERANCE = 0.05f;
constexpr float TCS_MIN_BRIGHTNESS_RATIO = 0.30f;
// Bright tape is a line even if its normalized RGB looks similar to green.
constexpr float TCS_WHITE_BRIGHTNESS_RATIO = 1.50f;
constexpr int LINE_ESCAPE_SPEED = 255;

const uint8_t tcsChannels[] = {0, 1, 3, 2};
const char *const tcsNames[] = {"FRONT", "LEFT", "BACK", "RIGHT"};
constexpr uint8_t tcsCount = sizeof(tcsChannels);
Adafruit_NeoPixel tcsPixels(16, 15, NEO_GRB + NEO_KHZ800);

struct GreenReference {
  float red;
  float green;
  float blue;
  float clear;
};

// EEPROM bytes 0-1 hold motor directions. Keep color calibration separate.
constexpr int TCS_GREEN_EEPROM_ADDRESS = 16;
constexpr uint32_t TCS_GREEN_MAGIC = 0x54435347UL;
constexpr uint8_t TCS_GREEN_VERSION = 1;
struct StoredGreenCalibration {
  uint32_t magic;
  uint8_t version;
  uint8_t atime;
  uint8_t gain;
  uint8_t brightness;
  uint8_t channels[4];
  GreenReference reference[4];
  uint32_t checksum;
};

struct TcsReading {
  unsigned long lastUpdate;
  bool available;
  bool white;
};

GreenReference tcsGreen[tcsCount];
TcsReading tcsLive[tcsCount];
bool tcsHardwareReady = false;
bool tcsCalibrationComplete = false;
uint8_t tcsRoundRobinIndex = 0;
unsigned long lastTcsPollUs = 0;

bool validGreenReference(const GreenReference &reference) {
  if (!(reference.red >= 0.0f && reference.red <= 1.0f &&
        reference.green >= 0.0f && reference.green <= 1.0f &&
        reference.blue >= 0.0f && reference.blue <= 1.0f &&
        reference.clear > 0.0f && reference.clear < TCS_SATURATION)) return false;
  const float total = reference.red + reference.green + reference.blue;
  return total >= 0.98f && total <= 1.02f;
}

uint32_t greenCalibrationChecksum(const StoredGreenCalibration &stored) {
  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&stored);
  const size_t length = offsetof(StoredGreenCalibration, checksum);
  uint32_t hash = 2166136261UL;
  for (size_t i = 0; i < length; ++i) {
    hash ^= bytes[i];
    hash *= 16777619UL;
  }
  return hash;
}

bool loadStoredTcsGreen() {
  if (TCS_GREEN_EEPROM_ADDRESS + sizeof(StoredGreenCalibration) > EEPROM.length())
    return false;
  StoredGreenCalibration stored;
  EEPROM.get(TCS_GREEN_EEPROM_ADDRESS, stored);
  if (stored.magic != TCS_GREEN_MAGIC ||
      stored.version != TCS_GREEN_VERSION ||
      stored.atime != TCS_ATIME || stored.gain != TCS_GAIN ||
      stored.brightness != TCS_LIGHT_BRIGHTNESS ||
      stored.checksum != greenCalibrationChecksum(stored)) return false;
  for (uint8_t i = 0; i < tcsCount; ++i) {
    if (stored.channels[i] != tcsChannels[i] ||
        !validGreenReference(stored.reference[i])) return false;
  }
  for (uint8_t i = 0; i < tcsCount; ++i) tcsGreen[i] = stored.reference[i];
  tcsCalibrationComplete = true;
  return true;
}

bool saveStoredTcsGreen() {
  if (TCS_GREEN_EEPROM_ADDRESS + sizeof(StoredGreenCalibration) > EEPROM.length())
    return false;
  StoredGreenCalibration stored = {};
  stored.magic = TCS_GREEN_MAGIC;
  stored.version = TCS_GREEN_VERSION;
  stored.atime = TCS_ATIME;
  stored.gain = TCS_GAIN;
  stored.brightness = TCS_LIGHT_BRIGHTNESS;
  for (uint8_t i = 0; i < tcsCount; ++i) {
    if (!validGreenReference(tcsGreen[i])) return false;
    stored.channels[i] = tcsChannels[i];
    stored.reference[i] = tcsGreen[i];
  }
  stored.checksum = greenCalibrationChecksum(stored);
  EEPROM.put(TCS_GREEN_EEPROM_ADDRESS, stored);
  StoredGreenCalibration check;
  EEPROM.get(TCS_GREEN_EEPROM_ADDRESS, check);
  return memcmp(&check, &stored, sizeof(stored)) == 0;
}

bool tcsSetMux(uint8_t mask) {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(mask);
  return Wire.endTransmission() == 0;
}

bool tcsWriteRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(TCS_ADDR);
  Wire.write(TCS_COMMAND | reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool tcsReadRegisters(uint8_t reg, uint8_t *data, uint8_t count) {
  uint8_t command = TCS_COMMAND | reg;
  if (count > 1) command |= TCS_AUTO_INCREMENT;
  Wire.beginTransmission(TCS_ADDR);
  Wire.write(command);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(TCS_ADDR, count) != count) return false;
  for (uint8_t i = 0; i < count; ++i) data[i] = uint8_t(Wire.read());
  return true;
}

bool tcsStartContinuous() {
  if (!tcsWriteRegister(TCS_ENABLE_REG, 0) ||
      !tcsWriteRegister(TCS_ATIME_REG, TCS_ATIME) ||
      !tcsWriteRegister(TCS_CONTROL_REG, TCS_GAIN) ||
      !tcsWriteRegister(TCS_ENABLE_REG, TCS_PON)) {
    return false;
  }
  delay(3);  // Oscillator startup. This only runs during calibration.
  return tcsWriteRegister(TCS_ENABLE_REG, TCS_PON | TCS_AEN);
}

bool initializeTcsSensors() {
  if (!tcsSetMux(0)) {
    Serial.println(F("TCA9548A unavailable at 0x70."));
    return false;
  }
  bool ready = true;
  for (uint8_t i = 0; i < tcsCount; ++i) {
    tcsLive[i].available = false;
    Serial.print(tcsNames[i]);
    Serial.print(F(" CH"));
    Serial.print(tcsChannels[i]);
    uint8_t id = 0;
    const bool selected = tcsSetMux(uint8_t(1U << tcsChannels[i]));
    const bool readId = selected && tcsReadRegisters(TCS_ID_REG, &id, 1);
    // Include the compatible IDs accepted by the Adafruit TCS34725 driver.
    const bool supported = id == 0x44 || id == 0x10 || id == 0x4D;
    const bool started = readId && supported && tcsStartContinuous();
    if (readId) {
      Serial.print(F(" ID=0x"));
      Serial.print(id, HEX);
    }
    Serial.println(started ? F(" ready") : F(" TCS initialization failed"));
    if (!started) ready = false;
  }
  return tcsSetMux(0) && ready;
}

uint16_t tcsWord(const uint8_t *bytes) {
  return uint16_t(bytes[0]) | (uint16_t(bytes[1]) << 8);
}

bool tcsReadColor(uint8_t sensor, TcsColor &color) {
  const bool selected = tcsSetMux(uint8_t(1U << tcsChannels[sensor]));
  // A single burst reads STATUS followed by the four little-endian channels.
  uint8_t bytes[9];
  const bool read = selected && tcsReadRegisters(TCS_STATUS_REG, bytes, sizeof(bytes));
  const bool deselected = tcsSetMux(0);
  if (!read || !deselected || !(bytes[0] & TCS_AVALID)) return false;

  color.clear = tcsWord(bytes + 1);
  color.red = tcsWord(bytes + 3);
  color.green = tcsWord(bytes + 5);
  color.blue = tcsWord(bytes + 7);
  return true;
}

bool tcsSaturated(const TcsColor &color) {
  return color.clear >= TCS_SATURATION || color.red >= TCS_SATURATION ||
         color.green >= TCS_SATURATION || color.blue >= TCS_SATURATION;
}

float tcsGreenDistanceSquared(uint8_t sensor, const TcsColor &color) {
  const float total = float(color.red) + color.green + color.blue;
  if (total == 0) return 1.0f;
  const GreenReference &reference = tcsGreen[sensor];
  const float redDifference = color.red / total - reference.red;
  const float greenDifference = color.green / total - reference.green;
  const float blueDifference = color.blue / total - reference.blue;
  return redDifference * redDifference + greenDifference * greenDifference +
         blueDifference * blueDifference;
}

bool tcsMatchesGreen(uint8_t sensor, const TcsColor &color) {
  if (color.clear == 0 || tcsSaturated(color)) return false;
  const float brightnessRatio = color.clear / tcsGreen[sensor].clear;
  if (brightnessRatio < TCS_MIN_BRIGHTNESS_RATIO ||
      brightnessRatio >= TCS_WHITE_BRIGHTNESS_RATIO) return false;
  return tcsGreenDistanceSquared(sensor, color) <=
         TCS_GREEN_TOLERANCE * TCS_GREEN_TOLERANCE;
}

void serviceTCS() {
  const unsigned long now = micros();
  if (!tcsHardwareReady || now - lastTcsPollUs < TCS_POLL_INTERVAL_US) return;
  lastTcsPollUs = now;
  const uint8_t sensor = tcsRoundRobinIndex;
  tcsRoundRobinIndex = (sensor + 1) % tcsCount;
  TcsReading &reading = tcsLive[sensor];
  TcsColor color;
  if (tcsReadColor(sensor, color)) {
    reading.available = true;
    reading.white = tcsCalibrationComplete && !tcsMatchesGreen(sensor, color);
    reading.lastUpdate = millis();
  } else if (millis() - reading.lastUpdate > TCS_MAX_AGE_MS) {
    reading.available = false;
  }
}

bool tcsReadingsReady() {
  if (!tcsCalibrationComplete) return false;
  const unsigned long now = millis();
  for (uint8_t i = 0; i < tcsCount; ++i) {
    if (!tcsLive[i].available || now - tcsLive[i].lastUpdate > TCS_MAX_AGE_MS) return false;
  }
  return true;
}

void calibrateTcsGreen() {
  stopMotors();
  tcsCalibrationComplete = false;
  tcsHardwareReady = initializeTcsSensors();
  if (!tcsHardwareReady) {
    Serial.println(F("GREEN calibration unavailable. Check all four TCS sensors and send g."));
    return;
  }

  Serial.println(F("Calibrating GREEN. Keep all four sensors over the green field."));
  delay(3000);
  bool complete = true;
  for (uint8_t sensor = 0; sensor < tcsCount; ++sensor) {
    GreenReference sum = {};
    uint8_t accepted = 0;
    for (uint8_t sample = 0; sample < TCS_CAL_SAMPLES; ++sample) {
      delay(TCS_CAL_SPACING_MS);
      TcsColor color;
      if (!tcsReadColor(sensor, color) || color.clear == 0 || tcsSaturated(color)) continue;
      const float total = float(color.red) + color.green + color.blue;
      if (total == 0) continue;
      sum.red += color.red / total;
      sum.green += color.green / total;
      sum.blue += color.blue / total;
      sum.clear += color.clear;
      ++accepted;
    }
    Serial.print(tcsNames[sensor]);
    if (accepted < 2) {
      Serial.println(F(" calibration failed. Check light level and sensor connection."));
      complete = false;
      continue;
    }
    tcsGreen[sensor] = {sum.red / accepted, sum.green / accepted,
                        sum.blue / accepted, sum.clear / accepted};
    Serial.print(F(" green clear reference="));
    Serial.println(tcsGreen[sensor].clear, 1);
  }
  tcsCalibrationComplete = complete;
  Serial.println(complete ? F("GREEN calibration complete.") : F("GREEN calibration failed. AUTO held."));
  if (complete) {
    Serial.println(saveStoredTcsGreen() ? F("GREEN calibration saved in EEPROM.")
                                        : F("EEPROM save failed; calibrate again after restart."));
  }
}

void setup() {
  for (byte i = 0; i < 4; ++i) {
    pinMode(pinA[i], OUTPUT);
    pinMode(pinB[i], OUTPUT);
  }
  stopMotors();
  byte saved = EEPROM.read(1);
  if (EEPROM.read(0) == 0xA5 && saved <= 15) reverseMask = saved;

  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);
  Serial.println(F("Keep robot still for gyro calibration."));
  delay(1000);
  if (mpu.begin() != 0) gyroFault();
  mpu.calcOffsets(true, false);
  mpu.update();
  if (Wire.getWireTimeoutFlag()) gyroFault();
  heading = mpu.getAngleZ();
  tcsPixels.begin();
  tcsPixels.setBrightness(TCS_LIGHT_BRIGHTNESS);
  tcsPixels.fill(tcsPixels.Color(255, 255, 255));
  tcsPixels.show();
  tcsHardwareReady = initializeTcsSensors();
  autoMode = tcsHardwareReady && loadStoredTcsGreen();
  Serial.println(autoMode ? F("Saved green loaded. AUTO") :
                            F("Place all four sensors on green and send g."));
  Serial.println(F("g=save green | a=play | s=stop | l=show floor sensors"));
}

void loop() {
  if (Serial.available()) {
    switch (Serial.read()) {
      case 'l':
        for (byte i = 0; i < tcsCount; ++i) {
          Serial.print(tcsNames[i]);
          Serial.print(' ');
          if (!tcsCalibrationComplete) Serial.println(F("UNCALIBRATED"));
          else if (!tcsLive[i].available || millis() - tcsLive[i].lastUpdate > TCS_MAX_AGE_MS)
            Serial.println(F("NO DATA"));
          else Serial.println(tcsLive[i].white ? F("LINE") : F("GREEN"));
        }
        break;
      case 's':
        autoMode = tracking = false;
        stopMotors();
        Serial.println(F("STOP"));
        break;
      case 'g':
        autoMode = tracking = false;
        calibrateTcsGreen();  // Stops the wheels before taking samples.
        Wire.clearWireTimeoutFlag();
        mpu.update();
        if (Wire.getWireTimeoutFlag()) gyroFault();
        // Calibration required a stationary chassis. Capture its new heading.
        heading = mpu.getAngleZ();
        if (tcsCalibrationComplete) Serial.println(F("Send a to play."));
        break;
      case 'a':
        autoMode = tcsHardwareReady && tcsCalibrationComplete;
        Serial.println(autoMode ? F("AUTO") : F("Place on green and send g first."));
        break;
    }
  }

  serviceTCS();
  // A TCS timeout is handled by the TCS freshness check.
  Wire.clearWireTimeoutFlag();
  unsigned long now = millis();
  if (now - lastUpdate < 10) return;
  lastUpdate = now;
  mpu.update();
  if (Wire.getWireTimeoutFlag()) gyroFault();
  if (!autoMode) return;
  if (!tcsReadingsReady()) {
    tracking = false;
    stopMotors();
    return;
  }

  followBall(now);
  int vy = forward, vx = right;
  uint8_t lineMask = 0;
  for (byte i = 0; i < tcsCount; ++i) {
    if (tcsLive[i].white) lineMask |= 1U << i;
  }
  if (lineMask) {
    // Sensor order: front, left, back, right. Adjacent hits escape diagonally.
    vy = (int(tcsLive[2].white) - int(tcsLive[0].white)) * LINE_ESCAPE_SPEED;
    vx = (int(tcsLive[1].white) - int(tcsLive[3].white)) * LINE_ESCAPE_SPEED;
    if (!vx && !vy) {
      if (lineMask == 0x05) vx = searchSide * LINE_ESCAPE_SPEED;  // Front + back
      else vy = -LINE_ESCAPE_SPEED;
    }
  }
  if (!vy && !vx) {
    drive(0, 0, 0);
    return;
  }

  float error = fmodf(mpu.getAngleZ() - heading, 360.0f);
  if (error > 180) error -= 360;
  if (error < -180) error += 360;
  float correction = (fabsf(error) <= 2) ? 0 :
                     2.5f * (error - (error > 0 ? 2 : -2));
  drive(vy, vx, GYRO_SIGN * (int)constrain(correction, -60.0f, 60.0f));
}
