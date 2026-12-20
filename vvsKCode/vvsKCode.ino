/*
  vvsK Code for Arduino Mega 2560, based on MegaTCSSoccer.
  Same ball following, sideways/forward search, gyro heading hold, and
  APDS9960 white-line escape through a TCA9548A multiplexer.
  The robot starts in AUTO after startup calibration and fresh sensor readings.
*/

#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_NeoPixel.h>
#include <math.h>
#include <string.h>

#if !defined(__AVR_ATmega2560__)
#error Select Arduino Mega or Mega 2560 with the ATmega2560 processor.
#endif

struct ApdsColor {
  uint16_t clear;
  uint16_t red;
  uint16_t green;
  uint16_t blue;
  bool saturated;
};

enum class ColorRead : uint8_t { Ready, Waiting, Failed };

// Mega hardware I2C pins: SDA D20, SCL D21.
#define I2C_SDA 20
#define I2C_SCL 21

void stopAll();
void driveWithGyro(int vy, int vx);
extern int debugVX;
extern int debugVY;

// ============================================================
// MOTOR PINS
//
// Current Arduino Mega motor pins (digital pins, all PWM-capable).
// Keep the motor ORDER the same as the stable code.
//
// FL = Front Left
// FR = Front Right
// BL = Back Left
// BR = Back Right
// ============================================================

#define FL_PWM_A 7
#define FL_PWM_B 9

#define FR_PWM_A 2
#define FR_PWM_B 4

#define BL_PWM_A 3
#define BL_PWM_B 5

#define BR_PWM_A 8
#define BR_PWM_B 10

// ============================================================
// MOTOR STRUCTURE
// ============================================================

struct Motor {
  uint8_t pinA;
  uint8_t pinB;
  int dirSign;
};

Motor motorFL = {FL_PWM_A, FL_PWM_B, 1};
Motor motorFR = {FR_PWM_A, FR_PWM_B, 1};
Motor motorBL = {BL_PWM_A, BL_PWM_B, -1};
Motor motorBR = {BR_PWM_A, BR_PWM_B, 1};

// Bit 0 = FL, 1 = FR, 2 = BL, 3 = BR. The original BL polarity is reversed.
const uint8_t DEFAULT_MOTOR_REVERSE_MASK = 0x04;
uint8_t motorReverseMask = DEFAULT_MOTOR_REVERSE_MASK;

void applyMotorDirections(uint8_t reverseMask) {
  motorFL.dirSign = (reverseMask & 0x01) ? -1 : 1;
  motorFR.dirSign = (reverseMask & 0x02) ? -1 : 1;
  motorBL.dirSign = (reverseMask & 0x04) ? -1 : 1;
  motorBR.dirSign = (reverseMask & 0x08) ? -1 : 1;
  motorReverseMask = reverseMask & 0x0F;
}

// EEPROM bytes 0 and 1 hold a marker and the four motor direction bits.
void loadMotorDirections() {
  uint8_t mask = DEFAULT_MOTOR_REVERSE_MASK;
  if (EEPROM.read(0) == 0xA5) {
    uint8_t saved = EEPROM.read(1);
    if (saved <= 0x0F) mask = saved;
  }
  applyMotorDirections(mask);
}

bool saveMotorDirections(uint8_t reverseMask) {
  reverseMask &= 0x0F;
  EEPROM.update(1, reverseMask);
  EEPROM.update(0, 0xA5);
  applyMotorDirections(reverseMask);
  return true;
}


// APDS9960 x4 on a TCA9548A. The ground strip is on Mega D15.
constexpr uint8_t TCA_ADDR = 0x70;
constexpr uint8_t APDS_ADDR = 0x39;
constexpr uint8_t APDS_ENABLE_REG = 0x80;
constexpr uint8_t APDS_ATIME_REG = 0x81;
constexpr uint8_t APDS_CONTROL_REG = 0x8F;
constexpr uint8_t APDS_ID_REG = 0x92;
constexpr uint8_t APDS_STATUS_REG = 0x93;
constexpr uint8_t APDS_COLOR_REG = 0x94;
constexpr uint8_t APDS_AVALID = 0x01;
constexpr uint8_t APDS_CPSAT = 0x80;
constexpr uint8_t APDS_PON = 0x01;
constexpr uint8_t APDS_AEN = 0x02;

constexpr uint8_t APDS_ATIME = 0xFC;  // Four 2.78 ms integration steps.
constexpr uint8_t APDS_GAIN = 0x01;   // 4x. Use 0x00 for 1x if readings clip.
constexpr uint8_t APDS_LIGHT_BRIGHTNESS = 255;
constexpr uint8_t APDS_CAL_SAMPLES = 4;
constexpr unsigned long APDS_CAL_SPACING_MS = ((256UL - APDS_ATIME) * 278 + 99) / 100 + 5;
constexpr uint32_t APDS_FULL_SCALE = (256UL - APDS_ATIME) * 1025UL;
constexpr uint16_t APDS_SATURATION = APDS_FULL_SCALE < 65535UL ? APDS_FULL_SCALE : 65535UL;
constexpr unsigned long APDS_POLL_INTERVAL_US = 2500;
constexpr unsigned long APDS_MAX_AGE_MS = 60;
constexpr float APDS_GREEN_TOLERANCE = 0.08f;
constexpr float APDS_MIN_BRIGHTNESS_RATIO = 0.30f;
constexpr float APDS_MAX_BRIGHTNESS_RATIO = 3.00f;
constexpr int LINE_ESCAPE_SPEED = 165;

const uint8_t apdsChannels[] = {3, 2, 1, 0};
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
    // The robot's APDS modules previously reported 0x9E.
    const bool supported = id == 0xAB || id == 0x9C || id == 0x9E;
    const bool started = readId && supported && apdsStartContinuous();
    if (readId) {
      Serial.print(F(" ID=0x"));
      Serial.print(id, HEX);
    }
    Serial.println(started ? F(" ready") : F(" APDS initialization failed"));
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
  if (ok && (status & APDS_CPSAT)) {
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
  color.saturated = (status & APDS_CPSAT) || color.clear >= APDS_SATURATION ||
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
  stopAll();
  apdsCalibrationComplete = false;
  apdsHardwareReady = initializeApdsSensors();
  if (!apdsHardwareReady) {
    Serial.println(F("GREEN calibration unavailable. Check all four APDS sensors and send g."));
    return;
  }

  Serial.println(F("Calibrating GREEN. Keep all four sensors over the green field."));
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

// ------------------------------------------------------------
// White-line escape
// ------------------------------------------------------------

bool anyWhiteLine() {

  for (uint8_t i = 0; i < 4; i++) {

    if (apdsLive[i].available &&
        apdsLive[i].white &&
        (millis() - apdsLive[i].lastUpdate <= APDS_MAX_AGE_MS)) {

      return true;
    }
  }

  return false;
}

bool handleWhiteLineEscape() {

  if (!apdsHardwareReady) return false;
  if (!anyWhiteLine()) return false;

  int vy = 0;
  int vx = 0;

  // FRONT white -> go BACKWARD.
  if (apdsLive[0].available &&
      apdsLive[0].white) {
    vy -= LINE_ESCAPE_SPEED;
  }

  // BACK white -> go FORWARD.
  if (apdsLive[2].available &&
      apdsLive[2].white) {
    vy += LINE_ESCAPE_SPEED;
  }

  // LEFT white -> go RIGHT.
  if (apdsLive[1].available &&
      apdsLive[1].white) {
    vx += LINE_ESCAPE_SPEED;
  }

  // RIGHT white -> go LEFT.
  if (apdsLive[3].available &&
      apdsLive[3].white) {
    vx -= LINE_ESCAPE_SPEED;
  }

  vy = constrain(
    vy,
    -LINE_ESCAPE_SPEED,
    LINE_ESCAPE_SPEED
  );

  vx = constrain(
    vx,
    -LINE_ESCAPE_SPEED,
    LINE_ESCAPE_SPEED
  );

  // If opposite sensors cancel, use backward escape.
  if (vy == 0 && vx == 0) {
    vy = -LINE_ESCAPE_SPEED;
  }

  debugVX = vx;
  debugVY = vy;

  // Translation ONLY. No rotation.
  driveWithGyro(vy, vx);

  return true;
}


// ============================================================
// SIX ANALOG IR PHOTODIODES
// Each pin receives the voltage output of a photodiode receiver circuit.
// Order across the front of the robot: far left to far right.
// ============================================================

constexpr uint8_t IR_PINS[] = {A0, A2, A4, A6, A8, A10};
constexpr uint8_t IR_COUNT = sizeof(IR_PINS);
constexpr bool IR_HIGHER_WITH_BALL = true;
constexpr uint16_t IR_ACQUIRE_COUNTS = 24;
constexpr uint16_t IR_KEEP_COUNTS = 14;
constexpr unsigned long IR_POLL_INTERVAL_US = 5000;
constexpr unsigned long IR_MAX_AGE_MS = 50;
constexpr uint8_t IR_SAMPLE_SWEEPS = 2;
constexpr uint8_t IR_BASELINE_FRAMES = 32;
constexpr int IR_CENTER_POSITION = 2500;
constexpr int IR_POSITION_STEP = 1000;

uint16_t irRaw[IR_COUNT] = {};
uint16_t irBaseline[IR_COUNT] = {};
uint16_t irNoiseMargin[IR_COUNT] = {};
uint16_t irSignal[IR_COUNT] = {};
uint16_t irPeak = 0;
unsigned long lastIrPollUs = 0;
unsigned long lastIrSampleMs = 0;
bool irFrameReady = false;
bool irBallVisible = false;
int lastPosition = IR_CENTER_POSITION;

int debugBallPosition = IR_CENTER_POSITION;
int debugVX = 0;
int debugVY = 0;
bool debugBallDetected = false;

// ============================================================
// BALL FOLLOW SPEEDS
// ============================================================

const int BALL_FORWARD_SPEED = 150;
const int BALL_STRAFE_SPEED = 130;
const int CENTER_DEADZONE = 250;

// ============================================================
// SEARCH SETTINGS
// ============================================================

const int SEARCH_SIDE_SPEED = 125;
const int SEARCH_FORWARD_SPEED = 110;

// Side, forward, double-side, forward, side: one sideways sweep.
const unsigned long SIDE_SEARCH_TIME = 650;
const unsigned long FORWARD_SEARCH_TIME = 600;
const unsigned long SEARCH_CYCLE_TIME =
  4UL * SIDE_SEARCH_TIME + 2UL * FORWARD_SEARCH_TIME;

// ============================================================
// SEARCH STATE
// ============================================================

unsigned long ballLostTime = 0;
bool ballWasVisible = false;

// ============================================================
// MPU6050
// ============================================================

#define MPU_ADDR        0x68
#define REG_PWR_MGMT_1  0x6B
#define REG_GYRO_CONFIG 0x1B
#define REG_GYRO_ZOUT_H 0x47

const float GYRO_SENS = 131.0;

// ============================================================
// GYRO
// ============================================================

float gyroZBiasRaw = 0.0;

float currentYaw = 0.0;
float targetYaw = 0.0;

unsigned long lastYawUpdateMs = 0;

// ============================================================
// HEADING CONTROL
// ============================================================

float YAW_KP = 2.5;

const int MAX_YAW_CORRECTION = 80;

// ============================================================
// MPU WRITE
// ============================================================

void mpuWriteReg(
  uint8_t reg,
  uint8_t value
) {
  Wire.beginTransmission(MPU_ADDR);

  Wire.write(reg);
  Wire.write(value);

  Wire.endTransmission();
}

// ============================================================
// READ GYRO Z
// ============================================================

int16_t readGyroZRaw() {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_GYRO_ZOUT_H);
  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDR, 2);

  if (Wire.available() >= 2) {

    uint8_t highByte = Wire.read();
    uint8_t lowByte = Wire.read();

    return (int16_t)((highByte << 8) | lowByte);
  }

  return 0;
}

// ============================================================
// MPU INIT
// ============================================================

void mpuInit() {

  Wire.begin();
  Wire.setClock(100000);

  delay(100);

  mpuWriteReg(
    REG_PWR_MGMT_1,
    0x00
  );

  delay(50);

  mpuWriteReg(
    REG_GYRO_CONFIG,
    0x00
  );

  delay(50);
}

// ============================================================
// GYRO CALIBRATION
// ============================================================

void calibrateGyro() {

  Serial.println("================================");
  Serial.println("GYRO CALIBRATION");
  Serial.println("KEEP ROBOT COMPLETELY STILL");
  Serial.println("================================");

  delay(1000);

  const int samples = 800;

  long sum = 0;

  for (
    int i = 0;
    i < samples;
    i++
  ) {

    sum += readGyroZRaw();

    delay(3);
  }

  gyroZBiasRaw =
    (float)sum / samples;

  Serial.print("Gyro Z bias = ");
  Serial.println(gyroZBiasRaw);

  Serial.println("Calibration complete.");
  Serial.println();
}

// ============================================================
// UPDATE YAW
// ============================================================

void updateYaw() {

  unsigned long now = millis();

  float dt =
    (now - lastYawUpdateMs) / 1000.0;

  lastYawUpdateMs = now;

  if (
    dt <= 0 ||
    dt > 0.5
  ) {
    return;
  }

  int16_t raw =
    readGyroZRaw();

  float gyroZ =
    (raw - gyroZBiasRaw) / GYRO_SENS;

  currentYaw +=
    gyroZ * dt;
}

// ============================================================
// YAW ERROR
// ============================================================

float getYawError() {

  return currentYaw - targetYaw;
}

// ============================================================
// YAW CORRECTION
// ============================================================

int getYawCorrection() {

  float error =
    getYawError();

  float correction =
    YAW_KP * error;

  correction =
    constrain(
      correction,
      -MAX_YAW_CORRECTION,
      MAX_YAW_CORRECTION
    );

  return (int)correction;
}

// ============================================================
// MOTOR CONTROL
//
// Mega PWM pins use analogWrite(pin, duty) in the 0-255 range.
// ============================================================

void setMotorSpeed(
  Motor &m,
  int speed
) {

  speed *= m.dirSign;

  speed =
    constrain(
      speed,
      -255,
      255
    );

  if (speed > 0) {

    analogWrite(
      m.pinA,
      speed
    );

    analogWrite(
      m.pinB,
      0
    );
  }

  else if (speed < 0) {

    analogWrite(
      m.pinA,
      0
    );

    analogWrite(
      m.pinB,
      -speed
    );
  }

  else {

    analogWrite(
      m.pinA,
      0
    );

    analogWrite(
      m.pinB,
      0
    );
  }
}

// ============================================================
// STOP
// ============================================================

void stopAll() {

  setMotorSpeed(motorFL, 0);
  setMotorSpeed(motorFR, 0);
  setMotorSpeed(motorBL, 0);
  setMotorSpeed(motorBR, 0);
}

void setSelectedMotor(int8_t index, int speed) {
  if (index == 0) setMotorSpeed(motorFL, speed);
  else if (index == 1) setMotorSpeed(motorFR, speed);
  else if (index == 2) setMotorSpeed(motorBL, speed);
  else if (index == 3) setMotorSpeed(motorBR, speed);
}

// ============================================================
// OMNI DRIVE
// ============================================================

void drive(
  int vy,
  int vx,
  int w
) {

  int flSpeed =
    vy + vx + w;

  int frSpeed =
    vy - vx - w;

  int blSpeed =
    vy - vx + w;

  int brSpeed =
    vy + vx - w;

  int maxMag =
    max(
      max(
        abs(flSpeed),
        abs(frSpeed)
      ),
      max(
        abs(blSpeed),
        abs(brSpeed)
      )
    );

  if (maxMag > 255) {

    flSpeed =
      flSpeed * 255L / maxMag;

    frSpeed =
      frSpeed * 255L / maxMag;

    blSpeed =
      blSpeed * 255L / maxMag;

    brSpeed =
      brSpeed * 255L / maxMag;
  }

  setMotorSpeed(motorFL, flSpeed);
  setMotorSpeed(motorFR, frSpeed);
  setMotorSpeed(motorBL, blSpeed);
  setMotorSpeed(motorBR, brSpeed);
}

// ============================================================
// DRIVE WITH GYRO
// ============================================================

void driveWithGyro(
  int vy,
  int vx
) {

  updateYaw();

  int correction =
    getYawCorrection();

  drive(
    vy,
    vx,
    correction
  );
}

// ============================================================
// READ BALL
// ============================================================

void sampleIrFrame() {
  uint16_t sums[IR_COUNT] = {};
  for (uint8_t sweep = 0; sweep < IR_SAMPLE_SWEEPS; ++sweep) {
    for (uint8_t sensor = 0; sensor < IR_COUNT; ++sensor) {
      // Let the ADC input settle after selecting a different receiver.
      analogRead(IR_PINS[sensor]);
      sums[sensor] += analogRead(IR_PINS[sensor]);
    }
  }
  for (uint8_t sensor = 0; sensor < IR_COUNT; ++sensor) {
    irRaw[sensor] = sums[sensor] / IR_SAMPLE_SWEEPS;
  }
}

void calibrateIrAmbient() {
  stopAll();
  Serial.println(F("Calibrating IR ambient. Keep the ball away from the sensors."));
  uint32_t sums[IR_COUNT] = {};
  uint16_t low[IR_COUNT] = {1023, 1023, 1023, 1023, 1023, 1023};
  uint16_t high[IR_COUNT] = {};
  for (uint8_t frame = 0; frame < IR_BASELINE_FRAMES; ++frame) {
    sampleIrFrame();
    for (uint8_t sensor = 0; sensor < IR_COUNT; ++sensor) {
      const uint16_t value = irRaw[sensor];
      sums[sensor] += value;
      if (value < low[sensor]) low[sensor] = value;
      if (value > high[sensor]) high[sensor] = value;
    }
    delay(3);
  }
  for (uint8_t sensor = 0; sensor < IR_COUNT; ++sensor) {
    const uint16_t baseline = sums[sensor] / IR_BASELINE_FRAMES;
    irBaseline[sensor] = baseline;
    irNoiseMargin[sensor] = (IR_HIGHER_WITH_BALL ? high[sensor] - baseline :
                                                   baseline - low[sensor]) + 3;
    irSignal[sensor] = 0;
  }
  irPeak = 0;
  irBallVisible = false;
  irFrameReady = false;
  lastPosition = IR_CENTER_POSITION;
  Serial.println(F("IR ambient calibration complete."));
}

void serviceBallSensors() {
  const unsigned long now = micros();
  if (now - lastIrPollUs < IR_POLL_INTERVAL_US) return;
  lastIrPollUs = now;
  sampleIrFrame();
  if (irFrameReady && millis() - lastIrSampleMs > IR_MAX_AGE_MS) {
    irBallVisible = false;
  }

  irPeak = 0;
  uint8_t strongest = 0;
  for (uint8_t sensor = 0; sensor < IR_COUNT; ++sensor) {
    int change = int(irRaw[sensor]) - int(irBaseline[sensor]);
    if (!IR_HIGHER_WITH_BALL) change = -change;
    change -= int(irNoiseMargin[sensor]);
    irSignal[sensor] = change > 0 ? uint16_t(change) : 0;
    if (irSignal[sensor] > irPeak) {
      irPeak = irSignal[sensor];
      strongest = sensor;
    }
  }

  const uint16_t threshold = irBallVisible ? IR_KEEP_COUNTS : IR_ACQUIRE_COUNTS;
  const bool detected = irPeak >= threshold;
  if (detected) {
    const uint8_t first = strongest == 0 ? 0 : strongest - 1;
    const uint8_t last = strongest == IR_COUNT - 1 ? strongest : strongest + 1;
    uint32_t weightedPosition = 0;
    uint16_t totalWeight = 0;
    for (uint8_t sensor = first; sensor <= last; ++sensor) {
      const uint16_t weight = irSignal[sensor];
      const int sensorPosition = (IR_COUNT - 1 - sensor) * IR_POSITION_STEP;
      weightedPosition += uint32_t(weight) * sensorPosition;
      totalWeight += weight;
    }
    // The existing mixer expects 5000 on the left and 0 on the right.
    const int position = weightedPosition / totalWeight;
    lastPosition = irBallVisible ? (lastPosition + position) / 2 : position;
  }
  irBallVisible = detected;
  lastIrSampleMs = millis();
  irFrameReady = true;
}

bool readBall(int &position) {
  position = lastPosition;
  return irFrameReady && irBallVisible && millis() - lastIrSampleMs <= IR_MAX_AGE_MS;
}

void printIrReadings() {
  for (uint8_t sensor = 0; sensor < IR_COUNT; ++sensor) {
    Serial.print(' ');
    Serial.print(F("IR"));
    Serial.print(sensor + 1);
    Serial.print('=');
    Serial.print(irRaw[sensor]);
    Serial.print('/');
    Serial.print(irSignal[sensor]);
  }
  int position;
  const bool detected = readBall(position);
  Serial.print(F(" | peak="));
  Serial.print(irPeak);
  Serial.print(detected ? F(" | BALL position=") : F(" | NO BALL last position="));
  Serial.println(position);
}

// ============================================================
// BALL STRAFE
// ============================================================

int calculateBallStrafe(
  int position
) {

  int error =
    2500 - position;

  if (
    abs(error) <
    CENTER_DEADZONE
  ) {

    return 0;
  }

  int vx =
    map(
      error,
      -2500,
      2500,
      -BALL_STRAFE_SPEED,
      BALL_STRAFE_SPEED
    );

  vx =
    constrain(
      vx,
      -BALL_STRAFE_SPEED,
      BALL_STRAFE_SPEED
    );

  return vx;
}

// ============================================================
// SEARCH
// ============================================================

void searchForBall() {
  // followBall() already checked the IR sensor this loop. Search keeps
  // translating and checks for the ball again on the next loop.
  unsigned long elapsed =
    (millis() - ballLostTime) % SEARCH_CYCLE_TIME;

  // The old position scale is reversed: >2500 means the ball was left.
  int side = (lastPosition > 2500) ? -1 : 1;
  int vy = 0;
  int vx = 0;

  if (elapsed < SIDE_SEARCH_TIME) {
    // First pass toward the ball's last known side.
    vx = side * SEARCH_SIDE_SPEED;
  } else if (elapsed < SIDE_SEARCH_TIME + FORWARD_SEARCH_TIME) {
    vy = SEARCH_FORWARD_SPEED;
  } else if (elapsed < 3UL * SIDE_SEARCH_TIME + FORWARD_SEARCH_TIME) {
    // Cross the full width in the other direction.
    vx = -side * SEARCH_SIDE_SPEED;
  } else if (elapsed < 3UL * SIDE_SEARCH_TIME + 2UL * FORWARD_SEARCH_TIME) {
    vy = SEARCH_FORWARD_SPEED;
  } else {
    // Return sideways to the starting lane before the next sweep.
    vx = side * SEARCH_SIDE_SPEED;
  }

  debugVX = vx;
  debugVY = vy;
  driveWithGyro(vy, vx);
}

// ============================================================
// FOLLOW BALL
// ============================================================

void followBall() {

  if (!apdsReadingsReady() || !irFrameReady || millis() - lastIrSampleMs > IR_MAX_AGE_MS) {
    stopAll();
    return;
  }

  // Boundary protection comes first.
  // GREEN is learned automatically; anything else is WHITE.
  // Escape uses translation only (w = 0).

  if (handleWhiteLineEscape()) {
    return;
  }

  int position = 2500;

  bool ballDetected =
    readBall(position);

  debugBallDetected = ballDetected;
  debugBallPosition = position;

  if (!ballDetected) {

    if (ballWasVisible) {

      ballLostTime =
        millis();

      ballWasVisible =
        false;
    }

    searchForBall();

    return;
  }

  ballWasVisible =
    true;

  int vx =
    calculateBallStrafe(
      position
    );

  int vy =
    BALL_FORWARD_SPEED;

  debugBallPosition = position;
  debugVX = vx;
  debugVY = vy;

  driveWithGyro(
    vy,
    vx
  );

  // DEBUG (Mega UART is slower than the ESP32 USB serial path.)
  static unsigned long lastBallReportMs = 0;
  if (millis() - lastBallReportMs < 200) return;
  lastBallReportMs = millis();

  printIrReadings();
}

// ============================================================
// OPTIONAL SERIAL CONTROLS (115200 baud, Newline)
// ============================================================

bool manualMode = false;
int8_t motorTestIndex = -1;
unsigned long motorTestStartedMs = 0;
const unsigned long MOTOR_TEST_MS = 700;
const int MOTOR_TEST_PWM = 100;
char commandLine[12] = {0};
uint8_t commandLength = 0;

void printMotorDirections() {
  Serial.print(F("Directions FL/FR/BL/BR: "));
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print((motorReverseMask & (1U << i)) ? F("reversed") : F("normal"));
    if (i < 3) Serial.print('/');
  }
  Serial.println();
}

void printCommands() {
  Serial.println(F("Commands: a=AUTO, s=STOP, c=gyro recalibrate, g=green recalibrate"));
  Serial.println(F("l=show APDS readings, p=show directions, d1..d4=flip and save FL/FR/BL/BR"));
  Serial.println(F("i=show IR raw/signal and ball position, k=calibrate IR ambient"));
  Serial.println(F("t1f..t4f or t1r..t4r=test one motor for 700 ms"));
}

void processSerialCommand(const char* command) {
  if (strcmp(command, "a") == 0) {
    stopAll();
    motorTestIndex = -1;
    ballLostTime = millis();
    ballWasVisible = false;
    manualMode = false;
    Serial.println(apdsReadingsReady() ? F("AUTO") : F("AUTO waiting for four calibrated APDS readings."));
  } else if (strcmp(command, "s") == 0) {
    manualMode = true;
    motorTestIndex = -1;
    stopAll();
    Serial.println(F("STOPPED (MANUAL)"));
  } else if (strcmp(command, "p") == 0) {
    printMotorDirections();
  } else if (strcmp(command, "l") == 0) {
    printApdsReadings();
  } else if (strcmp(command, "i") == 0) {
    printIrReadings();
  } else if (strcmp(command, "k") == 0) {
    manualMode = true;
    motorTestIndex = -1;
    calibrateIrAmbient();
    Serial.println(F("Send a to resume AUTO."));
  } else if (strcmp(command, "g") == 0) {
    manualMode = true;
    motorTestIndex = -1;
    stopAll();
    calibrateApdsGreen();
    Serial.println(F("Send a to resume AUTO."));
  } else if (strcmp(command, "c") == 0) {
    manualMode = true;
    motorTestIndex = -1;
    stopAll();
    calibrateGyro();
    currentYaw = 0.0f;
    targetYaw = 0.0f;
    lastYawUpdateMs = millis();
    Serial.println(F("Send a to resume AUTO."));
  } else if (command[0] == 'd' && command[1] >= '1' &&
             command[1] <= '4' && command[2] == '\0') {
    manualMode = true;
    motorTestIndex = -1;
    stopAll();
    uint8_t mask = motorReverseMask ^ (1U << (command[1] - '1'));
    saveMotorDirections(mask);
    printMotorDirections();
    Serial.println(F("Saved in EEPROM. Send a to resume AUTO."));
  } else if (command[0] == 't' && command[1] >= '1' &&
             command[1] <= '4' &&
             (command[2] == 'f' || command[2] == 'r') &&
             command[3] == '\0') {
    manualMode = true;
    stopAll();
    motorTestIndex = command[1] - '1';
    int speed = (command[2] == 'f') ? MOTOR_TEST_PWM : -MOTOR_TEST_PWM;
    setSelectedMotor(motorTestIndex, speed);
    motorTestStartedMs = millis();
    Serial.println(F("Testing one motor; auto-stop in 700 ms."));
  } else {
    printCommands();
  }
}

void serviceSerialCommands() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      commandLine[commandLength] = '\0';
      if (commandLength > 0) processSerialCommand(commandLine);
      commandLength = 0;
    } else if (commandLength < sizeof(commandLine) - 1) {
      commandLine[commandLength++] = ch;
    } else {
      commandLength = 0;
    }
  }
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  // ----------------------------------------------------------
  // MOTOR PINS
  // ----------------------------------------------------------

  const Motor *const motors[] = {&motorFL, &motorFR, &motorBL, &motorBR};
  for (const Motor *motor : motors) {
    digitalWrite(motor->pinA, LOW);
    digitalWrite(motor->pinB, LOW);
    pinMode(motor->pinA, OUTPUT);
    pinMode(motor->pinB, OUTPUT);
  }
  stopAll();

  Serial.begin(115200);
  delay(500);
  loadMotorDirections();

  // ----------------------------------------------------------
  // I2C / APDS9960 / MPU
  // ----------------------------------------------------------

  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);

  // ----------------------------------------------------------
  // 16-LED GROUND ILLUMINATION
  // ----------------------------------------------------------

  apdsPixels.begin();
  apdsPixels.setBrightness(APDS_LIGHT_BRIGHTNESS);
  apdsPixels.fill(apdsPixels.Color(255, 255, 255));
  apdsPixels.show();
  delay(120);

  // Place all four sensors over green before powering the robot on.
  calibrateApdsGreen();

  // ----------------------------------------------------------
  // MPU
  // ----------------------------------------------------------

  mpuInit();

  calibrateGyro();
  calibrateIrAmbient();

  // ----------------------------------------------------------
  // HEADING
  // ----------------------------------------------------------

  currentYaw = 0.0;
  targetYaw = 0.0;

  lastYawUpdateMs =
    millis();

  lastPosition =
    2500;
  debugBallPosition = 2500;
  debugBallDetected = false;
  debugVX = 0;
  debugVY = 0;

  ballLostTime =
    millis();

  ballWasVisible =
    false;

  Serial.println();
  Serial.println(
    "======================================"
  );

  Serial.println(
    "vvsK Code | SIX ANALOG IR RECEIVERS"
  );

  Serial.println(
    "ARDUINO MEGA 2560 PORT"
  );

  Serial.println(
    "APDS9960 LINE SENSORS"
  );

  Serial.println(
    "======================================"
  );

  Serial.println(F("IR inputs A0, A2, A4, A6, A8, A10 (left to right)."));
  Serial.println(F("i shows readings, k captures ambient."));
  Serial.println(F("Ball position 5000 = left, 2500 = centre, 0 = right."));

  Serial.println(
    "I2C SDA = D20"
  );

  Serial.println(
    "I2C SCL = D21"
  );

  Serial.println(
    "TCA9548A = 0x70"
  );

  Serial.println(
    "APDS9960 = 0x39 / IDs AB, 9C, 9E"
  );

  Serial.println(
    "APDS CH3 FRONT / CH2 LEFT / CH1 BACK / CH0 RIGHT"
  );

  Serial.println(
    "NeoPixel = D15 / 16 LEDs / BRIGHT WHITE"
  );

  Serial.println(
    "APDS integration = about 11 ms / l shows line readings"
  );

  Serial.println(
    "Search = sideways sweep with forward steps"
  );

  Serial.println(
    "Starting..."
  );

  ballLostTime =
    millis();
}

// ============================================================
// LOOP
// ============================================================

void loop() {
  serviceSerialCommands();
  serviceAPDS();
  serviceBallSensors();

  if (manualMode) {
    if (motorTestIndex >= 0 && millis() - motorTestStartedMs >= MOTOR_TEST_MS) {
      stopAll();
      motorTestIndex = -1;
      Serial.println(F("Motor test stopped; still MANUAL."));
    }
  } else {
    followBall();
  }
}
