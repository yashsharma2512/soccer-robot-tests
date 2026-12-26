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

#include "RobotConfig.h"
#include "VvskFloor.h"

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


// ============================================================
// CONFIGURABLE ANALOG IR RECEIVERS
// Each pin receives the voltage output of a photodiode receiver circuit.
// Six receivers form a front arc, ordered from far right to far left.
// ============================================================

constexpr size_t IR_COUNT = sizeof(IR_PINS) / sizeof(IR_PINS[0]);
static_assert(IR_COUNT >= 3 && IR_COUNT <= 16, "Configure 3 to 16 IR receiver pins.");
static_assert(IR_COUNT == sizeof(IR_ANGLES_DEG) / sizeof(IR_ANGLES_DEG[0]), "Each IR receiver needs an angle");
constexpr unsigned long IR_POLL_INTERVAL_US = 5000;
constexpr unsigned long IR_MAX_AGE_MS = 50;
constexpr uint8_t IR_SAMPLE_SWEEPS = 2;
constexpr uint8_t IR_BASELINE_FRAMES = 32;
constexpr int IR_CENTER_POSITION = 0;  // Degrees clockwise from the front.

uint16_t irRaw[IR_COUNT] = {};
uint16_t irBaseline[IR_COUNT] = {};
uint16_t irNoiseMargin[IR_COUNT] = {};
uint16_t irSignal[IR_COUNT] = {};
uint16_t irHeldSignal[IR_COUNT] = {};
unsigned long irHeldAt[IR_COUNT] = {};
constexpr unsigned long IR_PULSE_HOLD_MS = 150;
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

// Separate from motor (0), floor (256), and heading (512) records.
constexpr int IR_EEPROM_BASE = 600;
constexpr int GYRO_EEPROM_BASE = 900;
struct StoredIR {
  uint8_t count, polarity;
  uint8_t pins[16];
  uint16_t baseline[16], margin[16];
};
static_assert(IR_EEPROM_BASE + 2 * (1 + sizeof(VvskSettings::Slot<StoredIR>)) <= GYRO_EEPROM_BASE, "IR EEPROM overlap");
bool irCalibrationReady = false;
bool gyroCalibrationReady = false;
bool gyroReadOK = false;

bool loadIRCalibration() {
  VvskSettings::Slot<StoredIR> slot;
  if (VvskSettings::latest(IR_EEPROM_BASE, slot) < 0 ||
      slot.data.count != IR_COUNT || slot.data.polarity != IR_HIGHER_WITH_BALL) return false;
  for (uint8_t i = 0; i < IR_COUNT; ++i) {
    if (slot.data.pins[i] != IR_PINS[i] || slot.data.baseline[i] > 1023 ||
        slot.data.margin[i] > 1026) return false;
  }
  for (uint8_t i = 0; i < IR_COUNT; ++i) {
    irBaseline[i] = slot.data.baseline[i];
    irNoiseMargin[i] = slot.data.margin[i];
  }
  return true;
}

bool saveIRCalibration() {
  StoredIR record = {};
  record.count = IR_COUNT;
  record.polarity = IR_HIGHER_WITH_BALL;
  for (uint8_t i = 0; i < IR_COUNT; ++i) {
    record.pins[i] = IR_PINS[i];
    record.baseline[i] = irBaseline[i];
    record.margin[i] = irNoiseMargin[i];
  }
  return VvskSettings::save(IR_EEPROM_BASE, record);
}

// ============================================================
// BALL FOLLOW SPEEDS
// ============================================================

const int BALL_FORWARD_SPEED = 150;
const int BALL_STRAFE_SPEED = 130;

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

bool loadGyroCalibration() {
  VvskSettings::Slot<float> slot;
  if (VvskSettings::latest(GYRO_EEPROM_BASE, slot) < 0 ||
      !isfinite(slot.data) || fabsf(slot.data) > 32767) return false;
  gyroZBiasRaw = slot.data;
  return true;
}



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
  Wire.clearWireTimeoutFlag();
  gyroReadOK = Wire.endTransmission(false) == 0;
  if (gyroReadOK) gyroReadOK = Wire.requestFrom(uint8_t(MPU_ADDR), uint8_t(2)) == 2;
  gyroReadOK = gyroReadOK && !Wire.getWireTimeoutFlag();

  if (gyroReadOK && Wire.available() >= 2) {

    uint8_t highByte = Wire.read();
    uint8_t lowByte = Wire.read();

    return (int16_t)((highByte << 8) | lowByte);
  }

  gyroReadOK = false;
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

    int16_t raw = readGyroZRaw();
    if (!gyroReadOK) {
      Serial.println(F("Gyro read failed. Calibration not saved."));
      gyroCalibrationReady = false;
      return;
    }
    sum += raw;
    delay(3);
  }

  gyroZBiasRaw =
    (float)sum / samples;

  Serial.print("Gyro Z bias = ");
  Serial.println(gyroZBiasRaw);

  gyroCalibrationReady = VvskSettings::save(GYRO_EEPROM_BASE, gyroZBiasRaw);
  Serial.println(gyroCalibrationReady ? F("Gyro saved.") : F("Gyro EEPROM save failed."));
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
  if (!gyroReadOK) {
    gyroCalibrationReady = false;
    stopAll();
    return;
  }

  float gyroZ =
    (raw - gyroZBiasRaw) / GYRO_SENS;

  currentYaw +=
    gyroZ * dt;
}

// ============================================================
// YAW ERROR
// ============================================================

float getYawError() {

  return VvskSettings::wrap(currentYaw - targetYaw);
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

bool irCandidate = false;
unsigned long irCandidateSinceMs = 0;
constexpr unsigned long IR_ACQUIRE_CONFIRM_MS = 30;
constexpr unsigned long IR_LOSS_CONFIRM_MS = 150;

void calibrateIrAmbient() {
  stopAll();
  Serial.println(F("Calibrating IR ambient in 3 seconds. Keep the ball away."));
  delay(3000);
  uint32_t sums[IR_COUNT] = {};
  uint16_t low[IR_COUNT];
  for (uint8_t sensor = 0; sensor < IR_COUNT; ++sensor) low[sensor] = 1023;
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
    irHeldSignal[sensor] = 0;
    irHeldAt[sensor] = 0;
  }
  irPeak = 0;
  irBallVisible = false;
  irCandidate = false;
  irCandidateSinceMs = millis();
  irFrameReady = false;
  lastPosition = IR_CENTER_POSITION;
  irCalibrationReady = saveIRCalibration();
  Serial.println(irCalibrationReady ? F("IR ambient saved.") : F("IR EEPROM save failed."));
}

void serviceBallSensors() {
  const unsigned long now = micros();
  if (now - lastIrPollUs < IR_POLL_INTERVAL_US) return;
  lastIrPollUs = now;
  sampleIrFrame();
  if (irFrameReady && millis() - lastIrSampleMs > IR_MAX_AGE_MS) {
    irBallVisible = false;
    irCandidate = false;
    irCandidateSinceMs = millis();
    memset(irHeldSignal, 0, sizeof(irHeldSignal));
  }

  irPeak = 0;
  uint8_t strongest = 0;
  for (uint8_t sensor = 0; sensor < IR_COUNT; ++sensor) {
    int change = int(irRaw[sensor]) - int(irBaseline[sensor]);
    if (!IR_HIGHER_WITH_BALL) change = -change;
    change -= int(irNoiseMargin[sensor]);
    const uint16_t current = change > 0 ? uint16_t(change) : 0;
    const unsigned long sampleTime = millis();
    if (irHeldSignal[sensor] && sampleTime - irHeldAt[sensor] >= IR_PULSE_HOLD_MS) {
      irHeldSignal[sensor] = 0;
    }
    if (current >= IR_KEEP_COUNTS && current > irHeldSignal[sensor]) {
      irHeldSignal[sensor] = current;
      irHeldAt[sensor] = sampleTime;
    }
    irSignal[sensor] = irHeldSignal[sensor];
    if (irSignal[sensor] > irPeak) {
      irPeak = irSignal[sensor];
      strongest = sensor;
    }
  }

  const uint16_t threshold = irBallVisible ? IR_KEEP_COUNTS : IR_ACQUIRE_COUNTS;
  const bool detected = irPeak >= threshold;
  const unsigned long nowMs = millis();
  if (detected != irCandidate) {
    irCandidate = detected;
    irCandidateSinceMs = nowMs;
  }
  if (detected) {
    // Only use adjacent sensors: the ends of the front arc do not wrap.
    const uint8_t first = strongest == 0 ? 0 : strongest - 1;
    const uint8_t last = strongest + 1 < IR_COUNT ? strongest + 1 : strongest;
    float weightedAngle = 0.0f;
    uint32_t strengthSum = 0;
    for (uint8_t sensor = first; sensor <= last; ++sensor) {
      weightedAngle += float(irSignal[sensor]) * IR_ANGLES_DEG[sensor];
      strengthSum += irSignal[sensor];
    }
    if (strengthSum) {
      const float position = weightedAngle / strengthSum;
      lastPosition = irBallVisible
        ? int(lastPosition + (position - lastPosition) * 0.5f)
        : int(position);
    }
  }
  const unsigned long confirmMs = irCandidate ? IR_ACQUIRE_CONFIRM_MS : IR_LOSS_CONFIRM_MS;
  if (irBallVisible != irCandidate && nowMs - irCandidateSinceMs >= confirmMs) {
    irBallVisible = irCandidate;
  }
  lastIrSampleMs = nowMs;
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
  Serial.print(detected ? F(" | BALL angle=") : F(" | NO BALL last angle="));
  Serial.println(position);
}

// ============================================================
// BALL STRAFE
// ============================================================

// ============================================================
// SEARCH
// ============================================================

void searchForBall() {
  // followBall() already checked the IR sensor this loop. Search keeps
  // translating and checks for the ball again on the next loop.
  unsigned long elapsed =
    (millis() - ballLostTime) % SEARCH_CYCLE_TIME;

  // Search toward the last known side.
  int side = (lastPosition < 0) ? -1 : 1;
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

bool greenDetectionEnabled = true;

void followBall() {

  if (!gyroCalibrationReady || !irCalibrationReady || (greenDetectionEnabled && !apdsReadingsReady()) || !irFrameReady || millis() - lastIrSampleMs > IR_MAX_AGE_MS) {
    stopAll();
    return;
  }

  // Boundary protection comes first.
  // GREEN is learned automatically; anything else is WHITE.
  // Escape uses translation only (w = 0).

  int escapeForward, escapeRight;
  if (greenDetectionEnabled && floorEscape(escapeForward, escapeRight)) {
    debugVX = escapeRight;
    debugVY = escapeForward;
    driveWithGyro(escapeForward, escapeRight);
    return;
  }

  int position = IR_CENTER_POSITION;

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

  float radians = position * PI / 180.0f;
  int vx = int(BALL_STRAFE_SPEED * sinf(radians));
  int vy = int(BALL_FORWARD_SPEED * cosf(radians));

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
  Serial.println(F("Commands: cal=calibration mode, a=AUTO, s=STOP, c=gyro, g/v=green, h=heading"));
  Serial.println(F("l=show APDS readings, p=show directions, d1..d4=flip and save FL/FR/BL/BR"));
  Serial.println(F("n=ball test without green detection; a=normal AUTO with green detection"));
  Serial.println(F("i=show IR raw/signal and ball position, k=calibrate IR ambient"));
  Serial.println(F("t1f..t4f or t1r..t4r=test one motor for 700 ms"));
}

void processSerialCommand(const char* command) {
  if (strcmp(command, "cal") == 0) {
    manualMode = true;
    motorTestIndex = -1;
    stopAll();
    Serial.println(F("CAL MODE: c gyro, g green, k IR, h heading, a AUTO."));
  } else if (strcmp(command, "n") == 0) {
    stopAll();
    motorTestIndex = -1;
    ballLostTime = millis();
    ballWasVisible = false;
    greenDetectionEnabled = false;
    manualMode = false;
    Serial.println(F("BALL TEST: green detection OFF. Send s to stop or a for normal AUTO."));
  } else if (strcmp(command, "a") == 0) {
    stopAll();
    greenDetectionEnabled = true;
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
  } else if (strcmp(command, "h") == 0) {
    manualMode = true;
    motorTestIndex = -1;
    stopAll();
    targetYaw = VvskSettings::wrap(currentYaw);
    Serial.println(VvskSettings::saveHeading(targetYaw) ? F("Heading saved. Send a for AUTO.") : F("Heading EEPROM save failed."));
  } else if (strcmp(command, "g") == 0 || strcmp(command, "v") == 0) {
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

  beginFloor();

  // ----------------------------------------------------------
  // MPU
  // ----------------------------------------------------------

  mpuInit();

  gyroCalibrationReady = loadGyroCalibration();
  if (gyroCalibrationReady) Serial.println(F("Loaded gyro calibration."));
  else calibrateGyro();
  irCalibrationReady = loadIRCalibration();
  if (irCalibrationReady) Serial.println(F("Loaded IR calibration."));
  else calibrateIrAmbient();

  // ----------------------------------------------------------
  // HEADING
  // ----------------------------------------------------------

  currentYaw = 0.0;
  targetYaw = VvskSettings::startupHeading();

  lastYawUpdateMs =
    millis();

  lastPosition =
    IR_CENTER_POSITION;
  debugBallPosition = IR_CENTER_POSITION;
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
    "Generic APDS Soccer | ANALOG IR RECEIVERS"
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

  Serial.print(F("IR receiver count: ")); Serial.println(IR_COUNT);
  Serial.println(F("i shows readings, k captures ambient."));
  Serial.println(F("Ball angle: 0 front, +90 right, +/-180 back, -90 left."));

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
    "APDS9960 = 0x39 / IDs AB, 9C, 9E, A8"
  );

  Serial.println(
    "APDS CH3 FRONT / CH2 LEFT / CH1 BACK / CH0 RIGHT"
  );

  Serial.println(
    "NeoPixel = D11 / 16 LEDs / BRIGHT WHITE"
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
  if (millis() - lastYawUpdateMs >= 5) updateYaw();
  serviceSerialCommands();
  if (greenDetectionEnabled) serviceAPDS();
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
