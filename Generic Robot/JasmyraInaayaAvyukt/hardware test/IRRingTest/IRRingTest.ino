#include <Arduino.h>
#include <math.h>
#include "RobotConfig.h"

#if !defined(__AVR_ATmega2560__)
#error Select Arduino Mega 2560.
#endif
constexpr size_t IR_COUNT = sizeof(IR_PINS) / sizeof(IR_PINS[0]);
static_assert(IR_COUNT >= 3 && IR_COUNT <= 16, "Configure 3 to 16 receivers");
constexpr unsigned long IR_POLL_INTERVAL_US = 5000;
constexpr unsigned long IR_MAX_AGE_MS = 50;
constexpr uint8_t IR_SAMPLE_SWEEPS = 2, IR_BASELINE_FRAMES = 32;
constexpr int IR_CENTER_POSITION = 0;
uint16_t irRaw[IR_COUNT] = {}, irBaseline[IR_COUNT] = {}, irNoiseMargin[IR_COUNT] = {}, irSignal[IR_COUNT] = {}, irPeak = 0;
uint16_t irHeldSignal[IR_COUNT] = {};
unsigned long irHeldAt[IR_COUNT] = {};
constexpr unsigned long IR_PULSE_HOLD_MS = 150;
unsigned long lastIrPollUs = 0, lastIrSampleMs = 0;
bool irFrameReady = false, irBallVisible = false;
int lastPosition = 0;
namespace VvskSettings {
float wrap(float angle) {
  angle = fmodf(angle, 360.0f);
  if (angle > 180) angle -= 360;
  if (angle < -180) angle += 360;
  return angle;
}
}
void stopAll() {}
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
  Serial.println(F("Calibrating IR ambient. Keep the ball away from the sensors."));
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
  Serial.println(F("IR ambient calibration complete."));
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
    // Use the strongest receiver and its circular neighbours.
    const uint8_t neighbours[] = {
      uint8_t((strongest + IR_COUNT - 1) % IR_COUNT),
      strongest,
      uint8_t((strongest + 1) % IR_COUNT)
    };
    float right = 0.0f, forward = 0.0f;
    for (uint8_t sensor : neighbours) {
      float angle = 2.0f * PI * sensor / IR_COUNT;
      right += irSignal[sensor] * sinf(angle);
      forward += irSignal[sensor] * cosf(angle);
    }
    if (right != 0.0f || forward != 0.0f) {
      float position = atan2f(right, forward) * 180.0f / PI;
      float difference = VvskSettings::wrap(position - lastPosition);
      lastPosition = irBallVisible
        ? int(VvskSettings::wrap(lastPosition + difference * 0.5f))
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


void setup() {
  const uint8_t pins[] = {FL_PWM_A, FL_PWM_B, FR_PWM_A, FR_PWM_B, BL_PWM_A, BL_PWM_B, BR_PWM_A, BR_PWM_B};
  for (uint8_t pin : pins) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }
  Serial.begin(115200);
  Serial.println(F("Keep the ball away. Calibrating in 3 seconds."));
  delay(3000);
  calibrateIrAmbient();
}
void loop() {
  if (Serial.available() && Serial.read() == 'k') calibrateIrAmbient();
  serviceBallSensors();
  static unsigned long lastReport = 0;
  if (irFrameReady && millis() - lastReport >= 100) {
    lastReport = millis();
    // CSV: RING,detected,angle,pin:raw:signal,...
    Serial.print(F("RING,"));
    Serial.print(irBallVisible ? 1 : 0); Serial.print(',');
    Serial.print(lastPosition);
    for (uint8_t i = 0; i < IR_COUNT; ++i) {
      Serial.print(','); Serial.print(IR_PINS[i] - A0); Serial.print(':');
      Serial.print(irRaw[i]); Serial.print(':'); Serial.print(irSignal[i]);
    }
    Serial.println();
  }
}
