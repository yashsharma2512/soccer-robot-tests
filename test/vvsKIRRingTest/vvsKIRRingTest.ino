// vvsK six-channel analog IR test for Arduino Mega 2560.
// Serial Monitor: 115200 baud. Send k with the ball away to recalibrate.
#include <Arduino.h>

#if !defined(__AVR_ATmega2560__)
#error Select Arduino Mega 2560.
#endif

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

void reportIr() {
  for (uint8_t i = 0; i < IR_COUNT; ++i) {
    Serial.print('A');
    Serial.print(IR_PINS[i] - A0);
    Serial.print('=');
    Serial.print(irRaw[i]);
    Serial.print('/');
    Serial.print(irSignal[i]);
    Serial.print(' ');
  }
  Serial.print(F("peak="));
  Serial.print(irPeak);
  int position;
  if (readBall(position)) {
    Serial.print(F(" BALL pos="));
    Serial.println(position);
  } else {
    Serial.println(F(" NO BALL"));
  }
}

void setup() {
  // Hold the eight vvsK motor driver inputs low for the entire test.
  const uint8_t motorPins[] = {7, 9, 2, 4, 3, 5, 8, 10};
  for (uint8_t pin : motorPins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  Serial.begin(115200);
  Serial.println(F("Keep the ball away. Ambient calibration starts in 3 seconds."));
  delay(3000);
  calibrateIrAmbient();
  Serial.println(F("Each channel shows raw/signal. Left=5000, center=2500, right=0."));
}

void loop() {
  if (Serial.available() && Serial.read() == 'k') calibrateIrAmbient();
  serviceBallSensors();
  static unsigned long lastReportMs = 0;
  const unsigned long now = millis();
  if (irFrameReady && now - lastReportMs >= 150) {
    lastReportMs = now;
    reportIr();
  }
}
