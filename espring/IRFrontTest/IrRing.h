#pragma once

#include <Arduino.h>
#include <math.h>

class IrRing {
 public:
  static constexpr uint8_t count = 6;
  // Across the front, from the robot's far right to its far left.
  static constexpr uint8_t pins[count] = {33, 32, 35, 34, 39, 36};
  // Starting estimates. Adjust to the actual receiver mounting angles.
  // Positive is right, negative is left. Use angles within [-90, 90].
  static constexpr float anglesDegrees[count] = {75, 45, 15, -15, -45, -75};
  static constexpr bool higherWithBall = true;
  static constexpr uint16_t acquireCounts = 96;
  static constexpr uint16_t keepCounts = 56;

  void begin() {
    analogReadResolution(12);
    for (uint8_t pin : pins) analogSetPinAttenuation(pin, ADC_11db);
  }

  // The caller stops the motors before capturing ambient light.
  void calibrate() {
    uint32_t sums[count] = {};
    uint16_t low[count];
    uint16_t high[count] = {};
    for (uint16_t &level : low) level = 4095;
    constexpr uint8_t frames = 32;
    for (uint8_t frame = 0; frame < frames; ++frame) {
      sample();
      for (uint8_t i = 0; i < count; ++i) {
        sums[i] += raw[i];
        if (raw[i] < low[i]) low[i] = raw[i];
        if (raw[i] > high[i]) high[i] = raw[i];
      }
      delay(5);
    }
    for (uint8_t i = 0; i < count; ++i) {
      baseline[i] = sums[i] / frames;
      const uint16_t noise = higherWithBall ? high[i] - baseline[i] : baseline[i] - low[i];
      margin_[i] = noise + 12;
      signal[i] = 0;
    }
    peak = 0;
    angle = 0;
    strongest = 0;
    ready_ = visible_ = false;
    confirm_ = 0;
  }

  void service() {
    const uint32_t now = millis();
    if (ready_ && uint32_t(now - lastFrame_) < 20) return;
    if (!fresh(now)) {
      confirm_ = 0;
      visible_ = false;
    }
    sample();
    lastFrame_ = millis();
    ready_ = true;

    peak = 0;
    strongest = 0;
    for (uint8_t i = 0; i < count; ++i) {
      const int delta = int(raw[i]) - int(baseline[i]);
      const int corrected = (higherWithBall ? delta : -delta) - margin_[i];
      signal[i] = corrected > 0 ? uint16_t(corrected) : 0;
      if (signal[i] > peak) {
        peak = signal[i];
        strongest = i;
      }
    }

    if (peak < (visible_ ? keepCounts : acquireCounts)) {
      confirm_ = 0;
      visible_ = false;
      return;
    }

    // Only adjacent receivers contribute to the strongest receiver's estimate.
    // Each outer receiver has one neighbour.
    const uint8_t first = strongest == 0 ? 0 : strongest - 1;
    const uint8_t last = strongest + 1 < count ? strongest + 1 : strongest;
    float weightedAngle = 0;
    uint32_t strengthSum = 0;
    for (uint8_t i = first; i <= last; ++i) {
      weightedAngle += signal[i] * anglesDegrees[i];
      strengthSum += signal[i];
    }
    const float measured = weightedAngle / strengthSum;
    angle = confirm_ ? angle + (measured - angle) / 2.0f : measured;
    if (confirm_ < 2) ++confirm_;
    visible_ = confirm_ == 2;
  }

  bool fresh(uint32_t now) const { return ready_ && uint32_t(now - lastFrame_) <= 100; }
  bool detected(uint32_t now) const { return visible_ && fresh(now); }

  uint16_t raw[count] = {};
  uint16_t baseline[count] = {};
  uint16_t signal[count] = {};
  uint16_t peak = 0;
  uint8_t strongest = 0;
  float angle = 0;  // Estimated front bearing. Positive right, negative left.

 private:
  void sample() {
    for (uint8_t i = 0; i < count; ++i) {
      const int first = analogRead(pins[i]);
      raw[i] = (first + analogRead(pins[i])) / 2;
    }
  }

  uint16_t margin_[count] = {};
  uint32_t lastFrame_ = 0;
  uint8_t confirm_ = 0;
  bool ready_ = false;
  bool visible_ = false;
};

constexpr uint8_t IrRing::pins[IrRing::count];
constexpr float IrRing::anglesDegrees[IrRing::count];
