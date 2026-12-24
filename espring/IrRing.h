#pragma once

#include <Arduino.h>
#include <math.h>

class IrRing {
 public:
  static constexpr uint8_t count = 6;
  // Clockwise from the front. Each receiver needs a conditioned analog output.
  static constexpr uint8_t pins[count] = {36, 39, 34, 35, 32, 33};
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

    const uint8_t previous = (strongest + count - 1) % count;
    const uint8_t next = (strongest + 1) % count;
    // Estimate the direction using the strongest receiver and its neighbours.
    // Their axes are 60 degrees apart, including across the last-to-first seam.
    const float localRight = 0.8660254f * (int(signal[next]) - int(signal[previous]));
    const float localForward = peak + 0.5f * (signal[previous] + signal[next]);
    const float measured = strongest * 60.0f + atan2f(localRight, localForward) * RAD_TO_DEG;
    angle = confirm_ ? wrap(angle + wrap(measured - angle) / 2.0f) : wrap(measured);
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
  float angle = 0;  // Degrees clockwise from the front, in [-180, 180).

 private:
  static float wrap(float angle) {
    while (angle >= 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
  }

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
