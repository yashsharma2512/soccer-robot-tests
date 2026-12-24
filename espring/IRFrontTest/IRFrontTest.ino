// Standalone ESP32 six-sensor front IR test. Serial: 115200 baud.
// Far right to far left: GPIO33, 32, 35, 34, SN/39, SP/36.
// Open ../ir_visualiser.py and select the board's COM port.
#include <Arduino.h>
#include "IrRing.h"

#if !defined(ARDUINO_ARCH_ESP32) || !defined(CONFIG_IDF_TARGET_ESP32)
#error Select ESP32 Dev Module for the classic ESP32-WROOM-32.
#endif

const uint8_t MOTOR_PINS[] = {25, 26, 16, 17, 27, 14, 18, 19};
IrRing irRing;

void stopMotors() {
  for (uint8_t pin : MOTOR_PINS) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
}

void calibrateIR() {
  stopMotors();
  Serial.println("Keep the ball away. IR ambient capture in 3 seconds.");
  delay(3000);
  irRing.calibrate();
  Serial.println("IR-only test ready. All motor inputs LOW.");
}

void publishIRTelemetry() {
  static unsigned long lastReport = 0;
  const unsigned long now = millis();
  if (now - lastReport < 100 || !irRing.fresh(now)) return;
  lastReport = now;

  // CSV: IRFRONT,detected,angle,state,acquire,keep,pin:raw:signal:ambient,...
  // Send a complete frame when space is available, keeping motor control responsive.
  char frame[256];
  int length = snprintf(
    frame, sizeof(frame), "IRFRONT,%u,%.1f,%s,%u,%u",
    unsigned(irRing.detected(now)), irRing.angle,
    "IR_TEST",
    unsigned(IrRing::acquireCounts), unsigned(IrRing::keepCounts)
  );
  if (length < 0 || size_t(length) >= sizeof(frame) - 1) return;
  for (uint8_t i = 0; i < IrRing::count; ++i) {
    const int written = snprintf(
      frame + length, sizeof(frame) - length, ",%u:%u:%u:%u",
      unsigned(IrRing::pins[i]), unsigned(irRing.raw[i]),
      unsigned(irRing.signal[i]), unsigned(irRing.baseline[i])
    );
    if (written < 0 || size_t(written) >= sizeof(frame) - length - 1) return;
    length += written;
  }
  frame[length++] = '\n';
  if (Serial.availableForWrite() >= length) {
    Serial.write(reinterpret_cast<const uint8_t *>(frame), length);
  }
}

void setup() {
  stopMotors();
  Serial.setTxBufferSize(512);
  Serial.begin(115200);
  irRing.begin();
  Serial.println("ESP32 IR FRONT TEST | s=stop, k=calibrate IR ambient");
  calibrateIR();
}

void loop() {
  if (Serial.available()) {
    switch (Serial.read()) {
      case 's':
      case 'S':
        stopMotors();
        Serial.println("IR-only test. All motor inputs LOW.");
        break;
      case 'k':
      case 'K':
        calibrateIR();
        break;
    }
  }
  irRing.service();
  publishIRTelemetry();
  delay(2);
}
