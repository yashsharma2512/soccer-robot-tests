// vvsK Mega 2560. MPU on the main I2C bus: SDA D20, SCL D21, address 0x68.
// Face the direction of travel before power-up. Keep still during calibration.
// Drives automatically after calibration. Optional Serial Monitor: 115200, New Line.
#include "VvskFloor.h"
#include <EEPROM.h>
#include <Wire.h>
#include <MPU6050_light.h>

#if !defined(__AVR_ATmega2560__)
#error Select Arduino Mega or Mega 2560.
#endif

// Wheels in front-left, front-right, back-left, back-right order.
constexpr uint8_t pins[][2] = {{7, 9}, {2, 4}, {3, 5}, {8, 10}};
constexpr uint8_t mpuAddress = 0x68;
constexpr int testPwm = 100;
constexpr unsigned long pulseMs = 500;
MPU6050 mpu(Wire);
uint8_t reverseMask = 0x04;
char motion = 0;
unsigned long startedMs, sampledMs, reportedMs;
float targetYaw, lockedYaw, bootYaw;
enum class FloorState { Waiting, Green, Escape };
FloorState floorState = FloorState::Waiting;
bool aligning;
constexpr float alignedDegrees = 5.0f;
constexpr float realignDegrees = 15.0f;
constexpr int minPivotPwm = 65;
int correction;
char pendingCommand;
bool discardLine;

void setWheel(uint8_t i, int pwm) {
  if (bitRead(reverseMask, i)) pwm = -pwm;
  uint8_t activePin = pwm < 0 ? 1 : 0;
  analogWrite(pins[i][1 - activePin], 0);
  analogWrite(pins[i][activePin], abs(pwm));
}

void stopMotors() {
  motion = 0;
  correction = 0;
  for (uint8_t i = 0; i < 4; ++i) setWheel(i, 0);
}

void gyroFault() {
  stopMotors();
  Serial.println(F("MPU fault. Check power, SDA D20, SCL D21 and 0x68, then reset."));
  for (;;) delay(100);
}

void sampleYaw() {
  // MPU6050_light's update() has no status return. Also check the device ACK.
  Wire.beginTransmission(mpuAddress);
  if (Wire.endTransmission() != 0 || Wire.getWireTimeoutFlag()) gyroFault();
  mpu.update();
  if (Wire.getWireTimeoutFlag() || !isfinite(mpu.getAngleZ())) gyroFault();
}

void updateDrive() {
  if (motion >= '1' && motion <= '8') {
    setWheel((motion - '1') % 4, motion <= '4' ? testPwm : -testPwm);
    return;
  }
  int forward = 0, strafe = 0, turn = 0;
  switch (motion) {
    case 'g':
    case 'w': forward = testPwm; break;
    case 'b': forward = -testPwm; break;
    case 'a': strafe = -testPwm; break;
    case 'd': strafe = testPwm; break;
    case 'q': turn = -testPwm; break;
    case 'e': turn = testPwm; break;
    default: return;
  }
  bool escaping = false;
  if (motion == 'g') {
    if (!apdsReadingsReady()) {
      floorState = FloorState::Waiting;
      correction = 0;
      for (uint8_t i = 0; i < 4; ++i) setWheel(i, 0);
      return;
    }
    int escapeForward, escapeRight;
    escaping = floorEscape(escapeForward, escapeRight);
    floorState = escaping ? FloorState::Escape : FloorState::Green;
    if (escaping) {
      forward = escapeForward;
      strafe = escapeRight;
    }
  }
  if (forward || strafe) {
    float error = fmodf(mpu.getAngleZ() - targetYaw, 360.0f);
    if (error > 180) error -= 360;
    if (error < -180) error += 360;
    correction = constrain(int(error * 2.5f), -80, 80);
    if (motion == 'g' && !escaping) {
      // Separate thresholds prevent chatter between pivoting and driving.
      if (fabsf(error) <= alignedDegrees) aligning = false;
      if (fabsf(error) >= realignDegrees) aligning = true;
      if (aligning) {
        forward = 0;
        if (abs(correction) < minPivotPwm) {
          correction = error > 0 ? minPivotPwm : -minPivotPwm;
        }
      }
    }
    turn = correction;
  }
  int wheel[] = {forward + strafe + turn, forward - strafe - turn,
                 forward - strafe + turn, forward + strafe - turn};
  int peak = 255;
  for (int pwm : wheel) peak = max(peak, abs(pwm));
  for (uint8_t i = 0; i < 4; ++i) setWheel(i, wheel[i] * 255L / peak);
}

void report() {
  Serial.print(F("yaw=")); Serial.print(mpu.getAngleZ(), 1);
  Serial.print(F(" lock=")); Serial.print(lockedYaw, 1);
  if (motion == 'g') {
    if (floorState == FloorState::Waiting) Serial.print(F(" FLOOR_WAIT"));
    else if (floorState == FloorState::Escape) Serial.print(F(" LINE_ESCAPE"));
    else Serial.print(aligning ? F(" ALIGN") : F(" GREEN DRIVE"));
  }
  Serial.print(F(" target=")); Serial.print(targetYaw, 1);
  Serial.print(F(" correction=")); Serial.println(correction);
}

void executeCommand(char cmd) {
  if (cmd == 'p') {
    report();
    return;
  }
  if (cmd == 'l') {
    printApdsReadings();
    return;
  }
  if (cmd == 'v') {
    stopMotors();
    calibrateApdsGreen();
    Serial.println(F("Send g to resume heading drive."));
    return;
  }
  if (cmd == 'h') {
    stopMotors();
    sampleYaw();
    targetYaw = lockedYaw = mpu.getAngleZ();
    Serial.println(VvskSettings::saveHeading(lockedYaw - bootYaw) ? F("Heading saved.") : F("Heading EEPROM save failed."));
    report();
    return;
  }
  if (!strchr("12345678wbadeqg", cmd)) {
    Serial.println(F("Use 1-8, w/b/a/d, q/e, h, g, p or s."));
    return;
  }
  if (motion) return;
  sampleYaw();
  aligning = cmd == 'g';
  targetYaw = aligning ? lockedYaw : mpu.getAngleZ();
  motion = cmd;
  startedMs = millis();
  reportedMs = startedMs;
  updateDrive();
  report();
}

void readCommands() {
  for (uint8_t n = 0; n < 32 && Serial.available(); ++n) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (pendingCommand && !discardLine) executeCommand(pendingCommand);
      pendingCommand = 0;
      discardLine = false;
    } else if (c == 's' || c == 'S') {
      stopMotors();
      Serial.println(F("Stopped."));
      discardLine = true;
    } else if (!discardLine) {
      if (pendingCommand) {
        stopMotors();
        discardLine = true;
        Serial.println(F("Send one command per line."));
      } else {
        pendingCommand = c;
      }
    }
  }
}

void setup() {
  for (const auto &wheel : pins) {
    for (uint8_t pin : wheel) {
      digitalWrite(pin, LOW);
      pinMode(pin, OUTPUT);
    }
  }
  stopMotors();
  uint8_t saved = EEPROM.read(1);
  if (EEPROM.read(0) == 0xA5 && saved <= 0x0F) reverseMask = saved;
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);
  Serial.println(F("Keep still. Heading drive starts after gyro calibration."));
  delay(1000);
  if (mpu.begin(0, 0) || Wire.getWireTimeoutFlag()) gyroFault();
  beginFloor();
  mpu.calcOffsets(true, false);
  sampleYaw();
  bootYaw = mpu.getAngleZ();
  targetYaw = lockedYaw = bootYaw + VvskSettings::startupHeading();
  aligning = true;
  motion = 'g';
  Serial.println(F("AUTO: heading drive with floor detection. s=stop, v=save green, l=floor."));
  Serial.println(F("When stopped: 1-4 FL/FR/BL/BR forward, 5-8 reverse."));
  Serial.println(F("h: lock current facing. g: align then drive continuously. s: stop."));
  Serial.println(F("w/b forward/back, a/d left/right, q/e turn. p yaw, s stop. 500 ms pulses."));
}

void loop() {
  serviceAPDS();
  readCommands();
  unsigned long now = millis();
  if (motion && motion != 'g' && now - startedMs >= pulseMs) {
    stopMotors();
    Serial.println(F("Pulse complete."));
  }
  if (now - sampledMs >= 10) {
    sampledMs = now;
    sampleYaw();
    if (motion) updateDrive();
  }
  if (motion && now - reportedMs >= 100) {
    reportedMs = now;
    report();
  }
}
