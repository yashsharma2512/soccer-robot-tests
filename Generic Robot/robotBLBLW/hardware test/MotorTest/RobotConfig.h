#pragma once

// Arduino Mega 2560, motor driver inputs A and B for each wheel.
// Arduino Mega 2560, motor driver inputs A and B for each wheel.
#define FL_PWM_A 3
#define FL_PWM_B 4
#define FR_PWM_A 7
#define FR_PWM_B 8
#define BL_PWM_A 5
#define BL_PWM_B 6
#define BR_PWM_A 9
#define BR_PWM_B 10

// Default wheel directions. Bits 0..3 correspond to FL, FR, BL, BR.
// A direction previously saved in EEPROM takes precedence.
constexpr uint8_t DEFAULT_MOTOR_REVERSE_MASK = 0x04;

// Add or remove analog receiver pins to change the receiver count.
// Evenly spaced around the robot, starting at the FRONT and proceeding clockwise.
// Each entry is one conditioned analog receiver output on A0 through A15.
constexpr uint8_t IR_PINS[] = {A0, A1, A2, A3, A4, A5, A6, A7, A9};
constexpr bool IR_HIGHER_WITH_BALL = true;
constexpr uint16_t IR_ACQUIRE_COUNTS = 8;
constexpr uint16_t IR_KEEP_COUNTS = 5;
