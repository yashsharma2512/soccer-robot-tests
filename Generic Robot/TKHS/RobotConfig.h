#pragma once

// Arduino Mega 2560, motor driver inputs A and B for each wheel.
#define FL_PWM_A 9
#define FL_PWM_B 8
#define FR_PWM_A 7
#define FR_PWM_B 6
#define BL_PWM_A 2
#define BL_PWM_B 3
#define BR_PWM_A 4
#define BR_PWM_B 5

// Default wheel directions. Bits 0..3 correspond to FL, FR, BL, BR.
// A direction previously saved in EEPROM takes precedence.
constexpr uint8_t DEFAULT_MOTOR_REVERSE_MASK = 0x04;

// Six conditioned analog receivers across the front: far right to far left.
// Adjust the angle estimates to match the actual mounting. Positive is right.
constexpr uint8_t IR_PINS[] = {A0, A1, A2, A3, A4, A5};
constexpr int8_t IR_ANGLES_DEG[] = {75, 45, 15, -15, -45, -75};
constexpr bool IR_HIGHER_WITH_BALL = true;
constexpr uint16_t IR_ACQUIRE_COUNTS = 8;
constexpr uint16_t IR_KEEP_COUNTS = 5;
