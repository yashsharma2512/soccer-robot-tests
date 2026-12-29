#pragma once

// Arduino Mega 2560, motor driver inputs A and B for each wheel.
#define FL_PWM_A 7
#define FL_PWM_B 9
#define FR_PWM_A 2
#define FR_PWM_B 4
#define BL_PWM_A 3
#define BL_PWM_B 5
#define BR_PWM_A 8
#define BR_PWM_B 10

// Default wheel directions. Bits 0..3 correspond to FL, FR, BL, BR.
// A direction previously saved in EEPROM takes precedence.
constexpr uint8_t DEFAULT_MOTOR_REVERSE_MASK = 0x04;

// Six conditioned analog receivers across the front: far left to far right.
// Adjust the angle estimates to match the actual mounting. Positive is right.
constexpr uint8_t IR_PINS[] = {A0, A2, A4, A6, A8, A10};
constexpr int8_t IR_ANGLES_DEG[] = {-75, -45, -15, 15, 45, 75};
constexpr bool IR_HIGHER_WITH_BALL = true;
constexpr uint16_t IR_ACQUIRE_COUNTS = 24;
constexpr uint16_t IR_KEEP_COUNTS = 14;
