#pragma once

// Arduino Mega 2560, motor driver inputs A and B for each wheel.
#define FL_PWM_A 2
#define FL_PWM_B 3
#define FR_PWM_A 4
#define FR_PWM_B 5
#define BL_PWM_A 6
#define BL_PWM_B 7
#define BR_PWM_A 8
#define BR_PWM_B 9

// Default wheel directions. Bits 0..3 correspond to FL, FR, BL, BR.
// A direction previously saved in EEPROM takes precedence.
constexpr uint8_t DEFAULT_MOTOR_REVERSE_MASK = 0x04;

// Add or remove analog receiver pins to change the receiver count.
// Evenly spaced around the robot, starting at the FRONT and proceeding clockwise.
// Each entry is one conditioned analog receiver output on A0 through A15.
constexpr uint8_t IR_PINS[] = {A0, A1, A2, A3, A4, A5, A6, A7, A8};
constexpr bool IR_HIGHER_WITH_BALL = true;
constexpr uint16_t IR_ACQUIRE_COUNTS = 24;
constexpr uint16_t IR_KEEP_COUNTS = 14;

// TCA9548A channels for the four floor sensors.
constexpr uint8_t FLOOR_FRONT_CHANNEL = 0;
constexpr uint8_t FLOOR_BACK_CHANNEL = 1;
constexpr uint8_t FLOOR_LEFT_CHANNEL = 2;
constexpr uint8_t FLOOR_RIGHT_CHANNEL = 3;

// Select the installed floor sensor type.
constexpr bool FLOOR_USE_TCS34725 = true;  // false selects APDS9960

static_assert(FLOOR_FRONT_CHANNEL < 8 && FLOOR_BACK_CHANNEL < 8 &&
              FLOOR_LEFT_CHANNEL < 8 && FLOOR_RIGHT_CHANNEL < 8,
              "Floor channels must be in the range 0 to 7.");
static_assert(FLOOR_FRONT_CHANNEL != FLOOR_BACK_CHANNEL &&
              FLOOR_FRONT_CHANNEL != FLOOR_LEFT_CHANNEL &&
              FLOOR_FRONT_CHANNEL != FLOOR_RIGHT_CHANNEL &&
              FLOOR_BACK_CHANNEL != FLOOR_LEFT_CHANNEL &&
              FLOOR_BACK_CHANNEL != FLOOR_RIGHT_CHANNEL &&
              FLOOR_LEFT_CHANNEL != FLOOR_RIGHT_CHANNEL,
              "Each floor sensor needs a different TCA channel.");
