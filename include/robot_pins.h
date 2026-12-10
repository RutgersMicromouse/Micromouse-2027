#pragma once

#include <Arduino.h>

// Pin map from the updated CHEESIEEE schematic (ESP32-S3-N16R8).
// Program and open the serial monitor on the DevKit UART USB port.
// GPIO20 is the right encoder, so the native USB port is not used for Serial.

// I2C bus shared by the Motoron, three VL53L1X sensors, and the BNO08x.
#define PIN_I2C_SDA 8
#define PIN_I2C_SCL 9

// VL53L1X XSHUT. Front = GPIO4, right = GPIO1, left = GPIO5.
#define PIN_TOF_FRONT_XSHUT 4
#define PIN_TOF_RIGHT_XSHUT 1
#define PIN_TOF_LEFT_XSHUT  5

// Quadrature encoders. A/B follow LEN1/LEN2 and REN1/REN2.
// Swap a pair in this file if that wheel counts backward.
#define PIN_ENC_LEFT_A  13
#define PIN_ENC_LEFT_B  14
#define PIN_ENC_RIGHT_A 21
#define PIN_ENC_RIGHT_B 20

// Motoron M2T256. Reset is active-low. Error is open-drain, active-low.
#define PIN_MOTORON_RST 12
#define PIN_MOTORON_ERR 11

// BNO08x. The firmware polls I2C, so these stay unused.
#define PIN_IMU_INT 38
#define PIN_IMU_RST 39

// RGB LEDs are active-high (pin -> resistor -> LED -> GND).
// GPIO35, GPIO36, and GPIO37 stay open. They belong to the octal PSRAM.
#define PIN_LED_RED   0
#define PIN_LED_GREEN 45
#define PIN_LED_BLUE  48

// Override the board's LED_BUILTIN only after pins_arduino.h has declared it.
// Defining it earlier turns that declaration into "static const uint8_t 0".
#ifdef LED_BUILTIN
#undef LED_BUILTIN
#endif
#define LED_BUILTIN PIN_LED_GREEN

// After this, Serial.print in this file's translation unit also feeds the website.
#include "dashboard_serial.h"
