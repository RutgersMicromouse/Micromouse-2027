#pragma once

#include <ESP32Encoder.h>

// Same read()/write() calls the rest of the firmware used with the Teensy Encoder library.
class Encoder {
public:
    Encoder(int pinA, int pinB);
    void begin();
    long read();
    void write(long value);

private:
    int pinA_;
    int pinB_;
    ESP32Encoder device_;
};

extern Encoder encLeft;
extern Encoder encRight;

void motorSetup();

void updateRightEncoder();
void updateLeftEncoder();

void setLeftPWM(int PWM);
void setRightPWM(int PWM);
