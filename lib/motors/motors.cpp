#include "robot_pins.h"
#include "motors.h"
#include <Motoron.h>

MotoronI2C mc;

Encoder::Encoder(int pinA, int pinB) : pinA_(pinA), pinB_(pinB) {}

void Encoder::begin() {
    ESP32Encoder::useInternalWeakPullResistors = puType::up;
    device_.attachFullQuad(pinA_, pinB_);
    device_.setFilter(100);
    device_.clearCount();
}

long Encoder::read() {
    return static_cast<long>(device_.getCount());
}

void Encoder::write(long value) {
    device_.setCount(value);
}

Encoder encLeft(PIN_ENC_LEFT_A, PIN_ENC_LEFT_B);
Encoder encRight(PIN_ENC_RIGHT_A, PIN_ENC_RIGHT_B);

void motorSetup() {
    pinMode(PIN_MOTORON_RST, OUTPUT);
    pinMode(PIN_MOTORON_ERR, INPUT_PULLUP);
    digitalWrite(PIN_MOTORON_RST, LOW);
    delay(2);
    digitalWrite(PIN_MOTORON_RST, HIGH);
    delay(10);

    encLeft.begin();
    encRight.begin();

    mc.reinitialize();
    mc.disableCrc();
    mc.clearResetFlag();

    mc.setMaxAcceleration(1, 200);
    mc.setMaxAcceleration(2, 200);
    mc.setMaxDeceleration(1, 200);
    mc.setMaxDeceleration(2, 200);

    if (digitalRead(PIN_MOTORON_ERR) == LOW) {
        Serial.println("MOTORON ERR is low");
    }
    Serial.println("MOTOR SETUP DONE");
}

void updateRightEncoder() {}
void updateLeftEncoder() {}

void setLeftPWM(int PWM) {
    mc.setSpeed(1, PWM);
}

void setRightPWM(int PWM) {
    mc.setSpeed(2, -PWM);
}
