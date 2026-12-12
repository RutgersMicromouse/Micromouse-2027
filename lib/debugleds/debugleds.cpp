#include "debugleds.h"
#include "robot_pins.h"
#include <Wire.h>

struct LedBlink {
    int loop;
    int period;
    float duty_cycle;
};

void ledSetup() {
    pinMode(PIN_LED_GREEN, OUTPUT);
    digitalWrite(PIN_LED_GREEN, LOW);
    pinMode(PIN_LED_BLUE, OUTPUT);
    digitalWrite(PIN_LED_BLUE, LOW);
}

void setGreen(bool isHigh) {
    if(isHigh) {
        digitalWrite(PIN_LED_GREEN, HIGH); 
    }
    digitalWrite(PIN_LED_GREEN, LOW); 
}

void setBlue(bool isHigh) {
    if(isHigh) {
        digitalWrite(PIN_LED_BLUE, HIGH); 
    }
    digitalWrite(PIN_LED_BLUE, LOW); 
}

void loopGreen(int loops, int period, float duty_cycle) {
    for(int i = 0; i < loops * 2; i++)
    {
        if (i % 2 == 0) 
        {
            digitalWrite(PIN_LED_GREEN, HIGH); 
            vTaskDelay(pdMS_TO_TICKS(period * duty_cycle));
        }
        else
        {
            digitalWrite(PIN_LED_GREEN, LOW); 
            vTaskDelay(pdMS_TO_TICKS(period * (1 - duty_cycle)));
        }
    }
}

void loopBlue(int loops, int period, float duty_cycle) {
    for(int i = 0; i < loops * 2; i++)
    {
        if (i % 2 == 0) 
        {
            digitalWrite(PIN_LED_BLUE, HIGH); 
            vTaskDelay(pdMS_TO_TICKS(period * duty_cycle));
        }
        else
        {
            digitalWrite(PIN_LED_BLUE, LOW); 
            vTaskDelay(pdMS_TO_TICKS(period * (1 - duty_cycle)));
        }
    }
}

void ledGreenTask(void* arg) {
    LedBlink blink = *static_cast<LedBlink*>(arg);
    delete static_cast<LedBlink*>(arg);
    loopGreen(blink.loop, blink.period, blink.duty_cycle);
    vTaskDelete(nullptr);
}

void ledBlueTask(void* arg) {
    LedBlink blink = *static_cast<LedBlink*>(arg);
    delete static_cast<LedBlink*>(arg);
    loopBlue(blink.loop, blink.period, blink.duty_cycle);
    vTaskDelete(nullptr);
}

void startLedGreenTask(int loops, int period, float duty_cycle) {
    LedBlink* blink = new LedBlink{loops, period, duty_cycle};
    xTaskCreatePinnedToCore(ledGreenTask, "ledGreen", 2048, blink, 1, nullptr, 0);
}

void startLedBlueTask(int loops, int period, float duty_cycle) {
    LedBlink* blink = new LedBlink{loops, period, duty_cycle};
    xTaskCreatePinnedToCore(ledBlueTask, "ledBlue", 2048, blink, 1, nullptr, 0);
}
