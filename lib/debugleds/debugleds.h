#pragma once

void ledSetup();
void setGreen(bool isHigh);
void setBlue(bool isHigh);
void startLedGreenTask(int loops, int period, float duty_cycle);
void startLedBlueTask(int loops, int period, float duty_cycle);

