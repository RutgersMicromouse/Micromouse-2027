#pragma once

#include <Arduino.h>

// USB serial that also keeps each finished line for the Wi-Fi dashboard.
// portal.cpp does not include this header, so its Serial object stays the UART.
class DashboardSerial : public Stream {
public:
    void begin(unsigned long baud);
    void end();

    int available() override;
    int read() override;
    int peek() override;
    void flush() override;
    size_t write(uint8_t c) override;
    using Print::write;

    operator bool();

private:
    void capture(uint8_t c);

    char line[120] = {};
    size_t length = 0;
};

extern DashboardSerial RobotLog;

#ifndef DASHBOARD_SERIAL_REAL
#define Serial RobotLog
#endif
