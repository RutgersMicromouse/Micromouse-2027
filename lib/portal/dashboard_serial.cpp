#define DASHBOARD_SERIAL_REAL
#include "dashboard_serial.h"

#include "portal.h"

DashboardSerial RobotLog;

static HardwareSerial &uart() {
    return Serial;
}

void DashboardSerial::begin(unsigned long baud) {
    uart().begin(baud);
}

void DashboardSerial::end() {
    uart().end();
}

int DashboardSerial::available() {
    return uart().available();
}

int DashboardSerial::read() {
    return uart().read();
}

int DashboardSerial::peek() {
    return uart().peek();
}

void DashboardSerial::flush() {
    uart().flush();
}

DashboardSerial::operator bool() {
    return (bool)uart();
}

size_t DashboardSerial::write(uint8_t c) {
    size_t wrote = uart().write(c);
    if (wrote == 1) capture(c);
    return wrote;
}

void DashboardSerial::capture(uint8_t c) {
    if (c == '\r') return;
    if (c != '\n' && length + 1 < sizeof(line)) {
        line[length++] = (char)c;
        return;
    }

    if (length == 0) return;
    line[length] = '\0';
    portalNote(line);
    length = 0;
    if (c != '\n' && length + 1 < sizeof(line)) line[length++] = (char)c;
}
