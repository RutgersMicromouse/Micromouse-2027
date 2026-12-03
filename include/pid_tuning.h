#pragma once

#include <stddef.h>

// Runtime tuning from the USB serial port or the website.
bool setPidParameter(const char* name, double value);

// Current straight-drive gains, as one PID_STATE line for the website.
void formatPidState(char* dst, size_t size);
