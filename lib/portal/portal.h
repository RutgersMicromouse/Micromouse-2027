#pragma once

// Starts the robot Wi-Fi network and the page served at http://192.168.4.1.
void startRobotPortal();

// Latest robot readings for that page. Call this from the robot's own loop.
void portalPublish(int leftMm, int frontMm, int rightMm, double yawDeg,
                   int nodeId, int x, int y, int heading);

// One dashboard line, such as GRAPH_NODE or a checkpoint message.
// A line that starts with "DBG " is shown in the debug log instead.
// Also printed on the USB serial port.
void portalLog(const char *line);

// Same record as portalLog, without printing. The USB serial tee uses this
// after it has already written the characters to the UART.
void portalNote(const char *line);

#include "portal_state.h"
