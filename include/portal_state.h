#pragma once

// Live readings for the Wi-Fi page. This header stays outside lib/portal so
// the sensor code can update the page without a library cycle.

void portalSetLeft(int mm);
void portalSetFront(int mm);
void portalSetRight(int mm);
void portalSetAngle(double yawDeg);

// Applies a PID change queued by the website. Call this from a drive loop.
void portalService();
