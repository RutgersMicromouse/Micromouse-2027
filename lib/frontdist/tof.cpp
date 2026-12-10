#include "robot_pins.h"
#include "tof.h"
#include "portal_state.h"
#include <Wire.h>
#include <VL53L1X.h>

#define PIN_FRONT_XSHUT PIN_TOF_FRONT_XSHUT
#define PIN_LEFT_XSHUT  PIN_TOF_LEFT_XSHUT
#define PIN_RIGHT_XSHUT PIN_TOF_RIGHT_XSHUT

VL53L1X tofFront;
VL53L1X tofLeft;
VL53L1X tofRight;

int16_t frontLast = -1;
int16_t leftLast  = -1;
int16_t rightLast = -1;

struct SensorDebugState {
    uint32_t lastSampleMs = 0;
    uint32_t lastNoDataLogMs = 0;
    uint32_t samples = 0;
    uint32_t timeouts = 0;
    uint8_t lastRangeStatus = 0xFF;
    bool ready = false;
};

SensorDebugState frontDebug;
SensorDebugState leftDebug;
SensorDebugState rightDebug;
uint8_t tofSetupCount = 0;

// "DBG " is the dashboard debug log. Other Serial lines stay in Checkpoints.
static void debugLine(const String &message) {
    Serial.println(String("DBG ") + message);
}

static const char* i2cStatusText(uint8_t status) {
    switch (status) {
        case 0: return "ACK";
        case 1: return "data too long";
        case 2: return "NACK addr";
        case 3: return "NACK data";
        case 4: return "other";
        case 5: return "timeout";
        default: return "unknown";
    }
}

static void probeAddress(const char* name, uint8_t addr) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    debugLine(String("TOF ") + name + ": probe 0x" + String(addr, HEX) +
              " " + i2cStatusText(err));
}

static bool initSensor(VL53L1X &sensor, uint8_t address, const char* name) {
    debugLine(String("TOF ") + name + ": begin init, default=0x29, target=0x" +
              String(address, HEX));
    sensor.setBus(&Wire);
    sensor.setTimeout(500);

    uint16_t model = sensor.readReg16Bit(VL53L1X::IDENTIFICATION__MODEL_ID);
    debugLine(String("TOF ") + name + ": model=0x" + String(model, HEX) +
              " expected=0xEACC I2C=" + String(sensor.last_status) +
              " " + i2cStatusText(sensor.last_status));

    bool ok = sensor.init();
    debugLine(String("TOF ") + name + ": init=" + String(ok ? "OK" : "FAILED") +
              " I2C=" + String(sensor.last_status) + " " + i2cStatusText(sensor.last_status));

    if (ok) {
        sensor.setAddress(address);
        debugLine(String("TOF ") + name + ": address=0x" + String(sensor.getAddress(), HEX) +
                  " I2C=" + String(sensor.last_status));

        bool modeOk = sensor.setDistanceMode(VL53L1X::Short);
        bool timingOk = sensor.setMeasurementTimingBudget(20000);
        debugLine(String("TOF ") + name + ": short=" + String(modeOk ? "OK" : "FAILED") +
                  " timing=" + String(timingOk ? "OK" : "FAILED") +
                  " I2C=" + String(sensor.last_status));

        sensor.startContinuous(25);
        debugLine(String("TOF ") + name + ": ranging started, period=25ms");
    } else {
        debugLine(String("TOF ") + name +
                  ": init failed. 0x0000 or 0xFFFF means the sensor did not answer");
        probeAddress(name, 0x29);
        probeAddress(name, address);
    }
    return ok;
}

void tofSetup() {
    ++tofSetupCount;
    debugLine(String("TOF SETUP BEGIN #") + String(tofSetupCount));

    pinMode(PIN_FRONT_XSHUT, OUTPUT);
    pinMode(PIN_LEFT_XSHUT, OUTPUT);
    pinMode(PIN_RIGHT_XSHUT, OUTPUT);

    digitalWrite(PIN_FRONT_XSHUT, LOW);
    digitalWrite(PIN_LEFT_XSHUT, LOW);
    digitalWrite(PIN_RIGHT_XSHUT, LOW);
    delay(100);
    debugLine("TOF: all XSHUT pins LOW");

    digitalWrite(PIN_FRONT_XSHUT, HIGH);
    delay(100);
    debugLine(String("TOF Front: XSHUT GPIO") + PIN_FRONT_XSHUT +
              " level=" + digitalRead(PIN_FRONT_XSHUT));
    frontDebug.ready = initSensor(tofFront, 0x30, "Front");

    digitalWrite(PIN_LEFT_XSHUT, HIGH);
    delay(100);
    debugLine(String("TOF Left: XSHUT GPIO") + PIN_LEFT_XSHUT +
              " level=" + digitalRead(PIN_LEFT_XSHUT));
    leftDebug.ready = initSensor(tofLeft, 0x32, "Left");

    digitalWrite(PIN_RIGHT_XSHUT, HIGH);
    delay(100);
    debugLine(String("TOF Right: XSHUT GPIO") + PIN_RIGHT_XSHUT +
              " level=" + digitalRead(PIN_RIGHT_XSHUT));
    rightDebug.ready = initSensor(tofRight, 0x34, "Right");

    uint32_t now = millis();
    frontDebug.lastSampleMs = now;
    leftDebug.lastSampleMs = now;
    rightDebug.lastSampleMs = now;
    Serial.println(String("TOF SETUP front=") + (frontDebug.ready ? "OK" : "FAIL") +
                   " left=" + (leftDebug.ready ? "OK" : "FAIL") +
                   " right=" + (rightDebug.ready ? "OK" : "FAIL"));
}

int16_t readSensor(VL53L1X &sensor, int16_t &last, SensorDebugState &debugState, const char* name) {
    uint32_t now = millis();
    if (!debugState.ready) {
        if (now - debugState.lastNoDataLogMs > 2000) {
            debugState.lastNoDataLogMs = now;
            debugLine(String("TOF ") + name + ": not initialized, last=" + String(last) + "mm");
        }
        return last;
    }

    while (sensor.dataReady()) {
        uint16_t reading = sensor.read(false);
        if (sensor.timeoutOccurred()) {
            ++debugState.timeouts;
            if (debugState.timeouts == 1 || debugState.timeouts % 10 == 0) {
                debugLine(String("TOF ") + name + ": read timeout #" + String(debugState.timeouts) +
                          " I2C=" + String(sensor.last_status) + " " +
                          i2cStatusText(sensor.last_status));
            }
            break;
        }
        int16_t previous = last;
        last = static_cast<int16_t>(reading);
        ++debugState.samples;
        debugState.lastSampleMs = millis();
        uint8_t rangeStatus = sensor.ranging_data.range_status;
        bool bad = rangeStatus != VL53L1X::RangeValid;
        bool statusChanged = rangeStatus != debugState.lastRangeStatus;
        debugState.lastRangeStatus = rangeStatus;
        if (debugState.samples <= 3 || bad || statusChanged || debugState.samples % 40 == 0) {
            debugLine(String("TOF ") + name + ": " + String(last) + "mm prev=" + String(previous) +
                      " status=" + String(rangeStatus) + " " +
                      VL53L1X::rangeStatusToString(static_cast<VL53L1X::RangeStatus>(rangeStatus)) +
                      " n=" + String(debugState.samples) +
                      " I2C=" + String(sensor.last_status));
        }
    }

    now = millis();
    if (now - debugState.lastSampleMs > 1000 && now - debugState.lastNoDataLogMs > 2000) {
        debugState.lastNoDataLogMs = now;
        debugLine(String("TOF ") + name + ": no sample for " +
                  String(now - debugState.lastSampleMs) + "ms, stale=" + String(last) +
                  "mm I2C=" + String(sensor.last_status) + " " + i2cStatusText(sensor.last_status));
    }

    return last;
}

int16_t front() {
    int16_t mm = readSensor(tofFront, frontLast, frontDebug, "Front");
    portalSetFront(mm);
    return mm;
}

int16_t left() {
    int16_t mm = readSensor(tofLeft, leftLast, leftDebug, "Left");
    portalSetLeft(mm);
    return mm;
}

int16_t right() {
    int16_t mm = readSensor(tofRight, rightLast, rightDebug, "Right");
    portalSetRight(mm);
    return mm;
}
