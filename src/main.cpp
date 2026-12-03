#include "robot_pins.h"
#include <Arduino.h>
#include <cmath>
#include "ioexpander.h"
#include "imu.h"
#include "tof.h"
#include "motors.h"
#include "pidstraight.h"
#include "pidrotate.h"
#include "graph.h"
#include "explorer.h"
#include "portal.h"


MazeGraph graph;
Explorer explorer(graph);

int maxHandStates = 3;
int maxHandDistance = 100;


void distancePrint() {
    Serial.print("Left ");
    Serial.print(left());
    Serial.print(" mm, Front ");
    Serial.print(front());
    Serial.print(" mm, Right ");
    Serial.print(right());
    Serial.println(" mm");
}

// Non-blocking delay that keeps printing sensor readings

void handleSerialCommand(String command) {
    command.trim();

    if (!command.startsWith("SET,")) {
        Serial.println("ERROR,Unknown command");
        return;
    }

    int separator = command.indexOf(',', 4);
    if (separator < 0) {
        Serial.println("ERROR,Invalid format");
        return;
    }

    String name = command.substring(4, separator);
    String valueString = command.substring(separator + 1);

    if (valueString.length() == 0) {
        Serial.println("ERROR,Missing value");
        return;
    }

    char* endPtr;
    double value = strtod(valueString.c_str(), &endPtr);

    if (*endPtr != '\0' || !isfinite(value)) {
        Serial.println("ERROR,Invalid number");
        return;
    }

    if (!setPidParameter(name.c_str(), value)) {
        Serial.println("ERROR,Unknown parameter or value out of range");
        return;
    }

    char line[48];
    snprintf(line, sizeof(line), "PID %s = %.2f", name.c_str(), value);
    portalLog(line);
}

void pollSerialCommands() {
    static String commandBuffer;

    while (Serial.available()) {
        char c = Serial.read();

        if (c == '\n') {
            handleSerialCommand(commandBuffer);
            commandBuffer = "";
        } else if (c != '\r') {
            if (commandBuffer.length() < 80) {
                commandBuffer += c;
            } else {
                commandBuffer = "";
                Serial.println("ERROR,Command too long");
            }
        }
    }
}

void setup() {
    // PID moves block for longer than the task watchdog allows.
    disableLoopWDT();
    disableCore0WDT();
    disableCore1WDT();

    pinMode(LED_BUILTIN, OUTPUT);
    Serial.begin(115200);
    delay(200);
    startRobotPortal();
    delay(800);

    for (int i = 0; i < 4; i++) {
        digitalWrite(LED_BUILTIN, LOW);  delay(250);
        digitalWrite(LED_BUILTIN, HIGH); delay(250);
    }
    digitalWrite(LED_BUILTIN, LOW);
    portalLog("LED TEST DONE");

    portalLog("BOOT OK");
    portalLog("GRAPH_RESET");
    char nodeLine[64];
    snprintf(nodeLine, sizeof(nodeLine), "GRAPH_NODE,%d,%d,%d",
             explorer.state.current_node_id, explorer.state.x, explorer.state.y);
    portalLog(nodeLine);

    

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(400000);
    tofSetup();
    motorSetup();
    imuSetup();
    explorer.publishState();
    Serial.println("Done");
    // Wait to Start
    digitalWrite(LED_BUILTIN, HIGH);
    smart_delay(500);
    int handState = 0;
    digitalWrite(LED_BUILTIN, LOW);
    double t_start = micros();
    double t_buffer = micros();


    while(true) {
        pollSerialCommands();
        double t_current = micros();
        int front_dist = front();
        static unsigned long lastPortalMs = 0;
        if (millis() - lastPortalMs >= 100) {
            lastPortalMs = millis();
            portalPublish(left(), front_dist, right(), angle(),
                          explorer.state.current_node_id, explorer.state.x, explorer.state.y,
                          static_cast<int>(explorer.state.heading));
        }
        if(front_dist < maxHandDistance && front_dist > 0 && t_current > t_buffer + 300000UL) {
            t_buffer = micros();
            handState = front_dist / (maxHandDistance / maxHandStates) + 1;
            Serial.print("Hand Found: "); Serial.println(handState);
        }

        if ((front_dist > maxHandDistance * 1.5) && handState > 0) {
            digitalWrite(LED_BUILTIN, HIGH);

            delay (250);
            if (handState == maxHandStates) {
                pidForward(100);
                return;
            } else if (handState == 2) {
                explorer.isTof = true;
                pidForward(50, true);
                delay(2000);
                Serial.println("Tof Mode Selected");

            } else if (handState == 1) {
                pidForward(50);
                Serial.println("Encoder Mode Selected");
            }
            break;
        }

        int ledState = ((long)(t_current - t_start) / 100000) % (1 + handState);
        

        if (ledState != 0 || ledState == maxHandStates) {
            digitalWrite(LED_BUILTIN, HIGH);
        } else {
            digitalWrite(LED_BUILTIN, LOW);
        }
    }
    
    // Center in starting cell
    digitalWrite(LED_BUILTIN, HIGH);
    smart_delay(25); // let robot settle before loop starts

    explorer.explore();
    
    // print the graph so you can verify it over Serial
    for (auto& [id, node] : graph.nodes) {
        Serial.print("Node "); Serial.println(id);
        for (auto& edge : node.edges) {
            Serial.print("  -> Node "); Serial.print(edge.to_node_id);
            Serial.print(" cost: "); Serial.println(edge.cost);
        }
    }
}


long bauds[] = {9600, 9600, 9600, 9600};
int idx = 0;

void loop() {
    portalPublish(left(), front(), right(), angle(),
                  explorer.state.current_node_id, explorer.state.x, explorer.state.y,
                  static_cast<int>(explorer.state.heading));
    delay(200);
    distancePrint();
}
