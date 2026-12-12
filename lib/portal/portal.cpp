#include "portal.h"

#include <cmath>
#include <cstring>
#include <cstdlib>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_wifi.h>
#include <esp_netif.h>

#include "pid_tuning.h"
#include "index_html.h"
#include "style_css.h"
#include "app_js.h"

static const char *AP_SSID = "CHEESIEEE"; // network name
static const char *AP_PASSWORD = "justin&varun"; // network password (must be 8 or more chars)
static const uint8_t RADIO_CHANNEL = 1;

struct PortalStatus {
    int leftMm = -1;
    int frontMm = -1;
    int rightMm = -1;
    int yawTenths = 0;
    int nodeId = 0;
    int x = 0;
    int y = 0;
    int heading = 0;
};

static PortalStatus status;
static portMUX_TYPE statusMux = portMUX_INITIALIZER_UNLOCKED;

// Graph Dimensions
static const int GRAPH_MAX = 128;
static const int GRAPH_LEN = 80;
static char graphStore[GRAPH_MAX][GRAPH_LEN];
static int graphCount = 0;

static const int RING_MAX = 48;
static const int RING_LEN = 120;
struct RingLine {
    uint32_t id;
    char text[RING_LEN];
};
static RingLine ring[RING_MAX];
static RingLine debugRing[RING_MAX];
static uint32_t ringSeq = 0;
static uint16_t ringHead = 0;
static uint16_t ringCount = 0;
static uint16_t debugHead = 0;
static uint16_t debugCount = 0;

static WebServer server(80);

static void copyText(char *dst, size_t size, const char *src) {
    if (size == 0) return;
    size_t n = 0;
    while (src[n] && n + 1 < size) {
        dst[n] = src[n];
        n++;
    }
    dst[n] = '\0';
}

// Checks to see if it starts with set of characters
static bool startsWith(const char *text, const char *prefix) {
    return strncmp(text, prefix, strlen(prefix)) == 0;
}

// Returns length of line up to nth comma
static int graphKeyLength(const char *line) {
    int commasNeeded = startsWith(line, "GRAPH_NODE,") ? 2 : 3;
    int commas = 0;
    for (int i = 0; line[i] != '\0'; i++) {
        if (line[i] == ',') {
            commas++;
            if (commas == commasNeeded) return i + 1;
        }
    }
    return (int)strlen(line);
}

static void rememberGraph(const char *line) {
    // Resets graph to have no nodes
    if (startsWith(line, "GRAPH_RESET")) {
        graphCount = 0;
        return;
    }

    // Returns if no valid command is given
    if (!startsWith(line, "GRAPH_NODE,") && !startsWith(line, "GRAPH_EDGE,")) return;
    
    int key = graphKeyLength(line);
    for (int i = 0; i < graphCount; i++) {
        if (strncmp(graphStore[i], line, key) == 0 &&
            (graphStore[i][key - 1] == ',' || graphStore[i][key] == '\0')) {
            copyText(graphStore[i], GRAPH_LEN, line);
            return;
        }
    }
    if (graphCount >= GRAPH_MAX) {
        memmove(graphStore[0], graphStore[1], (GRAPH_MAX - 1) * GRAPH_LEN);
        graphCount = GRAPH_MAX - 1;
    }
    copyText(graphStore[graphCount], GRAPH_LEN, line);
    graphCount++;
}

static void pushLine(RingLine *store, uint16_t &head, uint16_t &count, const char *line) {
    uint32_t id = ++ringSeq;
    RingLine &slot = store[head % RING_MAX];
    head++;
    if (count < RING_MAX) count++;
    slot.id = id;
    copyText(slot.text, RING_LEN, line);
}

static bool cleanLine(const char *line, char *clean, size_t size) {
    if (line == nullptr || line[0] == '\0') return false;
    copyText(clean, size, line);
    size_t n = strlen(clean);
    while (n > 0 && (clean[n - 1] == '\r' || clean[n - 1] == '\n')) {
        clean[--n] = '\0';
    }
    return n > 0;
}

static void recordLine(const char *line) {
    portENTER_CRITICAL(&statusMux);
    rememberGraph(line);
    if (startsWith(line, "DBG ")) pushLine(debugRing, debugHead, debugCount, line);
    else pushLine(ring, ringHead, ringCount, line);
    portEXIT_CRITICAL(&statusMux);
}

void portalNote(const char *line) {
    char clean[RING_LEN];
    if (!cleanLine(line, clean, sizeof(clean))) return;
    recordLine(clean);
}

void portalLog(const char *line) {
    char clean[RING_LEN];
    if (!cleanLine(line, clean, sizeof(clean))) return;
    recordLine(clean);
    Serial.println(clean);
}

void portalSetLeft(int mm) {
    portENTER_CRITICAL(&statusMux);
    status.leftMm = mm;
    portEXIT_CRITICAL(&statusMux);
}

void portalSetFront(int mm) {
    portENTER_CRITICAL(&statusMux);
    status.frontMm = mm;
    portEXIT_CRITICAL(&statusMux);
}

void portalSetRight(int mm) {
    portENTER_CRITICAL(&statusMux);
    status.rightMm = mm;
    portEXIT_CRITICAL(&statusMux);
}

void portalSetAngle(double yawDeg) {
    int yawTenths = (int)lround(yawDeg * 10.0);
    portENTER_CRITICAL(&statusMux);
    status.yawTenths = yawTenths;
    portEXIT_CRITICAL(&statusMux);
}

void portalService() {
}

void portalPublish(int leftMm, int frontMm, int rightMm, double yawDeg,
        int nodeId, int x, int y, int heading) {
    if (heading < 0 || heading > 3) heading = 0;
    int yawTenths = (int)lround(yawDeg * 10.0);

    portENTER_CRITICAL(&statusMux);
    status.leftMm = leftMm;
    status.frontMm = frontMm;
    status.rightMm = rightMm;
    status.yawTenths = yawTenths;
    status.nodeId = nodeId;
    status.x = x;
    status.y = y;
    status.heading = heading;
    portEXIT_CRITICAL(&statusMux);
}

static void sendAsset(const char *type, const unsigned char *data, size_t length) {
    server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
    server.send_P(200, type, (PGM_P)data, length);
}

static void handleRoot() {
    sendAsset("text/html", index_html, index_html_len);
}

static void handleStyle() {
    sendAsset("text/css", style_css, style_css_len);
}

static void handleScript() {
    sendAsset("application/javascript", app_js, app_js_len);
}

static void sendFeedLine(const char *text) {
    server.sendContent(text);
    server.sendContent("\n");
}

static void sendLogged(const RingLine *snap, uint32_t filled, uint32_t oldest, uint32_t after) {
    char tagged[RING_LEN + 16];
    for (uint32_t i = 0; i < filled; i++) {
        const RingLine &line = snap[(oldest + i) % RING_MAX];
        if (line.id == 0 || line.id <= after || startsWith(line.text, "GRAPH_")) continue;
        snprintf(tagged, sizeof(tagged), "@%lu %s", (unsigned long)line.id, line.text);
        sendFeedLine(tagged);
    }
}

static void handleLines() {
    uint32_t after = 0;
    if (server.hasArg("after")) after = strtoul(server.arg("after").c_str(), nullptr, 10);

    static char graphSnap[GRAPH_MAX][GRAPH_LEN];
    static RingLine ringSnap[RING_MAX];
    static RingLine debugSnap[RING_MAX];
    int graphSnapCount = 0;
    uint32_t seq = 0;
    uint32_t filled = 0;
    uint32_t oldest = 0;
    uint32_t debugFilled = 0;
    uint32_t debugOldest = 0;
    PortalStatus copy;

    portENTER_CRITICAL(&statusMux);
    graphSnapCount = graphCount;
    memcpy(graphSnap, graphStore, sizeof(graphSnap));
    memcpy(ringSnap, ring, sizeof(ringSnap));
    memcpy(debugSnap, debugRing, sizeof(debugSnap));
    seq = ringSeq;
    filled = ringCount;
    oldest = ringCount < RING_MAX ? 0 : (ringHead % RING_MAX);
    debugFilled = debugCount;
    debugOldest = debugCount < RING_MAX ? 0 : (debugHead % RING_MAX);
    copy = status;
    portEXIT_CRITICAL(&statusMux);

    server.sendHeader("Cache-Control", "no-store");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/plain", "");

    char header[24];
    snprintf(header, sizeof(header), "#%lu", (unsigned long)seq);
    sendFeedLine(header);

    if (after == 0) {
        sendFeedLine("GRAPH_RESET");
        for (int i = 0; i < graphSnapCount; i++) sendFeedLine(graphSnap[i]);
    }
    sendLogged(ringSnap, filled, oldest, after);
    sendLogged(debugSnap, debugFilled, debugOldest, after);

    char line[80];
    if (copy.leftMm >= 0) {
        snprintf(line, sizeof(line), "Left|%d", copy.leftMm);
        sendFeedLine(line);
    }
    if (copy.frontMm >= 0) {
        snprintf(line, sizeof(line), "Front|%d", copy.frontMm);
        sendFeedLine(line);
    }
    if (copy.rightMm >= 0) {
        snprintf(line, sizeof(line), "Right|%d", copy.rightMm);
        sendFeedLine(line);
    }
    snprintf(line, sizeof(line), "BOT_STATE,%d,%d,%.1f,%d,%d",
        copy.x, copy.y, copy.yawTenths / 10.0, copy.heading, copy.nodeId);
    sendFeedLine(line);
    char pidLine[192];
    formatPidState(pidLine, sizeof(pidLine));
    sendFeedLine(pidLine);
    server.sendContent("");
}

/**
 * Applies one SET,name,value PID command from POST /command.
 */
static void handleCommand() {
    if (!server.hasArg("line")) {
        server.send(400, "text/plain", "missing");
        return;
    }

    // Checks the first part of the command to know if it is valid
    String body = server.arg("line");
    body.trim();
    int first = body.indexOf(',');
    int second = first < 0 ? -1 : body.indexOf(',', first + 1);
    if (!body.startsWith("SET,") || first < 0 || second < 0) {
        server.send(400, "text/plain", "bad command");
        return;
    }

    // Applies the second part of the command 
    String name = body.substring(first + 1, second);
    String valueText = body.substring(second + 1);
    char *end = nullptr;
    double value = strtod(valueText.c_str(), &end);
    if (end == valueText.c_str() || *end != '\0' || !isfinite(value) ||
        !setPidParameter(name.c_str(), value) // Gateway from the portal to the ESP32 maze solving files
        ) {
        server.send(400, "text/plain", "rejected");
        return;
    }

    char msg[48];
    snprintf(msg, sizeof(msg), "PID %s = %.2f", name.c_str(), value);
    server.send(200, "text/plain", msg);
    portalLog(msg);
}

static void handleNotFound() { 
    server.send(404, "text/plain", "not found");
}

// Address and subnet only. Allows cellular to still be used.
static void offerLocalAddressOnly() {
    esp_netif_t *ap = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (ap == nullptr) {
        portalLog("AP interface missing");
        return;
    }

    esp_netif_dhcps_stop(ap);

    uint8_t offer = 0;
    esp_err_t routerErr = esp_netif_dhcps_option(
        ap, ESP_NETIF_OP_SET, ESP_NETIF_ROUTER_SOLICITATION_ADDRESS, &offer, sizeof(offer));
    esp_err_t dnsErr = esp_netif_dhcps_option(
        ap, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER, &offer, sizeof(offer));
    esp_err_t startErr = esp_netif_dhcps_start(ap);
    if (routerErr != ESP_OK || dnsErr != ESP_OK || startErr != ESP_OK) {
        portalLog("DHCP setup failed");
    }
}

static void portalTask(void *) {
    // Logs start of the task
    char startedOn[40];
    snprintf(startedOn, sizeof(startedOn), "Portal task on core %d", xPortGetCoreID());
    portalLog(startedOn);

    // Allows other devices to connect to the WiFi
    WiFi.mode(WIFI_AP);
    WiFi.setSleep(false);
    IPAddress apIP(192, 168, 4, 1);
    WiFi.softAPConfig(apIP, apIP, IPAddress(255, 255, 255, 0));
    bool started = strlen(AP_PASSWORD) >= 8 &&
                    WiFi.softAP(AP_SSID, AP_PASSWORD, RADIO_CHANNEL, 0, 4);
    if (!started) {
        started = WiFi.softAP(AP_SSID, nullptr, RADIO_CHANNEL, 0, 4);
    }
    if (!started) {
        portalLog("AP failed");
        vTaskDelete(nullptr);
        return;
    }

    esp_wifi_set_ps(WIFI_PS_NONE); // Always On
    offerLocalAddressOnly(); // Only links locally run

    server.on("/", HTTP_GET, handleRoot);
    server.on("/style.css", HTTP_GET, handleStyle);
    server.on("/app.js", HTTP_GET, handleScript);
    server.on("/lines", HTTP_GET, handleLines);
    server.on("/command", HTTP_POST, handleCommand);
    server.onNotFound(handleNotFound);
    server.begin();

    portalLog("MICROMOUSE PORTAL READY");
    char networkLine[48];
    snprintf(networkLine, sizeof(networkLine), "Network: %s", AP_SSID);
    portalLog(networkLine);
    if (strlen(AP_PASSWORD) >= 8) {
        char passwordLine[48];
        snprintf(passwordLine, sizeof(passwordLine), "Password: %s", AP_PASSWORD);
        portalLog(passwordLine);
    } else {
        portalLog("Password: none (Wi-Fi needs 8 or more characters)");
    }
    char websiteLine[48];
    snprintf(websiteLine, sizeof(websiteLine), "Website: http://%s", WiFi.softAPIP().toString().c_str());
    portalLog(websiteLine);
    
    // keeps task always active
    for (;;) {
        server.handleClient();
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void startRobotPortal() {
    BaseType_t started = xTaskCreatePinnedToCore(portalTask, "portal", 24576, nullptr, 2, nullptr, 0);
    if (started != pdPASS) portalLog("Portal task failed");
}
