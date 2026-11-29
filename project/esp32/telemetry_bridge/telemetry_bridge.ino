#include <WiFi.h>

#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#endif

#ifndef WIFI_SSID
#define WIFI_SSID ""
#define WIFI_PASSWORD ""
#endif

constexpr int8_t telemetryRx = 18;
constexpr int8_t unusedTelemetryTx = 19;
constexpr uint16_t telemetryPort = 3333;
constexpr uint32_t wifiRetryMs = 15000;

NetworkServer server(telemetryPort);
NetworkClient client;
bool listening = false;
bool streamSynchronized = false;
uint32_t lastWifiAttempt = 0;

void printEndpoint() {
    Serial.print("Dashboard endpoint: socket://");
    Serial.print(WiFi.localIP());
    Serial.printf(":%u\n", static_cast<unsigned>(telemetryPort));
}

void setup() {
    Serial.begin(115200);
    if (WIFI_SSID[0] == '\0') return;
    Serial1.setRxBufferSize(2048);
    Serial1.begin(115200, SERIAL_8N1, telemetryRx, unusedTelemetryTx);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    lastWifiAttempt = millis();
    Serial.println("Connecting to Wi-Fi...");
}

void loop() {
    if (WIFI_SSID[0] == '\0') {
        if (Serial.read() == 'i')
            Serial.println("Set WIFI_SSID and WIFI_PASSWORD in wifi_secrets.h, then upload again.");
        delay(1000);
        return;
    }

    if (WiFi.status() == WL_CONNECTED) {
        if (!listening) {
            server.begin();
            listening = true;
            printEndpoint();
        }
        if (auto incoming = server.accept()) {
            if (client.connected()) {
                incoming.stop();
            } else {
                client = incoming;
                client.setNoDelay(true);
                streamSynchronized = false;
            }
        }
    } else {
        if (listening) {
            client.stop();
            server.end();
            listening = false;
        }
        const uint32_t now = millis();
        if (now - lastWifiAttempt >= wifiRetryMs) {
            lastWifiAttempt = now;
            WiFi.reconnect();
        }
    }

    if (Serial.read() == 'i') {
        if (listening) printEndpoint();
        else Serial.println("Waiting for Wi-Fi.");
    }

    uint8_t bytes[512];
    const size_t length = Serial1.read(bytes, sizeof(bytes));
    if (length && client.connected()) {
        size_t start = 0;
        if (!streamSynchronized) {
            // Synchronize at the first newline so a partial CSV row cannot be mistaken for a full row.
            while (start < length && bytes[start] != '\n') ++start;
            if (start < length) {
                ++start;
                streamSynchronized = true;
            }
        }
        if (start < length && client.write(bytes + start, length - start) != length - start) {
            client.stop();
        }
    }
    delay(2);
}
