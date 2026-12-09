#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <LiquidCrystal.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

// ─── USER CONFIGURATION ──────────────────────────────────────────────────────
constexpr char WIFI_SSID[] = "iPhone";
constexpr char WIFI_PASS[] = "12345678";

constexpr char MQTT_BROKER[] = "broker.hivemq.com";
constexpr uint16_t MQTT_PORT = 1883;
constexpr char TOPIC_HW_OUT[] = "railway/kuet_demo/inputs";

constexpr unsigned long HEARTBEAT_MS   = 500;
constexpr unsigned long MIN_PUBLISH_MS = 100;
constexpr unsigned long POLL_MS        = 50;

// Set to true if your track relay turns IN8 LED1 ON when occupied instead of clear.
constexpr bool INVERT_IN8 = false;

// Temporary bench overrides for unconnected channels (set false once wired).
constexpr bool ASSUME_POWER_OK = true;  // Forces IN1 (bit 0) HIGH
constexpr bool ASSUME_ESTOP_OK = true;  // Forces IN2 (bit 1) HIGH
constexpr bool ASSUME_T2_CLEAR = true;  // Forces IN7 (bit 6) HIGH
constexpr bool DERIVE_P1_REV_FROM_NORM = true; // Sets IN3 (bit 2) = !IN4 (bit 3) when P1 Reverse has no separate relay

// ─── FIREBASE STORAGE CONFIGURATION (DATA LOGGING ONLY) ─────────────────────
constexpr bool FIREBASE_ENABLED = true;
// Paste your Firebase Realtime Database URL (no trailing slash), e.g.:
// "https://railway-demo-default-rtdb.firebaseio.com"
constexpr char FIREBASE_DB_URL[] = "https://railway-24a7d-default-rtdb.asia-southeast1.firebasedatabase.app";
// Optional: leave "" if using Test Mode rules, or paste your Database Secret / auth token
constexpr char FIREBASE_AUTH[] = "";
constexpr bool FIREBASE_LOG_HISTORY = true; // Append every state change to /railway/history
constexpr unsigned long MIN_FIREBASE_ENQUEUE_MS = 200;

// ─── BOARD 0 BUS PINS (74HC138 + 74HC165) ────────────────────────────────────
constexpr uint8_t PIN_138_A0  = 4;
constexpr uint8_t PIN_138_A1  = 5;
constexpr uint8_t PIN_138_A2  = 13;
constexpr uint8_t PIN_165_CLK = 14;
constexpr uint8_t PIN_165_QH  = 27;

// ─── 16x2 PARALLEL LCD PINS (4-BIT MODE, RW TIED TO GND) ────────────────────
constexpr uint8_t PIN_LCD_RS = 16;  // RX2 -> LCD Pin 4
constexpr uint8_t PIN_LCD_E  = 17;  // TX2 -> LCD Pin 6
constexpr uint8_t PIN_LCD_D4 = 18;  // D18 -> LCD Pin 11
constexpr uint8_t PIN_LCD_D5 = 19;  // D19 -> LCD Pin 12
constexpr uint8_t PIN_LCD_D6 = 21;  // D21 -> LCD Pin 13
constexpr uint8_t PIN_LCD_D7 = 22;  // D22 -> LCD Pin 14
constexpr uint8_t LCD_COLS   = 16;
constexpr uint8_t LCD_ROWS   = 2;
constexpr unsigned long LCD_REINIT_MS = 5000;

// ─── GLOBAL STATE ────────────────────────────────────────────────────────────
WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);
LiquidCrystal lcd(PIN_LCD_RS, PIN_LCD_E, PIN_LCD_D4, PIN_LCD_D5, PIN_LCD_D6, PIN_LCD_D7);
uint8_t lastLcdMask = 0xFF;
bool hasDrawnLcdOnce = false;
unsigned long lastLcdReinitMs = 0;

uint8_t hwMask              = 0x00;
uint8_t lastPublishedHwMask = 0xFF;
bool hasPublishedOnce       = false;
bool wifiWasConnected       = false;

unsigned long lastWifiAttemptMs = 0;
unsigned long lastMqttAttemptMs = 0;
unsigned long lastPollMs        = 0;
unsigned long lastPublishMs     = 0;
uint32_t txSeq                  = 0;

struct FirebaseRecord {
    uint8_t mask;
    uint32_t seq;
    unsigned long uptimeMs;
};

QueueHandle_t fbQueue           = nullptr;
uint8_t lastQueuedFbMask        = 0xFF;
bool hasQueuedFbOnce            = false;
unsigned long lastFbEnqueueMs   = 0;

struct InterlockingState {
    const char *s1;
    const char *s2;
    const char *p1;
};

// ─── HARDWARE HELPERS ────────────────────────────────────────────────────────
void formatBinary8(uint8_t mask, char *outBuf) {
    for (int bit = 7; bit >= 0; --bit) {
        outBuf[7 - bit] = (mask & (1U << bit)) ? '1' : '0';
    }
    outBuf[8] = '\0';
}

uint8_t readBoard0Raw() {
    digitalWrite(PIN_165_CLK, LOW);

    // Select Board 0 (ADDR = 000 -> Y0_bar LOW) to latch parallel inputs D0-D7.
    digitalWrite(PIN_138_A0, LOW);
    digitalWrite(PIN_138_A1, LOW);
    digitalWrite(PIN_138_A2, LOW);
    delayMicroseconds(5);

    // Deselect Board 0 (ADDR = 111 -> Y0_bar HIGH) to enter shift mode.
    digitalWrite(PIN_138_A0, HIGH);
    digitalWrite(PIN_138_A1, HIGH);
    digitalWrite(PIN_138_A2, HIGH);
    delayMicroseconds(5);

    // Read 8 bits MSB-first (D7 is already present on QH before first CLK).
    uint8_t value = 0;
    for (int bit = 7; bit >= 0; --bit) {
        if (digitalRead(PIN_165_QH) == HIGH) {
            value |= (1U << bit);
        }
        digitalWrite(PIN_165_CLK, HIGH);
        delayMicroseconds(5);
        digitalWrite(PIN_165_CLK, LOW);
        delayMicroseconds(5);
    }
    return value;
}

uint8_t readBoard0Debounced(uint8_t previousMask) {
    const uint8_t first = readBoard0Raw();
    delay(2);
    const uint8_t second = readBoard0Raw();
    if (first != second) {
        return previousMask;
    }
    uint8_t result = second;
    if (INVERT_IN8) {
        result ^= (1U << 7);
    }
    if (ASSUME_POWER_OK) {
        result |= (1U << 0);
    }
    if (ASSUME_ESTOP_OK) {
        result |= (1U << 1);
    }
    if (ASSUME_T2_CLEAR) {
        result |= (1U << 6);
    }
    if (DERIVE_P1_REV_FROM_NORM) {
        if ((result & (1U << 3)) != 0) {
            result &= ~(1U << 2);  // IN4 HIGH (Normal) -> IN3 LOW
        } else {
            result |= (1U << 2);   // IN4 LOW -> IN3 HIGH (Reverse)
        }
    }
    return result;
}

// ─── LOCAL INTERLOCKING ──────────────────────────────────────────────────────
InterlockingState computeInterlocking(uint8_t mask, bool failsafe) {
    const bool powerOk = (mask & (1U << 0)) != 0;  // IN1
    const bool estopOk = (mask & (1U << 1)) != 0;  // IN2
    const bool p1Rev   = (mask & (1U << 2)) != 0;  // IN3
    const bool p1Norm  = (mask & (1U << 3)) != 0;  // IN4
    const bool t4Clear = (mask & (1U << 4)) != 0;  // IN5
    const bool t3Clear = (mask & (1U << 5)) != 0;  // IN6
    const bool t2Clear = (mask & (1U << 6)) != 0;  // IN7
    const bool t1Clear = (mask & (1U << 7)) != 0;  // IN8

    const bool safe = !failsafe && powerOk && estopOk;

    const char *p1 = "undetected";
    if (p1Norm && p1Rev) {
        p1 = "fault";
    } else if (p1Norm) {
        p1 = "normal";
    } else if (p1Rev) {
        p1 = "reverse";
    }

    const bool p1Valid = (strcmp(p1, "normal") == 0 || strcmp(p1, "reverse") == 0);
    const char *s1 = "green";
    if (!safe || !t1Clear || !t2Clear || !p1Valid) {
        s1 = "red";
    } else if ((strcmp(p1, "normal") == 0 && !t3Clear) ||
               (strcmp(p1, "reverse") == 0 && !t4Clear)) {
        s1 = "yellow";
    }

    const char *s2 = "green";
    if (!safe || !t3Clear) {
        s2 = "red";
    } else if (!t2Clear) {
        s2 = "yellow";
    }

    return InterlockingState{s1, s2, p1};
}

// ─── WIFI & MQTT ─────────────────────────────────────────────────────────────
void ensureWifi() {
    if (WiFi.status() == WL_CONNECTED) {
        if (!wifiWasConnected) {
            wifiWasConnected = true;
            Serial.print("Wi-Fi connected! IP: ");
            Serial.println(WiFi.localIP());
        }
        return;
    }

    wifiWasConnected = false;
    const unsigned long now = millis();
    if (now - lastWifiAttemptMs < 5000) {
        return;
    }
    lastWifiAttemptMs = now;
    Serial.print("Connecting Wi-Fi: ");
    Serial.println(WIFI_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
}

void ensureMqtt() {
    if (WiFi.status() != WL_CONNECTED || mqttClient.connected()) {
        return;
    }
    const unsigned long now = millis();
    if (now - lastMqttAttemptMs < 1000) {
        return;
    }
    lastMqttAttemptMs = now;

    String clientId = "railway-esp32-";
    clientId += String(static_cast<uint32_t>(ESP.getEfuseMac() & 0xFFFF), HEX);

    Serial.print("Connecting MQTT: ");
    Serial.println(MQTT_BROKER);
    if (mqttClient.connect(clientId.c_str())) {
        Serial.print("MQTT connected! Publishing to ");
        Serial.println(TOPIC_HW_OUT);
        hasPublishedOnce = false;
    } else {
        Serial.print("MQTT connect failed rc=");
        Serial.println(mqttClient.state());
    }
}

void publishHardwareState() {
    const unsigned long now = millis();
    const bool stateChanged = !hasPublishedOnce || (hwMask != lastPublishedHwMask);
    const bool minIntervalMet = !hasPublishedOnce || (now - lastPublishMs >= MIN_PUBLISH_MS);
    const bool heartbeatDue = (now - lastPublishMs >= HEARTBEAT_MS);

    if (!(stateChanged && minIntervalMet) && !heartbeatDue) {
        return;
    }

    const InterlockingState il = computeInterlocking(hwMask, false);
    const bool t1High = (hwMask & (1U << 7)) != 0;

    char hwBits[9];
    formatBinary8(hwMask, hwBits);

    if (!mqttClient.connected()) {
        if (stateChanged) {
            Serial.printf(
                "74HC165=%s (0x%02X) | IN8(T1)=%s | S1=%s S2=%s P1=%s | MQTT OFFLINE\n",
                hwBits, hwMask,
                t1High ? "HIGH(CLEAR)" : "LOW(OCCUPIED)",
                il.s1, il.s2, il.p1
            );
            lastPublishedHwMask = hwMask;
            hasPublishedOnce = true;
        }
        return;
    }

    ++txSeq;
    JsonDocument doc;
    doc["bits"] = hwBits;
    doc["mask"] = hwMask;
    doc["seq"] = txSeq;
    doc["s1"] = il.s1;
    doc["s2"] = il.s2;
    doc["p1"] = il.p1;
    doc["failsafe"] = false;

    char out[256];
    const size_t n = serializeJson(doc, out, sizeof(out));
    if (n > 0) {
        mqttClient.publish(TOPIC_HW_OUT, reinterpret_cast<const uint8_t *>(out), n, true);
    }

    if (stateChanged) {
        Serial.printf(
            "74HC165=%s (0x%02X) | IN8(T1)=%s | S1=%s S2=%s P1=%s | seq=%lu\n",
            hwBits, hwMask,
            t1High ? "HIGH(CLEAR)" : "LOW(OCCUPIED)",
            il.s1, il.s2, il.p1,
            static_cast<unsigned long>(txSeq)
        );
    }

    lastPublishMs = now;
    lastPublishedHwMask = hwMask;
    hasPublishedOnce = true;
}

// ─── FIREBASE REALTIME DATABASE STORAGE (CORE 0 TASK) ───────────────────────
bool isFirebaseConfigured() {
    return FIREBASE_ENABLED &&
           FIREBASE_DB_URL[0] != '\0' &&
           strstr(FIREBASE_DB_URL, "YOUR_PROJECT_ID") == nullptr;
}

String buildFirebaseUrl(const char *path) {
    String url = String(FIREBASE_DB_URL) + path + ".json";
    if (FIREBASE_AUTH[0] != '\0') {
        url += "?auth=" + String(FIREBASE_AUTH);
    }
    return url;
}

void buildFirebasePayload(const FirebaseRecord &rec, String &outJson) {
    const InterlockingState il = computeInterlocking(rec.mask, false);
    char hwBits[9];
    formatBinary8(rec.mask, hwBits);

    JsonDocument doc;
    doc["bits"] = hwBits;
    doc["mask"] = rec.mask;
    doc["seq"] = rec.seq;
    doc["uptime_ms"] = rec.uptimeMs;

    JsonObject ts = doc["timestamp"].to<JsonObject>();
    ts[".sv"] = "timestamp";

    JsonObject inputs = doc["inputs"].to<JsonObject>();
    inputs["t1_clear"]   = (rec.mask & (1U << 7)) != 0;  // IN8
    inputs["t2_clear"]   = (rec.mask & (1U << 6)) != 0;  // IN7
    inputs["t3_clear"]   = (rec.mask & (1U << 5)) != 0;  // IN6
    inputs["t4_clear"]   = (rec.mask & (1U << 4)) != 0;  // IN5
    inputs["p1_normal"]  = (rec.mask & (1U << 3)) != 0;  // IN4
    inputs["p1_reverse"] = (rec.mask & (1U << 2)) != 0;  // IN3
    inputs["estop_ok"]   = (rec.mask & (1U << 1)) != 0;  // IN2
    inputs["power_ok"]   = (rec.mask & (1U << 0)) != 0;  // IN1

    JsonObject outputs = doc["outputs"].to<JsonObject>();
    outputs["s1"] = il.s1;
    outputs["s2"] = il.s2;
    outputs["p1"] = il.p1;

    doc["failsafe"] = false;

    outJson = "";
    serializeJson(doc, outJson);
}

void enqueueFirebaseIfChanged() {
    if (!isFirebaseConfigured() || fbQueue == nullptr) {
        return;
    }

    const unsigned long now = millis();
    const bool changed = !hasQueuedFbOnce || (hwMask != lastQueuedFbMask);
    if (!changed) {
        return;
    }
    if (hasQueuedFbOnce && (now - lastFbEnqueueMs < MIN_FIREBASE_ENQUEUE_MS)) {
        return;
    }

    FirebaseRecord rec{hwMask, txSeq, now};
    if (xQueueSend(fbQueue, &rec, 0) != pdTRUE) {
        FirebaseRecord dropped{};
        xQueueReceive(fbQueue, &dropped, 0);
        xQueueSend(fbQueue, &rec, 0);
    }

    lastQueuedFbMask = hwMask;
    hasQueuedFbOnce = true;
    lastFbEnqueueMs = now;
}

void firebaseTask(void * /*pvParameters*/) {
    for (;;) {
        if (WiFi.status() != WL_CONNECTED) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        FirebaseRecord rec{};
        if (xQueueReceive(fbQueue, &rec, pdMS_TO_TICKS(500)) != pdTRUE) {
            continue;
        }

        String payload;
        buildFirebasePayload(rec, payload);

        WiFiClientSecure client;
        client.setInsecure();
        client.setHandshakeTimeout(10);

        HTTPClient http;
        http.setTimeout(5000);

        int liveCode = -1;
        if (http.begin(client, buildFirebaseUrl("/railway/live"))) {
            http.addHeader("Content-Type", "application/json");
            liveCode = http.PUT(payload);
            http.end();
        }

        int histCode = 0;
        if (FIREBASE_LOG_HISTORY) {
            histCode = -1;
            if (http.begin(client, buildFirebaseUrl("/railway/history"))) {
                http.addHeader("Content-Type", "application/json");
                histCode = http.POST(payload);
                http.end();
            }
        }

        client.stop();

        if (FIREBASE_LOG_HISTORY) {
            Serial.printf("Firebase saved (0x%02X) live=%d hist=%d\n", rec.mask, liveCode, histCode);
        } else {
            Serial.printf("Firebase saved (0x%02X) live=%d\n", rec.mask, liveCode);
        }
    }
}

void updateLcd(bool force = false) {
    const unsigned long now = millis();
    if (!force && hasDrawnLcdOnce && (now - lastLcdReinitMs >= LCD_REINIT_MS)) {
        lcd.begin(LCD_COLS, LCD_ROWS);
        lastLcdReinitMs = now;
        force = true;
    }

    if (!force && hasDrawnLcdOnce && hwMask == lastLcdMask) {
        return;
    }

    char hwBits[9];
    formatBinary8(hwMask, hwBits);

    char line0[17];
    snprintf(line0, sizeof(line0), "IN8..1: %-8.8s", hwBits);

    const bool t1Clear = (hwMask & (1U << 7)) != 0;
    const bool t3Clear = (hwMask & (1U << 5)) != 0;
    const bool t4Clear = (hwMask & (1U << 4)) != 0;
    const bool estopOk = (hwMask & (1U << 1)) != 0;
    const bool powerOk = (hwMask & (1U << 0)) != 0;

    char line1[17];
    if (!estopOk && !powerOk) {
        snprintf(line1, sizeof(line1), "FAULT:ESTOP+PWR ");
    } else if (!estopOk) {
        snprintf(line1, sizeof(line1), "FAULT: E-STOP!  ");
    } else if (!powerOk) {
        snprintf(line1, sizeof(line1), "FAULT: PWR FAIL ");
    } else {
        snprintf(
            line1, sizeof(line1), "T1%c T2- T3%c T4%c ",
            t1Clear ? 'C' : 'O',
            t3Clear ? 'C' : 'O',
            t4Clear ? 'C' : 'O'
        );
    }

    lcd.setCursor(0, 0);
    lcd.print(line0);
    lcd.setCursor(0, 1);
    lcd.print(line1);

    lastLcdMask = hwMask;
    hasDrawnLcdOnce = true;
}

// ─── ARDUINO LIFECYCLE ───────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);

    digitalWrite(PIN_138_A0, HIGH);
    digitalWrite(PIN_138_A1, HIGH);
    digitalWrite(PIN_138_A2, HIGH);
    pinMode(PIN_138_A0, OUTPUT);
    pinMode(PIN_138_A1, OUTPUT);
    pinMode(PIN_138_A2, OUTPUT);

    digitalWrite(PIN_165_CLK, LOW);
    pinMode(PIN_165_CLK, OUTPUT);
    pinMode(PIN_165_QH, INPUT);

    hwMask = readBoard0Debounced(0x00);

    delay(100);
    lcd.begin(LCD_COLS, LCD_ROWS);
    lcd.clear();
    updateLcd(true);
    lastLcdReinitMs = millis();

    mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
    mqttClient.setBufferSize(512);
    mqttClient.setKeepAlive(30);

    Serial.println("Railway Interlocking ESP32 Direct Field Mode Ready.");
    ensureWifi();

    if (isFirebaseConfigured()) {
        fbQueue = xQueueCreate(8, sizeof(FirebaseRecord));
        if (fbQueue != nullptr) {
            xTaskCreatePinnedToCore(firebaseTask, "firebaseTask", 8192, nullptr, 1, nullptr, 0);
            Serial.println("Firebase storage task started (Core 0).");
        }
    } else if (FIREBASE_ENABLED) {
        Serial.println("Firebase storage skipped: set FIREBASE_DB_URL in src/main.cpp.");
    }
}

void loop() {
    ensureWifi();
    ensureMqtt();
    mqttClient.loop();

    const unsigned long now = millis();
    if (now - lastPollMs >= POLL_MS) {
        lastPollMs = now;
        hwMask = readBoard0Debounced(hwMask);
    }

    publishHardwareState();
    enqueueFirebaseIfChanged();
    updateLcd();
    delay(2);
}
