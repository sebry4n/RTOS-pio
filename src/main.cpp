#include <Arduino.h>
#include <PZEM004Tv30.h>
#include <string>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Update.h>
#include <WiFi.h>
#include <PubSubClient.h>

// -----------------------------
// PZEM + RELAY
// -----------------------------
#define PZEM_RX_PIN 15
#define PZEM_TX_PIN 16
#define RELAY_PIN 4

#define RELAY_OUT_NORMALLY_CLOSED

#define OTA_INTERVAL 60000

HardwareSerial PZEM_Serial(1);
PZEM004Tv30 pzem(&PZEM_Serial, 15, 16);

bool relayState = false;
volatile bool otaInProgress = false;

int now = 0;
int lastTimeOTA =0;

// -----------------------------
// WIFI
// -----------------------------
const char* ssid     = "Robotika@test";
const char* password = "12345678";

// -----------------------------
// OTA
// -----------------------------
const char* current_version = "1.0.3";
const char* version_url  = "https://raw.githubusercontent.com/sebry4n/robotika-kreatif-ota/main/version.txt";
const char* firmware_url = "https://raw.githubusercontent.com/sebry4n/robotika-kreatif-ota/main/firmware.bin";

// -----------------------------
// MQTT (Mosquitto Example)
// -----------------------------
const char* mqtt_server = "10.7.101.83";
const int   mqtt_port   = 1883;
const char* mqtt_client_id = "";

WiFiClient mqttWifi;
PubSubClient mqtt(mqttWifi);

// -----------------------------
WiFiClientSecure client;
TaskHandle_t TaskPZEMHandle;

// -----------------------------
// RELAY FUNCTION
// -----------------------------
void switchRelay(bool state) {
#if defined(RELAY_OUT_NORMALLY_CLOSED)
  digitalWrite(RELAY_PIN, state ? LOW : HIGH);
#else
  digitalWrite(RELAY_PIN, state ? HIGH : LOW);
#endif
  relayState = state;
  Serial.printf("[MQTT] Relay switched: %s\n", state ? "ON" : "OFF");
}

// -----------------------------
// MQTT CALLBACK
// -----------------------------
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  Serial.print("[MQTT] Message on topic: ");
  Serial.println(topic);

  String msg = "";
  for (int i = 0; i < length; i++)
    msg += (char)payload[i];

  Serial.println("[MQTT] Payload: " + msg);

  if (String(topic) == "relay/control") {
    if (msg == "1") switchRelay(true);
    if (msg == "0") switchRelay(false);
  }
}

// -----------------------------
// MQTT RECONNECT
// -----------------------------
void reconnectMQTT() {
  while (!mqtt.connected()) {
    Serial.print("[MQTT] Connecting... ");
    if (mqtt.connect(mqtt_client_id)) {
      Serial.println("connected!");

      mqtt.subscribe("relay/control");
      Serial.println("[MQTT] Subscribed: relay/control");

    } else {
      Serial.printf("[MQTT] Failed, rc=%d. Retrying in 5 seconds...\n", mqtt.state());
      delay(5000);
    }
  }
}

void stopAllTasksForOTA() {
  otaInProgress = true;

  Serial.println("[OTA] Stopping tasks...");

  mqtt.disconnect();

  if (TaskPZEMHandle != NULL) {
    vTaskSuspend(TaskPZEMHandle);
  }

  vTaskDelay(100 / portTICK_PERIOD_MS);
}


// -----------------------------
// OTA FUNCTIONS
// -----------------------------
void performOTA() {
  stopAllTasksForOTA();

  Serial.println("[OTA] Starting OTA update...");

  client.setInsecure();
  HTTPClient https;

  if (!https.begin(client, firmware_url)) {
    Serial.println("[OTA] HTTPS begin failed");
    return;
  }

  int httpCode = https.GET();
  if (httpCode != HTTP_CODE_OK) {
    Serial.printf("[OTA] HTTP error: %d\n", httpCode);
    https.end();
    return;
  }

  int contentLength = https.getSize();
  bool canBegin = Update.begin(contentLength);

  if (!canBegin) {
    Serial.println("[OTA] Not enough space for OTA");
    https.end();
    return;
  }

  WiFiClient *stream = https.getStreamPtr();
  uint8_t buf[1024];
  size_t written = 0;

  Serial.printf("[OTA] Firmware size: %d bytes\n", contentLength);

  while (https.connected() && written < contentLength) {
    size_t available = stream->available();
    if (available) {
      int readLen = stream->readBytes(buf, min(available, sizeof(buf)));
      Update.write(buf, readLen);
      written += readLen;
    }
    vTaskDelay(1); // WDT friendly
  }

  if (Update.end(true)) {
    Serial.println("[OTA] Update success. Rebooting...");
    delay(1000);
    ESP.restart();
  } else {
    Serial.printf("[OTA] Update failed. Error #%d\n", Update.getError());
  }

  https.end();
}

void checkForOTA() {
  if (otaInProgress) return;

  client.setInsecure();
  HTTPClient https;

  if (!https.begin(client, version_url)) {
    Serial.println("[OTA] Version check failed");
    return;
  }

  int httpCode = https.GET();
  if (httpCode == HTTP_CODE_OK) {
    String new_version = https.getString();
    new_version.trim();

    if (new_version != current_version) {
      Serial.println("[OTA] New firmware detected!");
      performOTA();
    }
  }

  https.end();
}


// -----------------------------
// PZEM READING TASK (CORE 0)
// -----------------------------
void readPZEMTask(void *parameter) {
  for (;;) {
    float voltage   = pzem.voltage();
    float current   = pzem.current();
    float power     = pzem.power();
    float energy    = pzem.energy();
    float frequency = pzem.frequency();
    float pf        = pzem.pf();

    if (!isnan(voltage)) {
      // JSON
      char json[256];
      snprintf(json, sizeof(json),
        "{\"voltage\":%.2f,\"current\":%.3f,\"power\":%.2f,"
        "\"energy\":%.4f,\"frequency\":%.2f,\"pf\":%.2f}",
        voltage, current, power, energy, frequency, pf
      );

      Serial.println(json);

      // Publish MQTT
      mqtt.publish("pzem/data", json);
    }

    vTaskDelay(2000 / portTICK_PERIOD_MS);
  }
}

// -----------------------------
// MQTT TASK (CORE 1)
// -----------------------------
void mqttTask(void *parameter) {
  for (;;) {
    if (!mqtt.connected()) reconnectMQTT();
    mqtt.loop();  // Keep MQTT alive

    vTaskDelay(10 / portTICK_PERIOD_MS);  // Prevent watchdog reset
  }
}


// -----------------------------
// SETUP
// -----------------------------
void setup() {
  Serial.begin(115200);
  PZEM_Serial.begin(9600);
  pinMode(RELAY_PIN, OUTPUT);
  switchRelay(false);

  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected!");

  delay(1000);

  // checkForOTA();

  delay(1000);

  // MQTT
  mqtt.setServer(mqtt_server, mqtt_port);
  mqtt.setCallback(mqttCallback);

  // -----------------------------
  // START PZEM TASK ON CORE 0
  // -----------------------------
  xTaskCreatePinnedToCore(
    readPZEMTask,
    "TaskPZEM",
    4096,
    NULL,
    1,
    &TaskPZEMHandle,
    0  // CORE 0
  );

  // -----------------------------
  // START MQTT TASK ON CORE 1
  // -----------------------------
  xTaskCreatePinnedToCore(
    mqttTask,
    "MQTTTask",
    4096,
    NULL,
    1,
    NULL,
    1  // CORE 1
  );
}


// -----------------------------
// LOOP
// -----------------------------
void loop() {

  now = millis();

if (now - lastTimeOTA >= OTA_INTERVAL && !otaInProgress) {
  lastTimeOTA = now;
  checkForOTA();
}

  if (!mqtt.connected()) reconnectMQTT();
  mqtt.loop();
}