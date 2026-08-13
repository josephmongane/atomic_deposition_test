#include "main.h"

void updateHeartbeatLed() {
  if (ads1Ready && ads2Ready && ads3Ready && ads4Ready && ads5Ready && ads6Ready && ads7Ready) {
    unsigned long now = millis();
    if (now - lastHeartbeatToggle >= HEARTBEAT_BLINK_INTERVAL_MS) {
      lastHeartbeatToggle = now;
      heartbeatLedState = !heartbeatLedState;
      digitalWrite(HEARTBEAT_LED_PIN, heartbeatLedState);
    }
  } else {
    heartbeatLedState = false;
    digitalWrite(HEARTBEAT_LED_PIN, LOW);
  }
}

void ensureWiFiConnected() {
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }
  unsigned long now = millis();
  if (now - lastWifiReconnectAttempt < WIFI_RECONNECT_INTERVAL_MS) {
    return;
  }
  lastWifiReconnectAttempt = now;
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void ensureMqttConnected() {
  if (mqttClient.connected()) {
    return;
  }
  unsigned long now = millis();
  if (now - lastMqttReconnectAttempt < MQTT_RECONNECT_INTERVAL_MS) {
    return;
  }
  lastMqttReconnectAttempt = now;
  mqttClient.connect(MQTT_CLIENT_ID, MQTT_USERNAME, MQTT_PASSWORD);
}

void publishLine(int lineIndex) {
  JsonDocument doc;
  doc["line"] = lineIndex + 1;

  bool lineReady = true;
  if (xSemaphoreTake(sensorDataMutex, portMAX_DELAY) == pdTRUE) {
    for (int i = 0; i < 6; i++) {
      const char *tag = linePoints[lineIndex][i].tag;
      if (cachedLineReady[lineIndex][i]) {
        doc[tag] = cachedLineValue[lineIndex][i];
      } else {
        doc[tag] = nullptr;
      }
      lineReady &= cachedLineReady[lineIndex][i];
    }
    xSemaphoreGive(sensorDataMutex);
  }
  doc["all_ready"] = lineReady;

  char topic[32];
  snprintf(topic, sizeof(topic), "%sline%d", MQTT_TOPIC_PREFIX, lineIndex + 1);

  char payload[256];
  size_t len = serializeJson(doc, payload, sizeof(payload));
  mqttClient.publish(topic, payload, len);
}

void publishTank() {
  JsonDocument doc;
  float value = 0;
  bool ready = false;
  if (xSemaphoreTake(sensorDataMutex, portMAX_DELAY) == pdTRUE) {
    value = cachedTankValue;
    ready = cachedTankReady;
    xSemaphoreGive(sensorDataMutex);
  }
  if (ready) {
    doc[tankPoint.tag] = value;
  } else {
    doc[tankPoint.tag] = nullptr;
  }
  doc["all_ready"] = ready;

  char topic[32];
  snprintf(topic, sizeof(topic), "%stank", MQTT_TOPIC_PREFIX);

  char payload[128];
  size_t len = serializeJson(doc, payload, sizeof(payload));
  mqttClient.publish(topic, payload, len);
}

void publishAllLines() {
  for (int lineIndex = 0; lineIndex < 9; lineIndex++) {
    publishLine(lineIndex);
  }
  publishTank();
}

void setup() {
  pinMode(HEARTBEAT_LED_PIN, OUTPUT);
  digitalWrite(HEARTBEAT_LED_PIN, LOW);

  // Before anything else that can block: every heater relay opens at boot and
  // stays open until the interlock has real temperatures to judge.
  setupHeaters();

  Wire.begin(Wire_I2C_SDA, Wire_I2C_SCL);
  Wire1.begin(Wire1_I2C_SDA, Wire1_I2C_SCL);

  sensorDataMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(sensorTask, "SensorTask", 4096, NULL, 1, NULL, 0);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
}

void loop() {
  updateHeartbeatLed();
  // Runs unconditionally, ahead of the network work below, so a WiFi or MQTT
  // stall can never delay an over-temp cutoff.
  updateHeaterInterlock();

  ensureWiFiConnected();
  if (WiFi.status() == WL_CONNECTED) {
    ensureMqttConnected();
    if (mqttClient.connected()) {
      mqttClient.loop();

      unsigned long now = millis();
      if (now - lastMqttPublish >= MQTT_PUBLISH_INTERVAL_MS) {
        lastMqttPublish = now;
        publishAllLines();
      }
    }
  }
  delay(50);
}
