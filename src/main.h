
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Adafruit_ADS7128.h>
#include <Adafruit_ADS7830.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

// ===== WiFi / MQTT credentials =====
// Real values live in secrets.h (gitignored, not committed). Copy
// secrets.h.example to secrets.h and fill it in on a fresh clone.
#include "secrets.h"

#define MQTT_PORT 1883
#define MQTT_CLIENT_ID "esp32-deposition-monitor"

#define MQTT_TOPIC_PREFIX "deposition/"
#define MQTT_PUBLISH_INTERVAL_MS 5000
#define MQTT_RECONNECT_INTERVAL_MS 5000
#define WIFI_RECONNECT_INTERVAL_MS 5000

#define SENSOR_SAMPLE_INTERVAL_MS 3000

// ESP32 DevKit V1 default I2C pins
#define Wire_I2C_SDA 21
#define Wire_I2C_SCL 22

#define Wire1_I2C_SDA 33
#define Wire1_I2C_SCL 32

#define ADS1_ADDR 0x10
#define ADS2_ADDR 0x11
#define ADS3_ADDR 0x17
#define ADS4_ADDR 0x12
#define ADS5_ADDR 0x48 // Board E is an ADS7830 (default address), not an ADS7128
#define ADS6_ADDR 0x11
#define ADS7_ADDR 0x17

// Set this to your AVDD voltage (3.3 or 5.0)
#define ADS_VREF 5.0
#define FILTER_SAMPLE_COUNT 5 // Number of samples for median filtering

// Board E (ADS7830) specifics: 8-bit conversions referenced to the chip's
// internal 2.5V reference, and its inputs sit behind a divide-by-2 network so
// a 0-5V sensor swing arrives at the pin as 0-2.5V. Reads are scaled back up
// by ADS7830_INPUT_DIVIDER so doMath() sees the same 0-5V range as every
// other board.
#define ADS7830_VREF 2.5
#define ADS7830_COUNTS 256.0
#define ADS7830_INPUT_DIVIDER 2.0

#define HEARTBEAT_LED_PIN 17
#define HEARTBEAT_BLINK_INTERVAL_MS 500

#define TEMP_MIN_F 0.0
#define TEMP_MAX_F 150.0

// ===== Heater interlock =====
// One relay per heater block, per the Block column of
// Sensor_layout/Deposition Build up Sensors.xlsx. Driving a pin LOW opens its
// relay and kills that block's heater. Each block is gated by a single outlet
// temperature; the group table lives in heaters.cpp.
#define HEATER_CUSTOM_PIN 14       // Lines 1-6, gated off line 1
#define HEATER_KRAKEN_PIN 27       // Line 7
#define HEATER_CONVENTIONAL_PIN 26 // Line 8
#define HEATER_SUNDRAKE_PIN 25     // Line 9

#define HEATER_ON HIGH
#define HEATER_OFF LOW

// After an over-temp trip the block must cool this far below TEMP_MAX_F before
// the relay re-closes. Without it a temperature parked on the limit chatters
// the relay every sample.
#define TEMP_HYSTERESIS_F 5.0

// ===== Types =====

// Sensor tag naming convention from Sensor_layout/Deposition Build up Sensors.xlsx:
// FZ#/TZ#/PZ# = Flow/Temperature/Pressure at Zone # (1-9 inlet, 10-18 outlet,
// zone N+9 is the outlet for the same line as inlet zone N). DS0 = tank TDS sensor.
// Exactly one of ads / ads7830 is set; the other stays null. Points on
// ADS7128 boards leave ads7830 off the initializer entirely (it zero-inits).
struct SensorPoint {
  Adafruit_ADS7128 *ads;
  bool *ready;
  uint8_t channel;
  const char *tag;
  int type; // 0 = flow, 1 = temperature, 2 = pressure, 3 = TDS
  Adafruit_ADS7830 *ads7830;
};

// ===== Globals (defined in globals.cpp) =====

extern Adafruit_ADS7128 ads1; // Board A, Wire
extern Adafruit_ADS7128 ads2; // Board B, Wire
extern Adafruit_ADS7128 ads3; // Board D, Wire
extern Adafruit_ADS7128 ads4; // Board C, Wire
extern Adafruit_ADS7830 ads5; // Board E, Wire1 (ADS7830 replacement)
extern Adafruit_ADS7128 ads6; // Board F, Wire1
extern Adafruit_ADS7128 ads7; // Board G, Wire1

// Written only by sensorTask; read directly by loop() for the heartbeat.
// Single-byte bools don't tear across cores, so no mutex needed for these.
extern bool ads1Ready;
extern bool ads2Ready;
extern bool ads3Ready;
extern bool ads4Ready;
extern bool ads5Ready;
extern bool ads6Ready;
extern bool ads7Ready;

extern bool heartbeatLedState;
extern unsigned long lastHeartbeatToggle;

extern WiFiClient wifiClient;
extern PubSubClient mqttClient;
extern unsigned long lastMqttPublish;
extern unsigned long lastMqttReconnectAttempt;
extern unsigned long lastWifiReconnectAttempt;

extern SensorPoint linePoints[9][6];
extern SensorPoint tankPoint;

// Shared sensor-value cache. Written only by sensorTask (the sole owner of
// Wire/Wire1), read only by loop() when publishing. Guarded by
// sensorDataMutex since floats can tear across cores.
extern SemaphoreHandle_t sensorDataMutex;
extern float cachedLineValue[9][6];
extern bool cachedLineReady[9][6];
extern float cachedTankValue;
extern bool cachedTankReady;

// ===== Function prototypes =====

// tasks.cpp
bool isDeviceOnBus(uint8_t addr);
bool isdeviceOnBus2(uint8_t addr);
void updateDeviceStatus();
float readPointVoltage(const SensorPoint &point, int channel);
float medianValueFilter(const SensorPoint &point, int channel, int numSamples = FILTER_SAMPLE_COUNT);
float doMath(const SensorPoint &point, float value);
void sensorTask(void *pvParameters);

// heaters.cpp
void setupHeaters();
void updateHeaterInterlock();

// main.cpp
void updateHeartbeatLed();
void ensureWiFiConnected();
void ensureMqttConnected();
void publishLine(int lineIndex);
void publishTank();
void publishAllLines();
