#include "main.h"

Adafruit_ADS7128 ads1; // Board A, Wire
Adafruit_ADS7128 ads2; // Board B, Wire
Adafruit_ADS7128 ads3; // Board D, Wire
Adafruit_ADS7128 ads4; // Board C, Wire
Adafruit_ADS7830 ads5; // Board E, Wire1 (ADS7830 replacement)
Adafruit_ADS7128 ads6; // Board F, Wire1
Adafruit_ADS7128 ads7; // Board G, Wire1

bool ads1Ready = false;
bool ads2Ready = false;
bool ads3Ready = false;
bool ads4Ready = false;
bool ads5Ready = false;
bool ads6Ready = false;
bool ads7Ready = false;


bool heartbeatLedState = false;
unsigned long lastHeartbeatToggle = 0;

WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);
unsigned long lastMqttPublish = 0;
unsigned long lastMqttReconnectAttempt = 0;
unsigned long lastWifiReconnectAttempt = 0;

// clang-format off
SensorPoint linePoints[9][6] = {
  // Line 1: inlet Z1 (Board A), outlet Z10 (Board D)
  { {&ads1, &ads1Ready, 7, "FZ1", 0},  {&ads1, &ads1Ready, 6, "TZ1", 1},  {&ads1, &ads1Ready, 5, "PZ1", 2},
    {&ads3, &ads3Ready, 4, "FZ10", 0}, {&ads3, &ads3Ready, 3, "TZ10", 1}, {&ads3, &ads3Ready, 2, "PZ10", 2} },
  // Line 2: inlet Z2 (Board A), outlet Z11 (Board D -> Board E)
  { {&ads1, &ads1Ready, 4, "FZ2", 0},  {&ads1, &ads1Ready, 3, "TZ2", 1},  {&ads1, &ads1Ready, 2, "PZ2", 2},
    {&ads3, &ads3Ready, 1, "FZ11", 0}, {&ads3, &ads3Ready, 0, "TZ11", 1}, {nullptr, &ads5Ready, 7, "PZ11", 2, &ads5} },
  // Line 3: inlet Z3 (Board A -> Board B), outlet Z12 (Board E)
  { {&ads1, &ads1Ready, 1, "FZ3", 0},  {&ads1, &ads1Ready, 0, "TZ3", 1},  {&ads2, &ads2Ready, 7, "PZ3", 2},
    {nullptr, &ads5Ready, 6, "FZ12", 0, &ads5}, {nullptr, &ads5Ready, 5, "TZ12", 1, &ads5}, {nullptr, &ads5Ready, 4, "PZ12", 2, &ads5} },
  // Line 4: inlet Z4 (Board B), outlet Z13 (Board E)
  { {&ads2, &ads2Ready, 6, "FZ4", 0},  {&ads2, &ads2Ready, 5, "TZ4", 1},  {&ads2, &ads2Ready, 4, "PZ4", 2},
    {nullptr, &ads5Ready, 3, "FZ13", 0, &ads5}, {nullptr, &ads5Ready, 2, "TZ13", 1, &ads5}, {nullptr, &ads5Ready, 1, "PZ13", 2, &ads5} },
  // Line 5: inlet Z5 (Board B), outlet Z14 (Board E -> Board F)
  { {&ads2, &ads2Ready, 3, "FZ5", 0},  {&ads2, &ads2Ready, 2, "TZ5", 1},  {&ads2, &ads2Ready, 1, "PZ5", 2},
    {nullptr, &ads5Ready, 0, "FZ14", 0, &ads5}, {&ads6, &ads6Ready, 7, "TZ14", 1}, {&ads6, &ads6Ready, 6, "PZ14", 2} },
  // Line 6: inlet Z6 (Board B -> Board C), outlet Z15 (Board F)
  { {&ads2, &ads2Ready, 0, "FZ6", 0},  {&ads4, &ads4Ready, 7, "TZ6", 1},  {&ads4, &ads4Ready, 6, "PZ6", 2},
    {&ads6, &ads6Ready, 5, "FZ15", 0}, {&ads6, &ads6Ready, 4, "TZ15", 1}, {&ads6, &ads6Ready, 3, "PZ15", 2} },
  // Line 7: inlet Z7 (Board C), outlet Z16 (Board F)
  { {&ads4, &ads4Ready, 5, "FZ7", 0},  {&ads4, &ads4Ready,	4, "TZ7",	1},	{&ads4, &ads4Ready,	3, "PZ7",	2},
    {&ads6, &ads6Ready,	2, "FZ16",	0}, {&ads6, &ads6Ready,	1, "TZ16",	1}, {&ads6, &ads6Ready,	0, "PZ16",	2} },
  // Line 8: inlet Z8 (Board C), outlet Z17 (Board G)
  { {&ads4, &ads4Ready, 2, "FZ8", 0},  {&ads4, &ads4Ready, 1, "TZ8", 1},  {&ads4, &ads4Ready, 0, "PZ8", 2},
    {&ads7, &ads7Ready, 7, "FZ17", 0}, {&ads7, &ads7Ready, 6, "TZ17", 1}, {&ads7, &ads7Ready, 5, "PZ17", 2} },
  // Line 9: inlet Z9 (Board D), outlet Z18 (Board G)
  { {&ads3, &ads3Ready, 7, "FZ9", 0},  {&ads3, &ads3Ready, 6, "TZ9", 1},  {&ads3, &ads3Ready, 5, "PZ9", 2},
    {&ads7, &ads7Ready, 4, "FZ18", 0}, {&ads7, &ads7Ready, 3, "TZ18", 1}, {&ads7, &ads7Ready, 2, "PZ18", 2} },
};
// clang-format on

// Tank TDS sensor, Board G channel A1
SensorPoint tankPoint = {&ads7, &ads7Ready, 1, "DS0", 3};

SemaphoreHandle_t sensorDataMutex;
float cachedLineValue[9][6];
bool cachedLineReady[9][6];
float cachedTankValue;
bool cachedTankReady;
