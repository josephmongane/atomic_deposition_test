#include "main.h"

// Over-temperature cutoff for the heater relays.
//
// This is a cutoff, not a thermostat: it never calls for heat, it only decides
// whether a block is permitted to heat. Each block is gated by one outlet
// temperature, and the relay closes only while that reading is present and in
// range - so a board off the bus, a dead sensor, or a cold start all leave the
// heater off rather than on.

// Column 4 of a linePoints[] row is the outlet temperature: rows run
// {F,T,P} inlet then {F,T,P} outlet.
#define OUTLET_TEMP_INDEX 4

struct HeaterGroup {
  uint8_t pin;
  uint8_t lineIndex; // 0-based row in linePoints[]
};

// Blocks per the layout sheet. Custom spans lines 1-6 but is gated off line 1's
// outlet alone, so one sensor stands in for the whole block.
static const HeaterGroup HEATERS[] = {
  {HEATER_CUSTOM_PIN,       0}, // TZ10
  {HEATER_KRAKEN_PIN,       6}, // TZ16
  {HEATER_CONVENTIONAL_PIN, 7}, // TZ17
  {HEATER_SUNDRAKE_PIN,     8}, // TZ18
};
static const int HEATER_COUNT = sizeof(HEATERS) / sizeof(HEATERS[0]);

// Current relay state, and the hysteresis latch: which limit applies depends on
// whether the heater is already on.
static bool heaterOn[HEATER_COUNT] = {false, false, false, false};

void setupHeaters() {
  for (int i = 0; i < HEATER_COUNT; i++) {
    // Drive the pin before switching it to an output, so a latch left over from
    // the previous run can't glitch the relay closed for an instant at boot.
    digitalWrite(HEATERS[i].pin, HEATER_OFF);
    pinMode(HEATERS[i].pin, OUTPUT);
    digitalWrite(HEATERS[i].pin, HEATER_OFF);
    heaterOn[i] = false;
  }
}

// Called from loop(). The real response time is set by how often sensorTask
// refreshes the cache, not by how often we look at it.
void updateHeaterInterlock() {
  float temp[HEATER_COUNT];
  bool ready[HEATER_COUNT];

  if (xSemaphoreTake(sensorDataMutex, portMAX_DELAY) != pdTRUE) {
    return; // portMAX_DELAY can't actually fail; leave the relays as they are
  }
  for (int i = 0; i < HEATER_COUNT; i++) {
    ready[i] = cachedLineReady[HEATERS[i].lineIndex][OUTLET_TEMP_INDEX];
    temp[i] = cachedLineValue[HEATERS[i].lineIndex][OUTLET_TEMP_INDEX];
  }
  xSemaphoreGive(sensorDataMutex);

  for (int i = 0; i < HEATER_COUNT; i++) {
    // Trip the moment we exceed the limit, but require a real drop before
    // re-closing so a line sitting at the limit doesn't cycle the relay.
    float limit = heaterOn[i] ? (float)TEMP_MAX_F : (float)(TEMP_MAX_F - TEMP_HYSTERESIS_F);
    // Below TEMP_MIN_F means a disconnected or shorted sensor, not a cold line.
    bool allow = ready[i] && !isnan(temp[i]) && temp[i] >= TEMP_MIN_F && temp[i] <= limit;

    heaterOn[i] = allow;
    digitalWrite(HEATERS[i].pin, allow ? HEATER_ON : HEATER_OFF);
  }
}
