#include "main.h"

// Over-temperature cutoff for the heater relays.
//
// This is a cutoff, not a thermostat: it never calls for heat, it only decides
// whether a block is permitted to heat. The relay closes only while a block's
// gating reading is present and in range - so a board off the bus, a dead
// sensor, or a cold start all leave the heater off rather than on.
//
// It reads the same converted degF values that get published, which means it
// inherits the TMP36 assumption documented in main.h. That assumption has not
// been checked against a reference thermometer. Until it is, treat this as a
// backstop rather than a safety-rated device.

// Column 4 of a linePoints[] row is the outlet temperature: rows run
// {F,T,P} inlet then {F,T,P} outlet.
#define OUTLET_TEMP_INDEX 4

// Lines belonging to each block, 0-based, per the Block column of the layout
// sheet. Custom spans six lines off one relay; the other three are one line
// each, so for them the primary and the monitored set are the same sensor.
static const uint8_t CUSTOM_LINES[] = {0, 1, 2, 3, 4, 5};
static const uint8_t KRAKEN_LINES[] = {6};
static const uint8_t CONVENTIONAL_LINES[] = {7};
static const uint8_t SUNDRAKE_LINES[] = {8};

struct HeaterGroup {
  uint8_t pin;
  const char *name;
  // Must be readable and in range for the relay to close. One sensor has to
  // hold this role: without a required reading, a block whose sensors are all
  // off the bus would be unmonitored and permitted.
  uint8_t primaryLine;
  // Every line in the block. Any of these reading over the limit trips the
  // relay, so the five lines that are not the primary still contribute
  // protection without becoming five new ways to lose heat: one that is
  // unreadable is simply not consulted.
  const uint8_t *lines;
  uint8_t lineCount;
};

static const HeaterGroup HEATERS[] = {
  {HEATER_CUSTOM_PIN,       "Custom",       0, CUSTOM_LINES,       6}, // TZ10..TZ15
  {HEATER_KRAKEN_PIN,       "Kraken",       6, KRAKEN_LINES,       1}, // TZ16
  {HEATER_CONVENTIONAL_PIN, "Conventional", 7, CONVENTIONAL_LINES, 1}, // TZ17
  {HEATER_SUNDRAKE_PIN,     "Sundrake",     8, SUNDRAKE_LINES,     1}, // TZ18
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

// Which group a line belongs to, or -1. Linear over four entries.
static int groupForLine(int lineIndex) {
  for (int i = 0; i < HEATER_COUNT; i++) {
    for (int j = 0; j < HEATERS[i].lineCount; j++) {
      if (HEATERS[i].lines[j] == lineIndex) {
        return i;
      }
    }
  }
  return -1;
}

bool heaterOnForLine(int lineIndex) {
  int group = groupForLine(lineIndex);
  return group < 0 ? false : heaterOn[group];
}

const char *blockNameForLine(int lineIndex) {
  int group = groupForLine(lineIndex);
  return group < 0 ? "unassigned" : HEATERS[group].name;
}

// Called from loop(). The real response time is set by how often sensorTask
// refreshes the cache, not by how often we look at it.
void updateHeaterInterlock() {
  float temp[9];
  bool ready[9];

  if (xSemaphoreTake(sensorDataMutex, portMAX_DELAY) != pdTRUE) {
    return; // portMAX_DELAY can't actually fail; leave the relays as they are
  }
  for (int line = 0; line < 9; line++) {
    ready[line] = cachedLineReady[line][OUTLET_TEMP_INDEX];
    temp[line] = cachedLineValue[line][OUTLET_TEMP_INDEX];
  }
  xSemaphoreGive(sensorDataMutex);

  for (int i = 0; i < HEATER_COUNT; i++) {
    const HeaterGroup &group = HEATERS[i];

    // Trip the moment we exceed the limit, but require a real drop before
    // re-closing so a line sitting at the limit doesn't cycle the relay.
    float limit = heaterOn[i] ? (float)TEMP_MAX_F : (float)(TEMP_MAX_F - TEMP_HYSTERESIS_F);

    // Below TEMP_MIN_F means a disconnected or shorted sensor, not a cold line.
    uint8_t primary = group.primaryLine;
    bool allow = ready[primary] && !isnan(temp[primary]) &&
                 temp[primary] >= TEMP_MIN_F && temp[primary] <= limit;

    // Any other line in the block reading over the limit trips it too. A
    // sensor that is unreadable, or reading implausibly low, carries no
    // information and is skipped rather than treated as a fault: the primary
    // is what guarantees the block is monitored at all. A sensor failing high
    // does trip the relay, which is the safe direction to be wrong in.
    for (int j = 0; allow && j < group.lineCount; j++) {
      uint8_t line = group.lines[j];
      if (ready[line] && !isnan(temp[line]) && temp[line] > limit) {
        allow = false;
      }
    }

    heaterOn[i] = allow;
    digitalWrite(group.pin, allow ? HEATER_ON : HEATER_OFF);
  }
}
