#include "main.h"
#include <algorithm>

bool isDeviceOnBus(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool isdeviceOnBus2(uint8_t addr) {
  Wire1.beginTransmission(addr);
  return Wire1.endTransmission() == 0;
}

// Pings each ADC's address and (re)initializes it if it has just
// appeared on the bus, so a device that's unplugged/replugged recovers
// without a reset. Only ever called from sensorTask.
void updateDeviceStatus() {
  bool ads1Present = isDeviceOnBus(ADS1_ADDR);
  if (ads1Present && !ads1Ready) {
    ads1Ready = ads1.begin(ADS1_ADDR, &Wire);
  } else if (!ads1Present) {
    ads1Ready = false;
  }

  bool ads2Present = isDeviceOnBus(ADS2_ADDR);
  if (ads2Present && !ads2Ready) {
    ads2Ready = ads2.begin(ADS2_ADDR, &Wire);
  } else if (!ads2Present) {
    ads2Ready = false;
  }

  bool ads3Present = isDeviceOnBus(ADS3_ADDR);
  if (ads3Present && !ads3Ready) {
    ads3Ready = ads3.begin(ADS3_ADDR, &Wire);
  } else if (!ads3Present) {
    ads3Ready = false;
  }

  bool ads4Present = isDeviceOnBus(ADS4_ADDR);
  if (ads4Present && !ads4Ready) {
    ads4Ready = ads4.begin(ADS4_ADDR, &Wire);
  } else if (!ads4Present) {
    ads4Ready = false;
  }

  bool ads5Present = isdeviceOnBus2(ADS5_ADDR);
  if (ads5Present && !ads5Ready) {
    ads5Ready = ads5.begin(ADS5_ADDR, &Wire1);
  } else if (!ads5Present) {
    ads5Ready = false;
  }

  bool ads6Present = isdeviceOnBus2(ADS6_ADDR);
  if (ads6Present && !ads6Ready) {
    ads6Ready = ads6.begin(ADS6_ADDR, &Wire1);
  } else if (!ads6Present) {
    ads6Ready = false;
  }

  bool ads7Present = isdeviceOnBus2(ADS7_ADDR);
  if (ads7Present && !ads7Ready) {
    ads7Ready = ads7.begin(ADS7_ADDR, &Wire1);
  } else if (!ads7Present) {
    ads7Ready = false;
  }
}

// Returns the sensor-side voltage for a point, hiding the difference between
// the ADS7128 boards (12-bit, volts straight from the driver) and board E's
// ADS7830 (8-bit counts against a 2.5V internal reference, behind a /2 input
// divider). Both paths hand back a 0-5V figure for doMath().
float readPointVoltage(const SensorPoint &point, int channel) {
  if (point.ads7830 != nullptr) {
    int16_t counts = point.ads7830->readADCsingle(channel);
    if (counts < 0) {
      return 0; // read failed; treat as 0V, updateDeviceStatus() clears ready
    }
    return (counts / ADS7830_COUNTS) * ADS7830_VREF * ADS7830_INPUT_DIVIDER;
  }
  return point.ads->analogReadVoltage(channel, ADS_VREF);
}

float medianValueFilter(const SensorPoint &point, int channel, int numSamples) {
  float samples[numSamples];
  for (int i = 0; i < numSamples; i++) {
    samples[i] = readPointVoltage(point, channel);
    delay(10); // small delay between samples
  }
  // Sort the samples to find the median
  std::sort(samples, samples + numSamples);
  return samples[numSamples / 2]; // return the median value
}

float doMath(const SensorPoint &point, float value) {
  //  conversion factors for different sensor types; adjust as needed
  switch (point.type) {
    case 0: // flow
      return ((3.347 * value) - 1.145); // example conversion factor for flow
    case 1: // temperature
      return (value * 60) + 2; // example conversion for TMP36
    case 2: // pressure
      return (value * 25) - 12.5; // example conversion factor for pressure
    case 3: { // TDS
      float temperature = 25.0; // Placeholder for actual temperature reading
      // temperature compensation formula: fFinalResult(25^C) = fFinalResult(current)/(1.0+0.02*(fTP-25.0));
      float compensationCoefficient = 1.0 + 0.02 * (temperature - 25.0);
      float compensationVoltage = value / compensationCoefficient;
      float tdsValue = (133.42 * compensationVoltage * compensationVoltage * compensationVoltage
                         - 255.86 * compensationVoltage * compensationVoltage
                         + 857.39 * compensationVoltage) * 0.5;
      return tdsValue;
    }
    default:
      return value; // no conversion
  }
}

// Runs on its own task/core; the sole owner of Wire/Wire1. Checks device
// presence (with hot-plug recovery), samples + converts every point, and
// publishes the results into the mutex-protected cache for loop() to read.
void sensorTask(void *pvParameters) {
  for (;;) {
    updateDeviceStatus();

    float localLineValue[9][6];
    bool localLineReady[9][6];
    for (int lineIndex = 0; lineIndex < 9; lineIndex++) {
      for (int i = 0; i < 6; i++) {
        SensorPoint &point = linePoints[lineIndex][i];
        localLineReady[lineIndex][i] = *point.ready;
        if (localLineReady[lineIndex][i]) {
          localLineValue[lineIndex][i] = doMath(point, medianValueFilter(point, point.channel));
        }
      }
    }

    bool localTankReady = *tankPoint.ready;
    float localTankValue = localTankReady ? doMath(tankPoint, medianValueFilter(tankPoint, tankPoint.channel)) : 0;

    if (xSemaphoreTake(sensorDataMutex, portMAX_DELAY) == pdTRUE) {
      memcpy(cachedLineValue, localLineValue, sizeof(cachedLineValue));
      memcpy(cachedLineReady, localLineReady, sizeof(cachedLineReady));
      cachedTankValue = localTankValue;
      cachedTankReady = localTankReady;
      xSemaphoreGive(sensorDataMutex);
    }

    vTaskDelay(pdMS_TO_TICKS(SENSOR_SAMPLE_INTERVAL_MS));
  }
}
