// BMP58x, INA226, TSL2591, LTR-390UV, SPS30 and IM73D122. Each is identified from the chip before it
// is used, so a reading carries the right model. Included by main.cpp after its shared helpers.
#pragma once
#include <Adafruit_BMP5xx.h>
#include <Adafruit_LTR390.h>
#include <Adafruit_TSL2591.h>
#include <INA226.h>
#include <SensirionI2cSps30.h>
#include <soc/soc_caps.h>
#if SOC_I2S_SUPPORTS_PDM2PCM  // C3 and C6 receive PDM but cannot turn it into samples
#include <ESP_I2S.h>
#endif
#include "noise_level.h"

static SensorLocation bmp5Location = {false, 0}, ina226Location = {false, 0}, tsl2591Location = {false, 0},
                      ltr390Location = {false, 0}, sps30Location = {false, 0};
static uint8_t bmp5Address = 0, bmp5ChipId = 0, ina226Address = 0;
static Adafruit_BMP5xx bmp5;
static INA226* ina226 = nullptr;
static Adafruit_TSL2591 tsl2591;
static Adafruit_LTR390 ltr390;
static SensirionI2cSps30 sps30;

// Datasheet: counts per UV index at gain 18, 20 bit
const float LTR390_COUNTS_PER_UVI = 1810.0f;
// shortcut: the usual breakout's 0.1 ohm shunt (0.8 A full scale); make it a setting if boards differ.
const float INA226_SHUNT_OHMS = 0.1f;

// BMP580 and BMP581 report the same chip ID, so the bmp5_model setting says which is fitted.
static const char* bmp5Name() {
  if (bmp5ChipId == 0x51) return "BMP585";
  if (!strcmp(BMP5_MODEL, "BMP580")) return "BMP580";
  if (!strcmp(BMP5_MODEL, "BMP581")) return "BMP581";
  return "BMP58x";
}

// A register of 1 or 2 bytes, high byte first. -1 if the device does not answer.
static int32_t readRegister(TwoWire& wire, uint8_t address, uint8_t reg, uint8_t bytes) {
  wire.beginTransmission(address);
  wire.write(reg);
  if (wire.endTransmission() != 0 || wire.requestFrom(address, bytes) != bytes) return -1;
  int32_t value = 0;
  while (bytes--) value = value << 8 | wire.read();
  return value;
}

static void sensorFound(SensorLocation& location, int bus, const char* name, uint8_t address) {
  location.found = true;
  location.bus = bus;
  Serial.printf("%s found on %s bus at 0x%02X\n", name, bus ? "SECONDARY" : "PRIMARY", address);
  char status[20];
  snprintf(status, sizeof(status), "Found %s", name);
  updateBootStatus(status);
}

static void scanExtraSensors() {
  for (int bus = 0; bus < (HAS_DUAL_I2C() ? 2 : 1); bus++) {
    TwoWire& wire = *getI2CBus(bus);

    for (uint8_t address : {0x47, 0x46}) {
      if (bmp5Location.found) break;
      int32_t id = readRegister(wire, address, 0x01, 1);
      if (id != 0x50 && id != 0x51) continue;
      bmp5Address = address;
      bmp5ChipId = id;
      sensorFound(bmp5Location, bus, id == 0x51 ? "BMP585" : "BMP58x", address);
    }

    // INA226 and INA219 share addresses. Only the INA226 has TI's ID registers; the INA219 is
    // recognised by the value its configuration register takes after a reset.
    for (uint8_t address : {0x40, 0x41, 0x44, 0x45}) {
      if (!isI2CDeviceAvailable(address, wire)) continue;
      if (readRegister(wire, address, 0xFE, 2) == 0x5449) {
        if (!ina226Location.found && readRegister(wire, address, 0xFF, 2) == 0x2260) {
          ina226Address = address;
          sensorFound(ina226Location, bus, "INA226", address);
        }
      } else if (!sensorLocations.ina219.found) {
        wire.beginTransmission(address);
        wire.write(0x00);
        wire.write(0x80);
        wire.write(0x00);
        if (wire.endTransmission() == 0 && readRegister(wire, address, 0x00, 2) == 0x399F) {
          INA219_I2C_ADDRESS = address;
          sensorFound(sensorLocations.ina219, bus, "INA219", address);
        }
      }
    }

    // Command bit plus the ID register
    if (!tsl2591Location.found && readRegister(wire, 0x29, 0xA0 | 0x12, 1) == 0x50)
      sensorFound(tsl2591Location, bus, "TSL2591", 0x29);

    int32_t part = readRegister(wire, 0x53, 0x06, 1);
    if (!ltr390Location.found && part >= 0 && part >> 4 == 0xB) sensorFound(ltr390Location, bus, "LTR-390UV", 0x53);

    if (!sps30Location.found && isI2CDeviceAvailable(0x69, wire)) {
      sps30.begin(wire, 0x69);
      int8_t product[9] = {0};
      // Only an SPS30 answers with this product type; an IMU also lives at 0x69
      if (sps30.readProductType(product, 8) == 0 && !strcmp((const char*)product, "00080000"))
        sensorFound(sps30Location, bus, "SPS30", 0x69);
    }
  }
}

static void initBmp5() {
  bmp5Available = !DISABLE_BMP5 && bmp5Location.found && bmp5.begin(bmp5Address, getI2CBus(bmp5Location.bus));
  if (!bmp5Available) return;
  bmp5.setTemperatureOversampling(BMP5XX_OVERSAMPLING_8X);
  bmp5.setPressureOversampling(BMP5XX_OVERSAMPLING_16X);
  bmp5.setIIRFilterCoeff(BMP5XX_IIR_FILTER_BYPASS);  // each cycle is a separate reading
  Serial.printf("%s initialised\n", bmp5Name());
  if (BMP5_MODEL[0] && strcmp(BMP5_MODEL, "BMP580") && strcmp(BMP5_MODEL, "BMP581"))
    Serial.println("bmp5_model must be BMP580 or BMP581; sending BMP58x until it is");
}

static void initExtraSensors() {
  if (!DISABLE_INA226 && ina226Location.found) {
    ina226 = new INA226(ina226Address, getI2CBus(ina226Location.bus));
    ina226Available = ina226->begin() && ina226->setMaxCurrentShunt(0.8f, INA226_SHUNT_OHMS) == INA226_ERR_NONE;
    Serial.println(ina226Available ? "INA226 initialised" : "INA226 would not start: check its wiring");
  }
  if (!DISABLE_TSL2591 && tsl2591Location.found) {
    tsl2591Available = tsl2591.begin(getI2CBus(tsl2591Location.bus));
    Serial.println(tsl2591Available ? "TSL2591 initialised" : "TSL2591 would not start: check its wiring");
  }
  if (!DISABLE_LTR390 && ltr390Location.found) {
    ltr390Available = ltr390.begin(getI2CBus(ltr390Location.bus));
    if (ltr390Available) {
      ltr390.setMode(LTR390_MODE_UVS);
      ltr390.setGain(LTR390_GAIN_18);
      ltr390.setResolution(LTR390_RESOLUTION_20BIT);
    }
    Serial.println(ltr390Available ? "LTR-390UV initialised" : "LTR-390UV would not start: check its wiring");
  }
  if (!DISABLE_SPS30 && sps30Location.found) {
    sps30.begin(*getI2CBus(sps30Location.bus), 0x69);
    sps30.stopMeasurement();  // still running if only the board restarted
    sps30Available = sps30.startMeasurement(SPS30_OUTPUT_FORMAT_OUTPUT_FORMAT_UINT16) == 0;
    Serial.println(sps30Available ? "SPS30 initialised" : "SPS30 would not start: it needs 5 V");
  }
  if (MIC_CLK_PIN >= 0 && MIC_DATA_PIN >= 0) {
#if SOC_I2S_SUPPORTS_PDM2PCM  // C3 and C6 receive PDM but cannot turn it into samples
    micAvailable = true;
    Serial.printf("IM73D122 microphone on CLK=%d, DATA=%d\n", MIC_CLK_PIN, MIC_DATA_PIN);
#else
    Serial.println("Noise: this chip cannot read a PDM microphone. Use an ESP32 or ESP32-S3, or set mic_clk=-1.");
#endif
  }
}

#if SOC_I2S_SUPPORTS_PDM2PCM  // C3 and C6 receive PDM but cannot turn it into samples
// One second of sound. NAN if the microphone gives nothing.
static float readNoise() {
  I2SClass i2s;
  i2s.setPinsPdmRx(MIC_CLK_PIN, MIC_DATA_PIN);
  if (!i2s.begin(I2S_MODE_PDM_RX, NOISE_SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO)) return NAN;
  NoiseMeter meter;
  int16_t block[512];
  const uint32_t settle = NOISE_SAMPLE_RATE / 5, total = settle + NOISE_SAMPLE_RATE;
  for (uint32_t done = 0; done < total;) {
    size_t got = i2s.readBytes((char*)block, sizeof(block)) / sizeof(block[0]);
    if (!got) return NAN;
    for (size_t i = 0; i < got; i++, done++) meter.add(block[i], done < settle);
  }
  return meter.decibels();
}
#endif

static void readExtraSensors() {
  if (bmp5Available) {
    float v[2];
    bool ok = readMedian([](float* v) {
      if (!bmp5.performReading()) return false;
      v[0] = bmp5.pressure;  // hPa
      v[1] = bmp5.temperature;
      return v[0] >= 300 && v[0] <= 1250;
    }, {SPREAD_PRESSURE_HPA, SPREAD_TEMPERATURE_C}, v);
    noteReadResult(R_BMP5, ok);
    if (ok) {
      Serial.printf("%s:\n  Pressure: %.2f hPa, Temp: %.2f °C\n", bmp5Name(), v[0], v[1]);
      updateSensorReading("pressure", v[0], bmp5Name(), 1, "pressure");
      if (!DISABLE_BMP5_TEMPERATURE) updateSensorReading("temperature", v[1], bmp5Name(), 5, "temperature");
    } else {
      Serial.printf("%s read failed or the readings disagreed\n", bmp5Name());
    }
  }

  if (ina226Available) {
    float volts = ina226->getBusVoltage(), mA = ina226->getCurrent_mA(), mW = ina226->getPower_mW();
    if (ina226->getLastError() == 0) {
      Serial.printf("INA226:\n  Voltage: %.2f V, Current: %.1f mA, Power: %.1f mW\n", volts, mA, mW);
      updateSensorReading("voltage", volts, "INA226", 1, "voltage");
      updateSensorReading("current", mA, "INA226", 1, "current");
      updateSensorReading("power", mW, "INA226", 1, "power");
    } else {
      Serial.println("INA226: read failed");
    }
  }

  if (tsl2591Available) {
    // Medium gain first; step down in bright light and up in the dark
    auto sample = [](tsl2591Gain_t gain, tsl2591IntegrationTime_t time) {
      tsl2591.setGain(gain);
      tsl2591.setTiming(time);
      return tsl2591.getFullLuminosity();
    };
    uint32_t both = sample(TSL2591_GAIN_MED, TSL2591_INTEGRATIONTIME_200MS);
    uint16_t full = both & 0xFFFF;
    if (full > 37000) both = sample(TSL2591_GAIN_LOW, TSL2591_INTEGRATIONTIME_100MS);
    else if (full < 500) both = sample(TSL2591_GAIN_HIGH, TSL2591_INTEGRATIONTIME_400MS);
    full = both & 0xFFFF;
    // Total darkness divides zero by zero in the library
    float lux = full ? tsl2591.calculateLux(full, both >> 16) : 0;
    if (lux >= 0) {
      Serial.printf("TSL2591:\n  Light: %.2f lux\n", lux);
      updateSensorReading("light", lux, "TSL2591", 1, "light_level");
    } else {
      Serial.println("TSL2591: too bright to measure");
    }
  }

  if (ltr390Available) {
    for (uint32_t started = millis(); !ltr390.newDataAvailable() && millis() - started < 1000;) delay(20);
    if (ltr390.newDataAvailable()) {
      float uvi = ltr390.readUVS() / LTR390_COUNTS_PER_UVI;
      Serial.printf("LTR-390UV:\n  UV index: %.2f\n", uvi);
      updateSensorReading("uv", uvi, "LTR-390UV", 1, "uv_index");
    } else {
      Serial.println("LTR-390UV: no data");
    }
  }

  if (sps30Available) {
    uint16_t ready = 0, pm1, pm25, pm4, pm10, n05, n1, n25, n4, n10, size;
    if (sps30.readDataReadyFlag(ready) == 0 && ready &&
        sps30.readMeasurementValuesUint16(pm1, pm25, pm4, pm10, n05, n1, n25, n4, n10, size) == 0) {
      Serial.printf("SPS30:\n  PM1.0: %u, PM2.5: %u, PM10: %u µg/m³\n", pm1, pm25, pm10);
      updateSensorReading("pm1", pm1, "SPS30", 1, "pm1_0");
      updateSensorReading("pm2_5", pm25, "SPS30", 1, "pm2_5");
      updateSensorReading("pm10", pm10, "SPS30", 1, "pm10");
    } else {
      Serial.println("SPS30: no data");
    }
  }

#if SOC_I2S_SUPPORTS_PDM2PCM  // C3 and C6 receive PDM but cannot turn it into samples
  if (micAvailable) {
    float db = readNoise();
    if (!isnan(db)) {
      Serial.printf("IM73D122:\n  Noise: %.1f dB(A)\n", db);
      updateSensorReading("noise", db, "IM73D122", 1, "noise_level");
    } else {
      Serial.println("IM73D122: no signal, check mic_clk and mic_data");
    }
  }
#endif
}

// The fan would otherwise run all through deep sleep
static void sleepExtraSensors() {
  if (sps30Available) sps30.stopMeasurement();
}
