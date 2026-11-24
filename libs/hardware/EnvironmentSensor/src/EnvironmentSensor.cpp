#include "EnvironmentSensor.h"

#include <BoardConfig.h>

#if FREEINK_CAP_TEMP_HUMIDITY

#include <Wire.h>
#include <soc/soc_caps.h>

namespace freeink {
namespace {

// SHT40 commands (datasheet). 0xFD = measure T+RH, high precision.
constexpr uint8_t CMD_MEASURE_HIGH_PRECISION = 0xFD;
constexpr uint8_t CMD_SOFT_RESET = 0x94;
constexpr uint32_t MEASURE_DELAY_MS = 10;  // high-precision conversion time (~8.3 ms max)

// The two supported parts are distinguished by I2C address.
constexpr uint8_t ADDR_SHT4X = 0x44;
constexpr uint8_t ADDR_SHTC3 = 0x70;

// SHTC3 commands (datasheet). 16-bit, unlike the SHT40's single byte.
constexpr uint16_t SHTC3_WAKE = 0x3517;
constexpr uint16_t SHTC3_SOFT_RESET = 0x805D;
constexpr uint16_t SHTC3_MEASURE_T_FIRST = 0x7866;  // polling mode, no clock stretching
constexpr uint32_t SHTC3_MEASURE_DELAY_MS = 13;     // normal-mode conversion (~12.1 ms)
constexpr uint32_t SHTC3_WAKE_DELAY_US = 240;

bool g_wireReady[2] = {false, false};
TwoWire& sensorWire() {
  const auto& s = BoardConfig::ACTIVE.sensors;
#if SOC_I2C_NUM > 1
  return s.i2cBus == 1 ? Wire1 : Wire;
#else
  return Wire;
#endif
}

void ensureWire() {
  const auto& s = BoardConfig::ACTIVE.sensors;
  const uint8_t bus =
#if SOC_I2C_NUM > 1
      s.i2cBus == 1 ? 1 : 0;
#else
      0;
#endif
  if (g_wireReady[bus]) return;
  auto& wire = sensorWire();
  wire.begin(s.i2cSda, s.i2cScl, s.i2cHz);
  g_wireReady[bus] = true;
}

bool sendCommand(uint8_t addr, uint8_t cmd) {
  ensureWire();
  auto& wire = sensorWire();
  wire.beginTransmission(addr);
  wire.write(cmd);
  return wire.endTransmission() == 0;
}

bool sendCommand16(uint8_t addr, uint16_t cmd) {
  ensureWire();
  auto& wire = sensorWire();
  wire.beginTransmission(addr);
  wire.write(static_cast<uint8_t>(cmd >> 8));
  wire.write(static_cast<uint8_t>(cmd & 0xFF));
  return wire.endTransmission() == 0;
}

// Sensirion CRC-8: polynomial 0x31, init 0xFF, over the two data bytes.
uint8_t crc8(uint8_t msb, uint8_t lsb) {
  uint8_t crc = 0xFF;
  const uint8_t data[2] = {msb, lsb};
  for (uint8_t b = 0; b < 2; ++b) {
    crc ^= data[b];
    for (uint8_t i = 0; i < 8; ++i) crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x31) : static_cast<uint8_t>(crc << 1);
  }
  return crc;
}

}  // namespace

bool EnvironmentSensor::begin() {
  const uint8_t addr = BoardConfig::ACTIVE.sensors.tempHumidityAddr;
  if (addr == 0) return false;
  const auto& s = BoardConfig::ACTIVE.sensors;
  if (s.i2cSda < 0 || s.i2cScl < 0 || s.i2cHz == 0) return false;
  ensureWire();
  if (addr == ADDR_SHTC3) {
    // The SHTC3 boots asleep and takes two-byte commands.
    if (!sendCommand16(addr, SHTC3_WAKE)) return false;
    delayMicroseconds(SHTC3_WAKE_DELAY_US);
    if (!sendCommand16(addr, SHTC3_SOFT_RESET)) return false;
    delay(2);
    begun_ = true;
    return true;
  }
  if (addr != ADDR_SHT4X) return false;
  if (!sendCommand(addr, CMD_SOFT_RESET)) return false;  // also probes the ACK
  delay(2);                                              // soft-reset settle (~1 ms)
  begun_ = true;
  return true;
}

bool EnvironmentSensor::read(float& tempC, float& humidityPct) {
  const uint8_t addr = BoardConfig::ACTIVE.sensors.tempHumidityAddr;
  if (!begun_ || addr == 0) return false;
  const bool shtc3 = addr == ADDR_SHTC3;
  if (shtc3) {
    // Every SHTC3 measurement returns the part to sleep, so wake it each time.
    if (!sendCommand16(addr, SHTC3_WAKE)) return false;
    delayMicroseconds(SHTC3_WAKE_DELAY_US);
    if (!sendCommand16(addr, SHTC3_MEASURE_T_FIRST)) return false;
    delay(SHTC3_MEASURE_DELAY_MS);
  } else {
    if (!sendCommand(addr, CMD_MEASURE_HIGH_PRECISION)) return false;
    delay(MEASURE_DELAY_MS);
  }

  auto& wire = sensorWire();
  if (wire.requestFrom(addr, static_cast<uint8_t>(6), static_cast<uint8_t>(true)) < 6) return false;
  uint8_t b[6];
  for (uint8_t i = 0; i < 6; ++i) b[i] = wire.read();
  if (crc8(b[0], b[1]) != b[2] || crc8(b[3], b[4]) != b[5]) return false;

  const uint16_t tRaw = static_cast<uint16_t>(b[0] << 8 | b[1]);
  const uint16_t rhRaw = static_cast<uint16_t>(b[3] << 8 | b[4]);
  // SHT4x scales 16-bit counts by 65535, the SHTC3 by 65536, and their humidity
  // transfer functions differ (SHT4x is linearised around -6 %RH).
  const float scale = shtc3 ? 65536.0f : 65535.0f;
  tempC = -45.0f + 175.0f * (static_cast<float>(tRaw) / scale);
  float rh = shtc3 ? 100.0f * (static_cast<float>(rhRaw) / scale)
                   : -6.0f + 125.0f * (static_cast<float>(rhRaw) / scale);
  if (rh < 0.0f) rh = 0.0f;
  if (rh > 100.0f) rh = 100.0f;
  humidityPct = rh;
  return true;
}

}  // namespace freeink

#else  // FREEINK_CAP_TEMP_HUMIDITY — sensor absent.

namespace freeink {
bool EnvironmentSensor::begin() { return false; }
bool EnvironmentSensor::read(float&, float&) { return false; }
}  // namespace freeink

#endif  // FREEINK_CAP_TEMP_HUMIDITY
