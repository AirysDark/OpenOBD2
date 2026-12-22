#include <cassert>
#include <cmath>
#include <cstdint>
#include "OpenOBD2.h"
#include "PIDs/PIDDatabase.h"
#include "Translation/Decoder.h"

class PidFake : public openobd2::IDiagnosticTransport {
public:
  bool exchange(const uint8_t* q, uint8_t n, uint8_t* r, uint8_t cap,
                uint8_t& len, uint32_t) override {
    if (!q || n != 2 || !r || cap < 3 || q[0] != 1) return false;
    r[0] = 0x41; r[1] = q[1]; len = 3;
    if (q[1] == 0x40) { if (cap < 6) return false; r[2] = 0x20; r[3] = 0; r[4] = 0; r[5] = 0; len = 6; return true; }
    if (q[1] == 0x03 || (q[1] >= 0x14 && q[1] <= 0x1B)) { if (cap < 4) return false; r[2] = q[1] == 0x03 ? 0x01 : (q[1] == 0x14 ? 0x64 : (q[1] == 0x15 ? 0x32 : (q[1] == 0x16 ? 0x40 : (q[1] == 0x17 ? 0x50 : (q[1] == 0x18 ? 0x60 : (q[1] == 0x19 ? 0x70 : (q[1] == 0x1A ? 0x80 : 0x90))))))); r[3] = q[1] == 0x03 ? 0x03 : (q[1] == 0x1B ? 0x90 : 0x80); len = 4; return true; }
    switch (q[1]) {
      case 0x0A: r[2] = 50; return true;
      case 0x2C: r[2] = 128; return true;
      case 0x2D: r[2] = 0x90; return true;
      case 0x2E: r[2] = 64; return true;
      case 0x33: r[2] = 100; return true;
      case 0x45: r[2] = 0x80; return true;
      case 0x4C: r[2] = 0xFF; return true;
      case 0x43: if (cap < 4) return false; r[2] = 0x00; r[3] = 0xFF; len = 4; return true;
      case 0x44: if (cap < 4) return false; r[2] = 0x80; r[3] = 0x00; len = 4; return true;
      case 0x0E: r[2] = 128; return true;
      case 0x2F: r[2] = 128; return true;
      case 0x46: r[2] = 60; return true;
      case 0x1F: case 0x21: case 0x31: case 0x32: case 0x4D: case 0x4E:
        if (cap < 4) return false;
        if (q[1] == 0x32) { r[2] = 0x80; r[3] = 0x00; }
        else { r[2] = 0x01; r[3] = 0x2C; }
        len = 4; return true;
      default: return false;
    }
  }
};

int main() {
  // The public metadata iterator exposes every registered PID and rejects out-of-range indexes.
  const uint8_t registeredCount = openobd2::pidCount();
  assert(registeredCount > 0);
  for (uint8_t i = 0; i < registeredCount; ++i) {
    const openobd2::PIDDescriptor* descriptor = openobd2::pidAt(i);
    assert(descriptor != 0 && descriptor->name != 0 && descriptor->units != 0);
    assert(openobd2::findPID(descriptor->mode, descriptor->pid) == descriptor);
    assert(descriptor->responseBytes > 0 && descriptor->responseBytes <= 6);
  }
  assert(openobd2::pidAt(registeredCount) == 0);
  const uint8_t fuelStatusBytes[] = {0x01, 0x03};
  openobd2::FuelSystemStatus bank1 = openobd2::FuelSystemStatus::OpenLoopInsufficientTemperature;
  openobd2::FuelSystemStatus bank2 = openobd2::FuelSystemStatus::OpenLoopInsufficientTemperature;
  assert(openobd2::Decoder::mode01FuelSystemStatus(fuelStatusBytes, 2, bank1, bank2));
  assert(bank1 == openobd2::FuelSystemStatus::ClosedLoopOxygenFeedback);
  assert(bank2 == openobd2::FuelSystemStatus::OpenLoopSystemFault);
  assert(!openobd2::Decoder::mode01FuelSystemStatus(fuelStatusBytes, 1, bank1, bank2));
  const uint8_t oxygenBytes[] = {0x64, 0x80};
  openobd2::OxygenSensorReading oxygen = {0.0f, 99.0f};
  assert(openobd2::Decoder::mode01OxygenSensor(oxygenBytes, 2, oxygen));
  assert(std::fabs(oxygen.voltage - 0.5f) < 0.001f);
  assert(std::fabs(oxygen.shortTermFuelTrimPercent) < 0.001f);
  assert(!openobd2::Decoder::mode01OxygenSensor(oxygenBytes, 1, oxygen));
  const uint8_t a50[] = {50};
  uint16_t fuelPressure = 0;
  assert(openobd2::Decoder::mode01FuelPressure(a50, 1, fuelPressure));
  assert(fuelPressure == 150);
  assert(!openobd2::Decoder::mode01FuelPressure(a50, 0, fuelPressure));
  const uint8_t a128[] = {128};
  float timing = 99.0f;
  assert(openobd2::Decoder::mode01TimingAdvance(a128, 1, timing));
  assert(std::fabs(timing) < 0.001f);
  float tank = 0;
  assert(openobd2::Decoder::mode01FuelTankLevel(a128, 1, tank));
  assert(std::fabs(tank - (128.0f * 100.0f / 255.0f)) < 0.001f);
  int16_t ambient = 0;
  const uint8_t a60[] = {60};
  assert(openobd2::Decoder::mode01AmbientTemperature(a60, 1, ambient));
  assert(ambient == 20);
  assert(openobd2::findPID(1, 0x43)); assert(openobd2::findPID(1, 0x44));
  assert(openobd2::findPID(1, 0x45)); assert(openobd2::findPID(1, 0x4C));
  assert(openobd2::findPID(1, 0x4D)); assert(openobd2::findPID(1, 0x4E));
  float throttlePercent = 0.0f;
  const uint8_t throttleHalf[] = {0x80};
  const uint8_t throttleFull[] = {0xFF};
  assert(openobd2::Decoder::mode01RelativeThrottlePosition(throttleHalf, 1, throttlePercent) && std::fabs(throttlePercent - (128.0f * 100.0f / 255.0f)) < 0.001f);
  assert(openobd2::Decoder::mode01CommandedThrottleActuator(throttleFull, 1, throttlePercent) && std::fabs(throttlePercent - 100.0f) < 0.001f);
  assert(!openobd2::Decoder::mode01RelativeThrottlePosition(throttleHalf, 0, throttlePercent));
  uint16_t milMinutes = 0;
  const uint8_t milTimeBytes[] = {0x01, 0x2C};
  assert(openobd2::Decoder::mode01RunTimeWithMILOn(milTimeBytes, 2, milMinutes) && milMinutes == 300);
  assert(openobd2::Decoder::mode01TimeSinceCodesCleared(milTimeBytes, 2, milMinutes) && milMinutes == 300);
  assert(!openobd2::Decoder::mode01TimeSinceCodesCleared(milTimeBytes, 1, milMinutes));
  const uint8_t load100[] = {0x00, 0xFF}; float translated = 0.0f;
  assert(openobd2::Decoder::mode01AbsoluteLoad(load100, 2, translated) && std::fabs(translated - 100.0f) < 0.001f);
  assert(!openobd2::Decoder::mode01AbsoluteLoad(load100, 1, translated));
  const uint8_t ratioOne[] = {0x80, 0x00};
  assert(openobd2::Decoder::mode01CommandedEquivalenceRatio(ratioOne, 2, translated) && std::fabs(translated - 1.0f) < 0.001f);
  assert(!openobd2::Decoder::mode01CommandedEquivalenceRatio(ratioOne, 1, translated));
  assert(openobd2::findPID(1, 0x03)); assert(openobd2::findPID(1, 0x14)); assert(openobd2::findPID(1, 0x15)); assert(openobd2::findPID(1, 0x16)); assert(openobd2::findPID(1, 0x17)); assert(openobd2::findPID(1, 0x18)); assert(openobd2::findPID(1, 0x19)); assert(openobd2::findPID(1, 0x1A)); assert(openobd2::findPID(1, 0x1B)); assert(openobd2::findPID(1, 0x0A)); assert(openobd2::findPID(1, 0x0E));
  assert(openobd2::findPID(1, 0x2C)); assert(openobd2::findPID(1, 0x2D)); assert(openobd2::findPID(1, 0x2E)); assert(openobd2::findPID(1, 0x2F)); assert(openobd2::findPID(1, 0x33)); assert(openobd2::findPID(1, 0x46));
  PidFake fake;
  openobd2::OpenOBD2 obd(fake);
  bool supported = false;
  assert(obd.isRegisteredPidSupported(0x43, supported) && supported);
  supported = true;
  assert(obd.isRegisteredPidSupported(0x44, supported) && !supported);
  supported = true;
  assert(!obd.isRegisteredPidSupported(0xFE, supported) && !supported);
  uint8_t supportBitmap[4] = {0xFF, 0xFF, 0xFF, 0xFF};
  assert(!obd.readSupportedPidBitmap(0x20, supportBitmap));
  assert(supportBitmap[0] == 0 && supportBitmap[1] == 0 &&
         supportBitmap[2] == 0 && supportBitmap[3] == 0);
  supportBitmap[0] = supportBitmap[1] = supportBitmap[2] = supportBitmap[3] = 0xFF;
  assert(!obd.readSupportedPidBitmap(0x21, supportBitmap));
  assert(supportBitmap[0] == 0 && supportBitmap[1] == 0 &&
         supportBitmap[2] == 0 && supportBitmap[3] == 0);
  assert(obd.readFuelSystemStatus(bank1, bank2));
  assert(bank1 == openobd2::FuelSystemStatus::ClosedLoopOxygenFeedback);
  assert(bank2 == openobd2::FuelSystemStatus::OpenLoopSystemFault);
  assert(obd.readOxygenSensor1(oxygen));
  assert(std::fabs(oxygen.voltage - 0.5f) < 0.001f);
  assert(std::fabs(oxygen.shortTermFuelTrimPercent) < 0.001f);
  assert(obd.readOxygenSensor2(oxygen));
  assert(std::fabs(oxygen.voltage - 0.25f) < 0.001f);
  assert(std::fabs(oxygen.shortTermFuelTrimPercent) < 0.001f);
  assert(obd.readOxygenSensor3(oxygen));
  assert(std::fabs(oxygen.voltage - 0.32f) < 0.001f);
  assert(std::fabs(oxygen.shortTermFuelTrimPercent) < 0.001f);
  assert(obd.readOxygenSensor4(oxygen));
  assert(std::fabs(oxygen.voltage - 0.4f) < 0.001f);
  assert(std::fabs(oxygen.shortTermFuelTrimPercent) < 0.001f);
  assert(obd.readOxygenSensor5(oxygen));
  assert(std::fabs(oxygen.voltage - 0.48f) < 0.001f);
  assert(std::fabs(oxygen.shortTermFuelTrimPercent) < 0.001f);
  assert(obd.readOxygenSensor6(oxygen));
  assert(std::fabs(oxygen.voltage - 0.56f) < 0.001f);
  assert(std::fabs(oxygen.shortTermFuelTrimPercent) < 0.001f);
  assert(obd.readOxygenSensor7(oxygen));
  assert(std::fabs(oxygen.voltage - 0.64f) < 0.001f);
  assert(std::fabs(oxygen.shortTermFuelTrimPercent) < 0.001f);
  assert(obd.readOxygenSensor8(oxygen));
  assert(std::fabs(oxygen.voltage - 0.72f) < 0.001f);
  assert(std::fabs(oxygen.shortTermFuelTrimPercent - (16.0f * 100.0f / 128.0f)) < 0.001f);
  float egr = 0;
  assert(openobd2::Decoder::mode01CommandedEgr(a128, 1, egr) && std::fabs(egr - (128.0f * 100.0f / 255.0f)) < 0.001f);
  const uint8_t egrErrorByte[] = {0x90};
  assert(openobd2::Decoder::mode01EgrError(egrErrorByte, 1, egr) && std::fabs(egr - 12.5f) < 0.001f);
  uint8_t baro = 0;
  assert(openobd2::Decoder::mode01BarometricPressure(a128, 1, baro) && baro == 128);
  assert(!openobd2::Decoder::mode01BarometricPressure(a128, 0, baro));
  assert(obd.readCommandedEgr(egr) && std::fabs(egr - (128.0f * 100.0f / 255.0f)) < 0.001f);
  assert(obd.readEgrError(egr) && std::fabs(egr - 12.5f) < 0.001f);
  assert(obd.readCommandedEvaporativePurge(egr) && std::fabs(egr - (64.0f * 100.0f / 255.0f)) < 0.001f);
  assert(obd.readBarometricPressure(baro) && baro == 100);
  assert(obd.readFuelPressure(fuelPressure) && fuelPressure == 150);
  assert(obd.readTimingAdvance(timing) && std::fabs(timing) < 0.001f);
  assert(obd.readFuelTankLevel(tank) && std::fabs(tank - (128.0f * 100.0f / 255.0f)) < 0.001f);
  assert(obd.readAmbientTemperature(ambient) && ambient == 20);
  uint16_t value = 0;
  const uint8_t wordData[] = {0x01, 0x2C};
  assert(openobd2::Decoder::mode01RunTimeSinceEngineStart(wordData, 2, value) && value == 300);
  assert(openobd2::Decoder::mode01DistanceWithMILOn(wordData, 2, value) && value == 300);
  assert(openobd2::Decoder::mode01DistanceSinceCodesCleared(wordData, 2, value) && value == 300);
  assert(!openobd2::Decoder::mode01RunTimeSinceEngineStart(wordData, 1, value));
  assert(openobd2::findPID(1, 0x1F)); assert(openobd2::findPID(1, 0x21)); assert(openobd2::findPID(1, 0x31)); assert(openobd2::findPID(1, 0x32));
  assert(obd.readRunTimeSinceEngineStart(value) && value == 300);
  assert(obd.readDistanceWithMILOn(value) && value == 300);
  assert(obd.readDistanceSinceCodesCleared(value) && value == 300);
  const uint8_t evapZero[] = {0x80, 0x00}; float evapPressure = 99.0f;
  assert(openobd2::Decoder::mode01EvapSystemVaporPressure(evapZero, 2, evapPressure) && std::fabs(evapPressure) < 0.001f);
  const uint8_t evapNegative[] = {0x7F, 0xFF};
  assert(openobd2::Decoder::mode01EvapSystemVaporPressure(evapNegative, 2, evapPressure) && std::fabs(evapPressure + 0.25f) < 0.001f);
  assert(!openobd2::Decoder::mode01EvapSystemVaporPressure(evapZero, 1, evapPressure));
  assert(obd.readEvapSystemVaporPressure(evapPressure) && std::fabs(evapPressure) < 0.001f);
  assert(obd.readAbsoluteLoad(translated) && std::fabs(translated - 100.0f) < 0.001f);
  assert(obd.readCommandedEquivalenceRatio(translated) && std::fabs(translated - 1.0f) < 0.001f);
  assert(obd.readRelativeThrottlePosition(throttlePercent) && std::fabs(throttlePercent - (128.0f * 100.0f / 255.0f)) < 0.001f);
  assert(obd.readCommandedThrottleActuator(throttlePercent) && std::fabs(throttlePercent - 100.0f) < 0.001f);
  assert(obd.readRunTimeWithMILOn(milMinutes) && milMinutes == 300);
  assert(obd.readTimeSinceCodesCleared(milMinutes) && milMinutes == 300);
  // Generic raw reader returns only PID data bytes, not the 0x41/PID response prefix.
  uint8_t rawData[2] = {0, 0}; uint8_t rawLength = 99;
  assert(obd.readMode01Raw(0x43, rawData, sizeof(rawData), rawLength));
  assert(rawLength == 2 && rawData[0] == 0x00 && rawData[1] == 0xFF);
  rawLength = 99;
  assert(!obd.readMode01Raw(0x43, rawData, 1, rawLength) && rawLength == 0);
  rawLength = 99;
  assert(!obd.readMode01Raw(0xFE, rawData, sizeof(rawData), rawLength) && rawLength == 0);
  return 0;
}
