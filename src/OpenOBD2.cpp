#include "OpenOBD2.h"
#include "Translation/Decoder.h"
#include "PIDs/PIDDatabase.h"

namespace openobd2 {

OpenOBD2::OpenOBD2(IDiagnosticTransport& transport) : transport_(transport) {}

Status OpenOBD2::request(uint8_t mode, uint8_t pid, const uint8_t* extra,
                         uint8_t extraLength, uint8_t* response,
                         uint8_t responseCapacity, uint8_t& responseLength,
                         uint32_t timeoutMs) {
  responseLength = 0;
  if (!response || responseCapacity == 0 || (extraLength && !extra)) return Status::MalformedResponse;
  uint8_t requestBytes[8];
  if (static_cast<uint16_t>(extraLength) + 2U > sizeof(requestBytes)) return Status::BufferTooSmall;
  requestBytes[0] = mode; requestBytes[1] = pid;
  for (uint8_t i = 0; i < extraLength; ++i) requestBytes[i + 2] = extra[i];
  if (!transport_.exchange(requestBytes, static_cast<uint8_t>(extraLength + 2), response, responseCapacity, responseLength, timeoutMs)) return Status::TransportError;
  if (responseLength == 0) return Status::MalformedResponse;
  if (response[0] == 0x7F) return Status::NegativeResponse;
  if (response[0] != static_cast<uint8_t>(mode + 0x40U) || responseLength < 2 || response[1] != pid) return Status::MalformedResponse;
  return Status::Ok;
}

bool OpenOBD2::readSupportedPidBitmap(uint8_t basePid, uint8_t bitmap[4], uint32_t timeoutMs) {
  if (!bitmap) return false;
  // Never leave stale support bits behind when validation or transport fails.
  for (uint8_t i = 0; i < 4; ++i) bitmap[i] = 0;
  if (basePid > 0xC0 || (basePid & 0x1FU) != 0) return false;
  uint8_t response[8]; uint8_t responseLength = 0;
  if (request(0x01, basePid, 0, 0, response, sizeof(response), responseLength, timeoutMs) != Status::Ok || responseLength < 6) return false;
  for (uint8_t i = 0; i < 4; ++i) bitmap[i] = response[i + 2];
  return true;
}
bool OpenOBD2::isPidSupported(uint8_t pid, bool& supported, uint32_t timeoutMs) {
  supported = false;
  if (pid == 0 || pid > 0xE0) return false;
  const uint8_t basePid = static_cast<uint8_t>(((pid - 1U) / 0x20U) * 0x20U);
  uint8_t bitmap[4];
  if (!readSupportedPidBitmap(basePid, bitmap, timeoutMs)) return false;
  const uint8_t offset = static_cast<uint8_t>(pid - basePid - 1U);
  supported = (bitmap[offset / 8U] & static_cast<uint8_t>(0x80U >> (offset % 8U))) != 0;
  return true;
}
bool OpenOBD2::isRegisteredPidSupported(uint8_t pid, bool& supported, uint32_t timeoutMs) {
  supported = false;
  if (!findPID(1, pid)) return false;
  return isPidSupported(pid, supported, timeoutMs);
}
bool OpenOBD2::readMode01Raw(uint8_t pid, uint8_t* data, uint8_t capacity, uint8_t& dataLength, uint32_t timeoutMs) {
  dataLength = 0;
  if (!data || capacity == 0) return false;
  const PIDDescriptor* descriptor = findPID(1, pid);
  if (!descriptor || descriptor->responseBytes == 0 || descriptor->responseBytes > 6 || capacity < descriptor->responseBytes) return false;
  uint8_t response[8]; uint8_t responseLength = 0;
  if (request(1, pid, 0, 0, response, sizeof(response), responseLength, timeoutMs) != Status::Ok ||
      responseLength < static_cast<uint8_t>(descriptor->responseBytes + 2)) return false;
  for (uint8_t i = 0; i < descriptor->responseBytes; ++i) data[i] = response[i + 2];
  dataLength = descriptor->responseBytes;
  return true;
}
bool OpenOBD2::readMode01(uint8_t pid, uint8_t* data, uint8_t requiredBytes, uint32_t timeoutMs) {
  uint8_t dataLength = 0;
  const PIDDescriptor* descriptor = findPID(1, pid);
  return descriptor && descriptor->responseBytes == requiredBytes &&
         readMode01Raw(pid, data, requiredBytes, dataLength, timeoutMs) && dataLength == requiredBytes;
}
bool OpenOBD2::readShortTermFuelTrimBank1(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x06,d,1,timeoutMs)&&Decoder::mode01ShortTermFuelTrimBank1(d,1,out); }
bool OpenOBD2::readLongTermFuelTrimBank1(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x07,d,1,timeoutMs)&&Decoder::mode01LongTermFuelTrimBank1(d,1,out); }
bool OpenOBD2::readShortTermFuelTrimBank2(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x08,d,1,timeoutMs)&&Decoder::mode01ShortTermFuelTrimBank2(d,1,out); }
bool OpenOBD2::readLongTermFuelTrimBank2(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x09,d,1,timeoutMs)&&Decoder::mode01LongTermFuelTrimBank2(d,1,out); }
bool OpenOBD2::readFuelSystemStatus(FuelSystemStatus& bank1, FuelSystemStatus& bank2, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x03,d,2,timeoutMs)&&Decoder::mode01FuelSystemStatus(d,2,bank1,bank2); }
bool OpenOBD2::readOxygenSensor1(OxygenSensorReading& reading, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x14,d,2,timeoutMs)&&Decoder::mode01OxygenSensor(d,2,reading); }
bool OpenOBD2::readOxygenSensor2(OxygenSensorReading& reading, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x15,d,2,timeoutMs)&&Decoder::mode01OxygenSensor(d,2,reading); }
bool OpenOBD2::readOxygenSensor3(OxygenSensorReading& reading, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x16,d,2,timeoutMs)&&Decoder::mode01OxygenSensor(d,2,reading); }
bool OpenOBD2::readOxygenSensor4(OxygenSensorReading& reading, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x17,d,2,timeoutMs)&&Decoder::mode01OxygenSensor(d,2,reading); }
bool OpenOBD2::readOxygenSensor5(OxygenSensorReading& reading, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x18,d,2,timeoutMs)&&Decoder::mode01OxygenSensor(d,2,reading); }
bool OpenOBD2::readOxygenSensor6(OxygenSensorReading& reading, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x19,d,2,timeoutMs)&&Decoder::mode01OxygenSensor(d,2,reading); }
bool OpenOBD2::readOxygenSensor7(OxygenSensorReading& reading, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x1A,d,2,timeoutMs)&&Decoder::mode01OxygenSensor(d,2,reading); }
bool OpenOBD2::readOxygenSensor8(OxygenSensorReading& reading, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x1B,d,2,timeoutMs)&&Decoder::mode01OxygenSensor(d,2,reading); }
bool OpenOBD2::readRPM(uint16_t& out, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x0C,d,2,timeoutMs)&&Decoder::mode01RPM(d,2,out); }
bool OpenOBD2::readVehicleSpeed(uint8_t& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x0D,d,1,timeoutMs)&&Decoder::mode01VehicleSpeed(d,1,out); }
bool OpenOBD2::readCoolantTemperature(int16_t& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x05,d,1,timeoutMs)&&Decoder::mode01CoolantTemperature(d,1,out); }
bool OpenOBD2::readEngineLoad(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x04,d,1,timeoutMs)&&Decoder::mode01EngineLoad(d,1,out); }
bool OpenOBD2::readFuelPressure(uint16_t& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x0A,d,1,timeoutMs)&&Decoder::mode01FuelPressure(d,1,out); }
bool OpenOBD2::readIntakePressure(uint8_t& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x0B,d,1,timeoutMs)&&Decoder::mode01IntakePressure(d,1,out); }
bool OpenOBD2::readTimingAdvance(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x0E,d,1,timeoutMs)&&Decoder::mode01TimingAdvance(d,1,out); }
bool OpenOBD2::readIntakeTemperature(int16_t& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x0F,d,1,timeoutMs)&&Decoder::mode01IntakeTemperature(d,1,out); }
bool OpenOBD2::readMassAirFlow(float& out, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x10,d,2,timeoutMs)&&Decoder::mode01MassAirFlow(d,2,out); }
bool OpenOBD2::readThrottlePosition(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x11,d,1,timeoutMs)&&Decoder::mode01ThrottlePosition(d,1,out); }
bool OpenOBD2::readFuelTankLevel(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x2F,d,1,timeoutMs)&&Decoder::mode01FuelTankLevel(d,1,out); }
bool OpenOBD2::readControlModuleVoltage(float& out, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x42,d,2,timeoutMs)&&Decoder::mode01ControlModuleVoltage(d,2,out); }
bool OpenOBD2::readAmbientTemperature(int16_t& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x46,d,1,timeoutMs)&&Decoder::mode01AmbientTemperature(d,1,out); }
bool OpenOBD2::readCommandedEgr(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x2C,d,1,timeoutMs)&&Decoder::mode01CommandedEgr(d,1,out); }
bool OpenOBD2::readEgrError(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x2D,d,1,timeoutMs)&&Decoder::mode01EgrError(d,1,out); }
bool OpenOBD2::readCommandedEvaporativePurge(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x2E,d,1,timeoutMs)&&Decoder::mode01CommandedEvaporativePurge(d,1,out); }
bool OpenOBD2::readBarometricPressure(uint8_t& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x33,d,1,timeoutMs)&&Decoder::mode01BarometricPressure(d,1,out); }
bool OpenOBD2::readRunTimeSinceEngineStart(uint16_t& out, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x1F,d,2,timeoutMs)&&Decoder::mode01RunTimeSinceEngineStart(d,2,out); }
bool OpenOBD2::readDistanceWithMILOn(uint16_t& out, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x21,d,2,timeoutMs)&&Decoder::mode01DistanceWithMILOn(d,2,out); }
bool OpenOBD2::readDistanceSinceCodesCleared(uint16_t& out, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x31,d,2,timeoutMs)&&Decoder::mode01DistanceSinceCodesCleared(d,2,out); }
bool OpenOBD2::readEvapSystemVaporPressure(float& out, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x32,d,2,timeoutMs)&&Decoder::mode01EvapSystemVaporPressure(d,2,out); }
bool OpenOBD2::readAbsoluteLoad(float& out, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x43,d,2,timeoutMs)&&Decoder::mode01AbsoluteLoad(d,2,out); }
bool OpenOBD2::readCommandedEquivalenceRatio(float& out, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x44,d,2,timeoutMs)&&Decoder::mode01CommandedEquivalenceRatio(d,2,out); }
bool OpenOBD2::readRelativeThrottlePosition(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x45,d,1,timeoutMs)&&Decoder::mode01RelativeThrottlePosition(d,1,out); }
bool OpenOBD2::readCommandedThrottleActuator(float& out, uint32_t timeoutMs) { uint8_t d[1]; return readMode01(0x4C,d,1,timeoutMs)&&Decoder::mode01CommandedThrottleActuator(d,1,out); }
bool OpenOBD2::readRunTimeWithMILOn(uint16_t& out, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x4D,d,2,timeoutMs)&&Decoder::mode01RunTimeWithMILOn(d,2,out); }
bool OpenOBD2::readTimeSinceCodesCleared(uint16_t& out, uint32_t timeoutMs) { uint8_t d[2]; return readMode01(0x4E,d,2,timeoutMs)&&Decoder::mode01TimeSinceCodesCleared(d,2,out); }

} // namespace openobd2
