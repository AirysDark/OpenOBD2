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
  if (!response || responseCapacity == 0 || (extraLength && !extra)) {
    return Status::MalformedResponse;
  }

  uint8_t requestBytes[8];
  if (static_cast<uint16_t>(extraLength) + 2U > sizeof(requestBytes)) {
    return Status::BufferTooSmall;
  }

  requestBytes[0] = mode;
  requestBytes[1] = pid;
  for (uint8_t i = 0; i < extraLength; ++i) {
    requestBytes[i + 2] = extra[i];
  }

  if (!transport_.exchange(requestBytes, static_cast<uint8_t>(extraLength + 2),
                           response, responseCapacity, responseLength, timeoutMs)) {
    return Status::TransportError;
  }
  if (responseLength == 0) {
    return Status::MalformedResponse;
  }
  if (response[0] == 0x7F) {
    return Status::NegativeResponse;
  }
  if (response[0] != static_cast<uint8_t>(mode + 0x40U) ||
      responseLength < 2 || response[1] != pid) {
    return Status::MalformedResponse;
  }
  return Status::Ok;
}

bool OpenOBD2::readSupportedPidBitmap(uint8_t basePid, uint8_t bitmap[4],
                                      uint32_t timeoutMs) {
  if (!bitmap || basePid > 0xC0 || (basePid & 0x1FU) != 0) return false;
  uint8_t response[8];
  uint8_t responseLength = 0;
  if (request(0x01, basePid, 0, 0, response, sizeof(response),
              responseLength, timeoutMs) != Status::Ok || responseLength < 6) {
    return false;
  }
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

bool OpenOBD2::readMode01(uint8_t pid, uint8_t* data, uint8_t requiredBytes,
                          uint32_t timeoutMs) {
  if (!data) return false;
  const PIDDescriptor* descriptor = findPID(1, pid);
  if (!descriptor || descriptor->responseBytes != requiredBytes) return false;

  uint8_t response[8];
  uint8_t responseLength = 0;
  if (request(1, pid, 0, 0, response, sizeof(response), responseLength,
              timeoutMs) != Status::Ok ||
      responseLength < static_cast<uint8_t>(requiredBytes + 2)) {
    return false;
  }
  for (uint8_t i = 0; i < requiredBytes; ++i) data[i] = response[i + 2];
  return true;
}

bool OpenOBD2::readRPM(uint16_t& out, uint32_t timeoutMs) {
  uint8_t data[2];
  return readMode01(0x0C, data, 2, timeoutMs) &&
         Decoder::mode01RPM(data, 2, out);
}
bool OpenOBD2::readVehicleSpeed(uint8_t& out, uint32_t timeoutMs) {
  uint8_t data[1];
  return readMode01(0x0D, data, 1, timeoutMs) &&
         Decoder::mode01VehicleSpeed(data, 1, out);
}
bool OpenOBD2::readCoolantTemperature(int16_t& out, uint32_t timeoutMs) {
  uint8_t data[1];
  return readMode01(0x05, data, 1, timeoutMs) &&
         Decoder::mode01CoolantTemperature(data, 1, out);
}
bool OpenOBD2::readEngineLoad(float& out, uint32_t timeoutMs) {
  uint8_t data[1];
  return readMode01(0x04, data, 1, timeoutMs) &&
         Decoder::mode01EngineLoad(data, 1, out);
}
bool OpenOBD2::readFuelPressure(uint16_t& out, uint32_t timeoutMs) {\n  uint8_t data[1];\n  return readMode01(0x0A, data, 1, timeoutMs) && Decoder::mode01FuelPressure(data, 1, out);\n}\nbool OpenOBD2::readIntakePressure(uint8_t& out, uint32_t timeoutMs) {
  uint8_t data[1];
  return readMode01(0x0B, data, 1, timeoutMs) &&
         Decoder::mode01IntakePressure(data, 1, out);
}
bool OpenOBD2::readTimingAdvance(float& out, uint32_t timeoutMs) {\n  uint8_t data[1];\n  return readMode01(0x0E, data, 1, timeoutMs) && Decoder::mode01TimingAdvance(data, 1, out);\n}\nbool OpenOBD2::readIntakeTemperature(int16_t& out, uint32_t timeoutMs) {
  uint8_t data[1];
  return readMode01(0x0F, data, 1, timeoutMs) &&
         Decoder::mode01IntakeTemperature(data, 1, out);
}
bool OpenOBD2::readMassAirFlow(float& out, uint32_t timeoutMs) {
  uint8_t data[2];
  return readMode01(0x10, data, 2, timeoutMs) &&
         Decoder::mode01MassAirFlow(data, 2, out);
}
bool OpenOBD2::readThrottlePosition(float& out, uint32_t timeoutMs) {
  uint8_t data[1];
  return readMode01(0x11, data, 1, timeoutMs) &&
         Decoder::mode01ThrottlePosition(data, 1, out);
}
bool OpenOBD2::readFuelTankLevel(float& out, uint32_t timeoutMs) {\n  uint8_t data[1];\n  return readMode01(0x2F, data, 1, timeoutMs) && Decoder::mode01FuelTankLevel(data, 1, out);\n}\nbool OpenOBD2::readAmbientTemperature(int16_t& out, uint32_t timeoutMs) {\n  uint8_t data[1];\n  return readMode01(0x46, data, 1, timeoutMs) && Decoder::mode01AmbientTemperature(data, 1, out);\n}\nbool OpenOBD2::readControlModuleVoltage(float& out, uint32_t timeoutMs) {
  uint8_t data[2];
  return readMode01(0x42, data, 2, timeoutMs) &&
         Decoder::mode01ControlModuleVoltage(data, 2, out);
}

} // namespace openobd2
