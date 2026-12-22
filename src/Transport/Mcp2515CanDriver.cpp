#include "Mcp2515CanDriver.h"

namespace openobd2 {

Mcp2515CanDriver::Mcp2515CanDriver(uint8_t chipSelectPin,
                                   uint32_t oscillatorHz,
                                   uint16_t bitrateKbps)
    : can_(chipSelectPin),
      oscillatorHz_(oscillatorHz),
      bitrateKbps_(bitrateKbps),
      started_(false) {}

uint8_t Mcp2515CanDriver::clockSetting() const {
  if (oscillatorHz_ == 8000000UL) return MCP_8MHZ;
  if (oscillatorHz_ == 16000000UL) return MCP_16MHZ;
  return 0xFF;
}

uint8_t Mcp2515CanDriver::bitrateSetting() const {
  switch (bitrateKbps_) {
    case 125: return CAN_125KBPS;
    case 250: return CAN_250KBPS;
    case 500: return CAN_500KBPS;
    case 1000: return CAN_1000KBPS;
    default: return 0xFF;
  }
}

bool Mcp2515CanDriver::begin() {
  // Fail closed: a failed retry must not leave the driver marked active.
  started_ = false;
  const uint8_t clock = clockSetting();
  const uint8_t bitrate = bitrateSetting();
  if (clock == 0xFF || bitrate == 0xFF) return false;
  if (can_.begin(MCP_ANY, bitrate, clock) != CAN_OK) return false;
  if (can_.setMode(MCP_NORMAL) != CAN_OK) return false;
  started_ = true;
  return true;
}

bool Mcp2515CanDriver::send(const CanFrame& frame) {
  if (!started_ || frame.length > 8 || frame.remote) return false;
  if (!frame.extended && frame.id > 0x7FFUL) return false;
  if (frame.extended && frame.id > 0x1FFFFFFFUL) return false;

  uint8_t payload[8] = {};
  for (uint8_t i = 0; i < frame.length; ++i) payload[i] = frame.data[i];
  return can_.sendMsgBuf(frame.id, frame.extended ? 1 : 0,
                         frame.length, payload) == CAN_OK;
}

bool Mcp2515CanDriver::receive(CanFrame& frame, uint32_t timeoutMs) {
  if (!started_) return false;
  const uint32_t startedAt = ::millis();
  while ((uint32_t)(::millis() - startedAt) < timeoutMs) {
    if (can_.checkReceive() == CAN_MSGAVAIL) {
      unsigned long encodedId = 0;
      uint8_t length = 0;
      uint8_t payload[8] = {};
      if (can_.readMsgBuf(&encodedId, &length, payload) != CAN_OK ||
          length > 8) continue;
      frame = CanFrame();
      frame.extended = (encodedId & 0x80000000UL) != 0;
      frame.remote = (encodedId & 0x40000000UL) != 0;
      frame.id = encodedId & 0x1FFFFFFFUL;
      frame.length = length;
      for (uint8_t i = 0; i < length; ++i) frame.data[i] = payload[i];
      return true;
    }
    ::delay(1);
  }
  return false;
}

uint32_t Mcp2515CanDriver::millis() const { return ::millis(); }

void Mcp2515CanDriver::delayMs(uint8_t durationMs) {
  ::delay(durationMs);
}

void Mcp2515CanDriver::delayUs(uint16_t durationUs) {
  ::delayMicroseconds(durationUs);
}

}  // namespace openobd2
