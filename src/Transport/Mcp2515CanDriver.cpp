#include "Mcp2515CanDriver.h"
namespace openobd2 {
namespace {
const uint8_t kCanInte = 0x2B;
const uint8_t kRxB0Ctrl = 0x60;
const uint8_t kRxB1Ctrl = 0x70;
const uint8_t kTxB0Ctrl = 0x30;
const uint8_t kTxReq = 0x08;
const uint8_t kTxFailureMask = 0x70;
const uint8_t kRx0If = 0x01;
const uint8_t kRx1If = 0x02;
const uint32_t kTxTimeoutMs = 50;
const uint8_t kMaxCanLength = 8;
}
Mcp2515CanDriver::Mcp2515CanDriver(uint8_t chipSelectPin, uint32_t oscillatorHz,
                                   uint16_t bitrateKbps)
    : spi_(chipSelectPin), oscillatorHz_(oscillatorHz),
      bitrateKbps_(bitrateKbps), started_(false) {}
bool Mcp2515CanDriver::validTiming() const {
  if (oscillatorHz_ != 8000000UL && oscillatorHz_ != 16000000UL) return false;
  return bitrateKbps_ == 125 || bitrateKbps_ == 250 ||
         bitrateKbps_ == 500 || bitrateKbps_ == 1000;
}
bool Mcp2515CanDriver::begin() {
  started_ = false;
  if (!validTiming()) return false;
  spi_.begin();
  spi_.reset();
  ::delay(10);
  if (!spi_.waitForMode(Mcp2515Spi::MODE_CONFIGURATION, 100)) return false;
  if (!spi_.configureBitTiming(oscillatorHz_, bitrateKbps_)) return false;
  // RXM=11 accepts all frames; ISO-TP filters OBD response identifiers.
  spi_.writeRegister(kRxB0Ctrl, 0x60);
  spi_.writeRegister(kRxB1Ctrl, 0x60);
  spi_.writeRegister(kCanInte, 0x00); // Polling mode; no INT pin required.
  if (!spi_.requestMode(Mcp2515Spi::MODE_NORMAL) ||
      !spi_.waitForMode(Mcp2515Spi::MODE_NORMAL, 100)) return false;
  started_ = true;
  return true;
}
bool Mcp2515CanDriver::send(const CanFrame& frame) {
  if (!started_ || frame.remote || frame.length > kMaxCanLength ||
      !isValidClassicCanFrame(frame) || frame.extended) return false;
  if ((spi_.readRegister(kTxB0Ctrl) & kTxReq) != 0) return false;
  if (!spi_.loadTransmitBuffer(0, static_cast<uint16_t>(frame.id),
                               frame.data, frame.length) ||
      !spi_.requestTransmit(0x01)) return false;
  const uint32_t startedAt = ::millis();
  while (static_cast<uint32_t>(::millis() - startedAt) < kTxTimeoutMs) {
    const uint8_t control = spi_.readRegister(kTxB0Ctrl);
    if ((control & kTxReq) == 0) return (control & kTxFailureMask) == 0;
    ::delay(1);
  }
  return false;
}
bool Mcp2515CanDriver::receive(CanFrame& frame, uint32_t timeoutMs) {
  if (!started_) return false;
  const uint32_t startedAt = ::millis();
  do {
    const uint8_t status = spi_.readStatus();
    uint8_t bufferIndex = 0xFF;
    if ((status & kRx0If) != 0) bufferIndex = 0;
    else if ((status & kRx1If) != 0) bufferIndex = 1;
    if (bufferIndex != 0xFF) {
      uint32_t id = 0;
      bool extended = false, remote = false;
      uint8_t payload[kMaxCanLength] = {}, length = 0;
      if (!spi_.readReceiveBuffer(bufferIndex, id, extended, remote,
                                  payload, length)) return false;
      frame = CanFrame();
      frame.id = id;
      frame.extended = extended;
      frame.remote = remote;
      frame.length = length;
      for (uint8_t i = 0; i < length; ++i) frame.data[i] = payload[i];
      return isValidClassicCanFrame(frame);
    }
    if (timeoutMs == 0) break;
    ::delay(1);
  } while (static_cast<uint32_t>(::millis() - startedAt) < timeoutMs);
  return false;
}
uint32_t Mcp2515CanDriver::millis() const { return ::millis(); }
void Mcp2515CanDriver::delayMs(uint8_t durationMs) { ::delay(durationMs); }
void Mcp2515CanDriver::delayUs(uint16_t durationUs) { ::delayMicroseconds(durationUs); }
}  // namespace openobd2
