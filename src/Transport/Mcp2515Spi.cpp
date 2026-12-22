#include "Mcp2515Spi.h"

namespace openobd2 {
namespace {
const uint8_t kResetCommand = 0xC0;
const uint8_t kReadCommand = 0x03;
const uint8_t kWriteCommand = 0x02;
const uint8_t kBitModifyCommand = 0x05;
const uint8_t kReadStatusCommand = 0xA0;
const uint8_t kCanCtrlRegister = 0x0F;
const uint8_t kCanCtrlReqOpMask = 0xE0;
const uint8_t kCanCtrlReqOpShift = 5;
const uint8_t kCanStatRegister = 0x0E;
const uint8_t kCanStatOpModMask = 0xE0;
const uint8_t kCanStatOpModShift = 5;
const uint8_t kMaxOperatingMode = 4;
const uint8_t kCnf3Register = 0x28;
const uint8_t kLoadTxBuffer0 = 0x31;
const uint8_t kRtsCommand = 0x80;
const uint8_t kReadRxBuffer0Command = 0x90;
const uint8_t kReadRxBuffer1Command = 0x94;
const uint8_t kCanIntfRegister = 0x2C;
const uint8_t kCanIntfRx0If = 0x01;
const uint8_t kCanIntfRx1If = 0x02;
const uint8_t kMaxClassicCanDataLength = 8;

struct BitTimingPreset {
  uint32_t oscillatorHz;
  uint16_t bitrateKbps;
  uint8_t cnf1;
  uint8_t cnf2;
  uint8_t cnf3;
};

// Common MCP2515 presets with a nominal 75% sample point.
const BitTimingPreset kBitTimingPresets[] = {
    {8000000UL, 125, 0x81, 0xE5, 0x83},
    {8000000UL, 250, 0x80, 0xE5, 0x83},
    {8000000UL, 500, 0x00, 0xD1, 0x81},
    {8000000UL, 1000, 0x00, 0xC0, 0x80},
    {16000000UL, 125, 0x43, 0xE5, 0x83},
    {16000000UL, 250, 0x41, 0xE5, 0x83},
    {16000000UL, 500, 0x40, 0xE5, 0x83},
    {16000000UL, 1000, 0x00, 0xCA, 0x81}
};
}

Mcp2515Spi::Mcp2515Spi(uint8_t chipSelectPin)
    : chipSelectPin_(chipSelectPin) {}

void Mcp2515Spi::begin() {
  pinMode(chipSelectPin_, OUTPUT);
  digitalWrite(chipSelectPin_, HIGH);
  SPI.begin();
}

void Mcp2515Spi::select() { digitalWrite(chipSelectPin_, LOW); }
void Mcp2515Spi::deselect() { digitalWrite(chipSelectPin_, HIGH); }

void Mcp2515Spi::reset() {
  select();
  SPI.transfer(kResetCommand);
  deselect();
}

uint8_t Mcp2515Spi::readRegister(uint8_t address) {
  select();
  SPI.transfer(kReadCommand);
  SPI.transfer(address);
  const uint8_t value = SPI.transfer(0x00);
  deselect();
  return value;
}

void Mcp2515Spi::writeRegister(uint8_t address, uint8_t value) {
  select();
  SPI.transfer(kWriteCommand);
  SPI.transfer(address);
  SPI.transfer(value);
  deselect();
}

bool Mcp2515Spi::readRegisters(uint8_t startAddress, uint8_t* buffer, uint8_t length) {
  if (buffer == 0 || length == 0) return false;
  select();
  SPI.transfer(kReadCommand);
  SPI.transfer(startAddress);
  for (uint8_t i = 0; i < length; ++i) buffer[i] = SPI.transfer(0x00);
  deselect();
  return true;
}

bool Mcp2515Spi::writeRegisters(uint8_t startAddress, const uint8_t* values, uint8_t length) {
  if (values == 0 || length == 0) return false;
  select();
  SPI.transfer(kWriteCommand);
  SPI.transfer(startAddress);
  for (uint8_t i = 0; i < length; ++i) SPI.transfer(values[i]);
  deselect();
  return true;
}

void Mcp2515Spi::bitModify(uint8_t address, uint8_t mask, uint8_t value) {
  select();
  SPI.transfer(kBitModifyCommand);
  SPI.transfer(address);
  SPI.transfer(mask);
  SPI.transfer(value);
  deselect();
}

bool Mcp2515Spi::requestMode(uint8_t mode) {
  if (mode > kMaxOperatingMode) return false;
  bitModify(kCanCtrlRegister, kCanCtrlReqOpMask,
            static_cast<uint8_t>(mode << kCanCtrlReqOpShift));
  return true;
}

uint8_t Mcp2515Spi::readOperatingMode() {
  return static_cast<uint8_t>((readRegister(kCanStatRegister) & kCanStatOpModMask) >>
                              kCanStatOpModShift);
}

bool Mcp2515Spi::waitForMode(uint8_t mode, uint32_t timeoutMs) {
  if (mode > kMaxOperatingMode) return false;
  const uint32_t startMs = millis();
  while (readOperatingMode() != mode) {
    if (static_cast<uint32_t>(millis() - startMs) >= timeoutMs) return false;
    delay(1);
  }
  return true;
}

bool Mcp2515Spi::configureBitTiming(uint32_t oscillatorHz, uint16_t bitrateKbps) {
  if (readOperatingMode() != MODE_CONFIGURATION) return false;
  const BitTimingPreset* preset = 0;
  for (uint8_t i = 0; i < sizeof(kBitTimingPresets) / sizeof(kBitTimingPresets[0]); ++i) {
    if (kBitTimingPresets[i].oscillatorHz == oscillatorHz &&
        kBitTimingPresets[i].bitrateKbps == bitrateKbps) {
      preset = &kBitTimingPresets[i];
      break;
    }
  }
  if (preset == 0) return false;
  const uint8_t values[] = {preset->cnf3, preset->cnf2, preset->cnf1};
  if (!writeRegisters(kCnf3Register, values, sizeof(values))) return false;
  uint8_t actual[3] = {};
  if (!readRegisters(kCnf3Register, actual, sizeof(actual))) return false;
  return actual[0] == values[0] && actual[1] == values[1] && actual[2] == values[2];
}

bool Mcp2515Spi::loadTransmitBuffer(uint8_t bufferIndex, uint16_t canId,
                                         const uint8_t* data, uint8_t length) {
  if (bufferIndex > 2 || canId > 0x07FF || length > kMaxClassicCanDataLength ||
      (length > 0 && data == 0)) return false;
  const uint8_t startAddress = static_cast<uint8_t>(kLoadTxBuffer0 + bufferIndex * 0x10);
  uint8_t frame[5 + kMaxClassicCanDataLength] = {};
  frame[0] = static_cast<uint8_t>(canId >> 3);              // SIDH
  frame[1] = static_cast<uint8_t>((canId & 0x07) << 5);    // SIDL, standard ID
  frame[2] = 0;                                           // EID8
  frame[3] = 0;                                           // EID0
  frame[4] = length;                                      // DLC, no RTR
  for (uint8_t i = 0; i < length; ++i) frame[5 + i] = data[i];
  return writeRegisters(startAddress, frame,
                        static_cast<uint8_t>(5 + length));
}

bool Mcp2515Spi::requestTransmit(uint8_t bufferMask) {
  if (bufferMask == 0 || (bufferMask & 0xF8) != 0) return false;
  select();
  SPI.transfer(static_cast<uint8_t>(kRtsCommand | bufferMask));
  deselect();
  return true;
}

uint8_t Mcp2515Spi::readStatus() {
  select();
  SPI.transfer(kReadStatusCommand);
  const uint8_t status = SPI.transfer(0x00);
  deselect();
  return status;
}

bool Mcp2515Spi::clearReceiveInterrupt(uint8_t bufferIndex) {
  if (bufferIndex > 1) return false;
  bitModify(kCanIntfRegister,
            bufferIndex == 0 ? kCanIntfRx0If : kCanIntfRx1If, 0);
  return true;
}

bool Mcp2515Spi::readReceiveBuffer(uint8_t bufferIndex, uint32_t& canId,
                                  bool& extended, bool& remote,
                                  uint8_t* data, uint8_t& length) {
  if (bufferIndex > 1 || data == 0) return false;
  uint8_t registers[13] = {};
  select();
  SPI.transfer(bufferIndex == 0 ? kReadRxBuffer0Command : kReadRxBuffer1Command);
  for (uint8_t i = 0; i < sizeof(registers); ++i)
    registers[i] = SPI.transfer(0x00);
  deselect();

  const uint8_t dlc = static_cast<uint8_t>(registers[4] & 0x0F);
  // Release the controller's receive slot even when its DLC is malformed;
  // otherwise the same invalid frame can remain pending and stall polling.
  if (dlc > kMaxClassicCanDataLength) {
    clearReceiveInterrupt(bufferIndex);
    return false;
  }
  const uint8_t sidl = registers[1];
  extended = (sidl & 0x08) != 0;
  remote = (registers[4] & 0x40) != 0;
  if (extended) {
    canId = (static_cast<uint32_t>(registers[0]) << 21) |
            (static_cast<uint32_t>(sidl & 0xE0) << 13) |
            (static_cast<uint32_t>(sidl & 0x03) << 16) |
            (static_cast<uint32_t>(registers[2]) << 8) |
            static_cast<uint32_t>(registers[3]);
  } else {
    canId = (static_cast<uint32_t>(registers[0]) << 3) |
            static_cast<uint32_t>(sidl >> 5);
  }
  length = dlc;
  for (uint8_t i = 0; i < dlc; ++i) data[i] = registers[5 + i];
  clearReceiveInterrupt(bufferIndex);
  return true;
}

}  // namespace openobd2
