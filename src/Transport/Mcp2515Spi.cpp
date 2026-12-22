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

uint8_t Mcp2515Spi::readStatus() {
  select();
  SPI.transfer(kReadStatusCommand);
  const uint8_t status = SPI.transfer(0x00);
  deselect();
  return status;
}

}  // namespace openobd2
