#include "Mcp2515Spi.h"

namespace openobd2 {
namespace {
const uint8_t kResetCommand = 0xC0;
const uint8_t kReadCommand = 0x03;
const uint8_t kWriteCommand = 0x02;
const uint8_t kBitModifyCommand = 0x05;
const uint8_t kReadStatusCommand = 0xA0;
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

void Mcp2515Spi::bitModify(uint8_t address, uint8_t mask, uint8_t value) {
  select();
  SPI.transfer(kBitModifyCommand);
  SPI.transfer(address);
  SPI.transfer(mask);
  SPI.transfer(value);
  deselect();
}

uint8_t Mcp2515Spi::readStatus() {
  select();
  SPI.transfer(kReadStatusCommand);
  const uint8_t status = SPI.transfer(0x00);
  deselect();
  return status;
}

}  // namespace openobd2
