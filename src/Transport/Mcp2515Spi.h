#ifndef OPENOBD2_MCP2515SPI_H
#define OPENOBD2_MCP2515SPI_H

#include <Arduino.h>
#include <SPI.h>

namespace openobd2 {

// Minimal MCP2515 SPI command/register access. This is a hardware primitive,
// not a complete CAN driver: mode setup, bit timing, RX/TX buffers, and error
// handling belong to the register-level driver built on top of this class.
class Mcp2515Spi {
public:
  explicit Mcp2515Spi(uint8_t chipSelectPin);

  void begin();
  void reset();
  uint8_t readRegister(uint8_t address);
  void writeRegister(uint8_t address, uint8_t value);
  // Burst access uses MCP2515 sequential register addressing. Returns false
  // for a null buffer or zero length; valid transfers keep CS low throughout.
  bool readRegisters(uint8_t startAddress, uint8_t* buffer, uint8_t length);
  bool writeRegisters(uint8_t startAddress, const uint8_t* values, uint8_t length);
  void bitModify(uint8_t address, uint8_t mask, uint8_t value);
  uint8_t readStatus();

private:
  uint8_t chipSelectPin_;
  void select();
  void deselect();
};

}  // namespace openobd2

#endif
