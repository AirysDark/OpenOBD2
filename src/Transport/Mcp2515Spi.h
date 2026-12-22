#ifndef OPENOBD2_MCP2515SPI_H
#define OPENOBD2_MCP2515SPI_H

#include <Arduino.h>
#include <SPI.h>

namespace openobd2 {

// Minimal MCP2515 SPI command/register access. This is a hardware primitive,
// not a complete CAN driver: bit timing, RX/TX buffers, and error handling
// belong to the register-level driver built on top of this class.
class Mcp2515Spi {
public:
  enum OperatingMode : uint8_t {
    MODE_NORMAL = 0,
    MODE_SLEEP = 1,
    MODE_LOOPBACK = 2,
    MODE_LISTEN_ONLY = 3,
    MODE_CONFIGURATION = 4
  };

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

  // Requests a documented MCP2515 operating mode by updating CANCTRL.REQOP.
  // This reports whether the request value was accepted, not whether the
  // controller has completed the transition; verify CANSTAT.OPMOD separately.
  bool requestMode(uint8_t mode);
  // Returns CANSTAT.OPMOD (0..4) after reading the controller status register.
  // This is a snapshot, not a wait or guarantee that a prior request completed.
  uint8_t readOperatingMode();
  // Waits until CANSTAT reports the requested mode, or timeout expires.
  // Uses wrap-safe millis() elapsed-time arithmetic; timeout is in milliseconds.
  bool waitForMode(uint8_t mode, uint32_t timeoutMs);
  // Applies a supported timing preset only in configuration mode and verifies
  // CNF1-CNF3 readback. oscillatorHz must match the fitted MCP2515 crystal.
  bool configureBitTiming(uint32_t oscillatorHz, uint16_t bitrateKbps);
  // Loads a standard 11-bit CAN frame into TX buffer 0, 1, or 2. Does not
  // request transmission; call requestTransmit() after loading the buffer.
  bool loadTransmitBuffer(uint8_t bufferIndex, uint16_t canId,
                          const uint8_t* data, uint8_t length);
  // Starts transmission for selected TX buffers; mask bits 0..2 map to TXB0..2.
  bool requestTransmit(uint8_t bufferMask);
  // Reads RXB0 or RXB1. Returns false for invalid arguments or malformed DLC.
  bool readReceiveBuffer(uint8_t bufferIndex, uint32_t& canId, bool& extended,
                         bool& remote, uint8_t* data, uint8_t& length);
  // Clears RX0IF or RX1IF in CANINTF.
  bool clearReceiveInterrupt(uint8_t bufferIndex);

private:
  uint8_t chipSelectPin_;
  void select();
  void deselect();
};

}  // namespace openobd2

#endif
