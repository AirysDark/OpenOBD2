#ifndef OPENOBD2_MCP2515CANDRIVER_H
#define OPENOBD2_MCP2515CANDRIVER_H

#include <Arduino.h>
#include <mcp_can.h>
#include "IsoTpTransport.h"

namespace openobd2 {

// Adapter for Cory J. Fowler's MCP_CAN_lib and a classic MCP2515 CAN controller.
// Intended for boards without native CAN, including Mega 2560-compatible boards.
// The module must also include a suitable CAN transceiver.
class Mcp2515CanDriver : public ICanDriver {
public:
  // oscillatorHz must match the crystal fitted to the MCP2515 module (usually
  // 8 MHz or 16 MHz). bitrateKbps is the CAN bus rate (normally 500 for OBD-II).
  Mcp2515CanDriver(uint8_t chipSelectPin, uint32_t oscillatorHz = 16000000UL,
                   uint16_t bitrateKbps = 500);

  bool begin() override;
  bool send(const CanFrame& frame) override;
  bool receive(CanFrame& frame, uint32_t timeoutMs) override;
  uint32_t millis() const override;
  void delayMs(uint8_t durationMs) override;

private:
  MCP_CAN can_;
  uint32_t oscillatorHz_;
  uint16_t bitrateKbps_;
  bool started_;

  uint8_t clockSetting() const;
  uint8_t bitrateSetting() const;
};

}  // namespace openobd2

#endif
