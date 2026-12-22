#ifndef OPENOBD2_MCP2515CANDRIVER_H
#define OPENOBD2_MCP2515CANDRIVER_H

#include <Arduino.h>
#include <mcp_can.h>
#include "IsoTpTransport.h"

namespace openobd2 {

class Mcp2515CanDriver : public ICanDriver {
public:
  Mcp2515CanDriver(uint8_t chipSelectPin, uint32_t oscillatorHz = 16000000UL,
                   uint16_t bitrateKbps = 500);

  bool begin() override;
  bool send(const CanFrame& frame) override;
  bool receive(CanFrame& frame, uint32_t timeoutMs) override;
  uint32_t millis() const override;
  void delayMs(uint8_t durationMs) override;
  void delayUs(uint16_t durationUs) override;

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
