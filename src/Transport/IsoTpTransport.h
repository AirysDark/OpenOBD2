#ifndef OPENOBD2_ISOTPTRANSPORT_H
#define OPENOBD2_ISOTPTRANSPORT_H

#include <stdint.h>
#include "IDiagnosticTransport.h"

namespace openobd2 {

struct CanFrame {
  uint32_t id;
  uint8_t length;
  uint8_t data[8];
  bool extended;
  bool remote;
};

// Validate a decoded classic CAN frame before it enters the OBD-II stack.
// Standard identifiers are 11-bit; extended identifiers are 29-bit.
inline bool isValidClassicCanFrame(const CanFrame& frame) {
  if (frame.length > 8) return false;
  if (frame.extended) return frame.id <= 0x1FFFFFFFUL;
  return frame.id <= 0x7FFUL;
}

class ICanDriver {
public:
  virtual ~ICanDriver() {}
  virtual bool begin() = 0;
  virtual bool send(const CanFrame& frame) = 0;
  virtual bool receive(CanFrame& frame, uint32_t timeoutMs) = 0;
  virtual uint32_t millis() const = 0;
  virtual void delayMs(uint8_t durationMs) = 0;
  virtual void delayUs(uint16_t durationUs) = 0;
};

struct IsoTpConfig {
  uint32_t requestId;
  uint32_t responseIdMin;
  uint32_t responseIdMax;
  bool extendedId;
  uint8_t blockSize;
  uint8_t separationTimeMs;
  IsoTpConfig()
      : requestId(0x7DF), responseIdMin(0x7E8), responseIdMax(0x7EF),
        extendedId(false), blockSize(0), separationTimeMs(0) {}
};

// ISO 15765-2 transport for classic 8-byte CAN frames and 11-bit OBD-II IDs.
class IsoTpTransport : public IDiagnosticTransport {
public:
  explicit IsoTpTransport(ICanDriver& can, const IsoTpConfig& config = IsoTpConfig());
  bool exchange(const uint8_t* request, uint8_t requestLength,
                uint8_t* response, uint8_t responseCapacity,
                uint8_t& responseLength, uint32_t timeoutMs) override;
  bool setProtocol(uint8_t protocol) override;
  bool getProtocol(uint8_t& protocol) const override;
  bool supportsResponseCanId() const override { return !config_.extendedId; }
  bool getLastResponseCanId(uint32_t& canId) const override;
private:
  ICanDriver& can_;
  IsoTpConfig config_;
  uint32_t lastResponseCanId_;
  bool hasLastResponseCanId_;
  bool sendFlowControl(uint32_t responseId);
  bool waitForFlowControl(CanFrame& frame, uint32_t started, uint32_t timeoutMs);
  bool waitFrame(CanFrame& frame, uint32_t started, uint32_t timeoutMs);
  bool validResponseId(const CanFrame& frame) const;
  bool applySeparationTime(uint8_t encodedStmin);
};

}  // namespace openobd2
#endif
