#ifndef OPENOBD2_IDIAGNOSTICTRANSPORT_H
#define OPENOBD2_IDIAGNOSTICTRANSPORT_H
#include <stdint.h>
namespace openobd2 {
// Exchanges complete OBD service payloads, not raw CAN frames. A future ISO-TP
// transport handles CAN framing, addressing, segmentation and reassembly.
class IDiagnosticTransport {
public:
  virtual ~IDiagnosticTransport() {}
  virtual bool exchange(const uint8_t* request, uint8_t requestLength,
                        uint8_t* response, uint8_t responseCapacity,
                        uint8_t& responseLength, uint32_t timeoutMs) = 0;

  // Optional protocol capability hooks. Legacy/custom transports remain source-
  // compatible and report unsupported unless they explicitly implement them.
  // Protocol 6 means ISO 15765-4 CAN, 11-bit identifiers, 500 kbit/s.
  virtual bool setProtocol(uint8_t protocol) { (void)protocol; return false; }
  virtual bool getProtocol(uint8_t& protocol) const { (void)protocol; return false; }

  // Optional response-header capability. The ID is the most recent ECU CAN ID.
  virtual bool supportsResponseCanId() const { return false; }
  virtual bool getLastResponseCanId(uint32_t& canId) const { (void)canId; return false; }
};
}
#endif
