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
};
}
#endif
