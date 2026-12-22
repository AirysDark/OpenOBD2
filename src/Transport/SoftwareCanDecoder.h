#ifndef OPENOBD2_SOFTWARECANDECODER_H
#define OPENOBD2_SOFTWARECANDECODER_H

#include <stdint.h>
#include "IsoTpTransport.h"

namespace openobd2 {

// Portable, timing-independent primitives for a future software/bit-banged
// CAN driver. Bits are represented as 0 (dominant) or 1 (recessive).
// This module does not sample electrical CAN-H/CAN-L pins.
class SoftwareCanDecoder {
public:
  // Remove CAN bit-stuffing from a caller-selected region that ends at the
  // end of the CRC sequence (before CRC delimiter). Returns false on invalid
  // input, a stuffing violation, or output-capacity exhaustion.
  static bool destuff(const uint8_t* rawBits, uint16_t rawCount,
                      uint8_t* outputBits, uint16_t outputCapacity,
                      uint16_t& outputCount);

  // Calculate the CAN 2.0 CRC-15 (polynomial x^15+x^14+x^10+x^8+x^7+
  // x^4+x^3+1, represented as 0x4599) over an already de-stuffed bit stream.
  static uint16_t crc15(const uint8_t* bits, uint16_t bitCount);

  // Validate and decode an already de-stuffed standard 11-bit data frame
  // from SOF through the 15-bit CRC sequence. CRC delimiter, ACK, EOF and
  // electrical sampling are outside this function. This is a software
  // foundation/test seam, not a complete hardware CAN driver.
  static bool decodeStandardFrame(const uint8_t* destuffedBits,
                                  uint16_t bitCount, CanFrame& frame);
};

}  // namespace openobd2
#endif
