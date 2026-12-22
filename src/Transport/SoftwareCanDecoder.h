#ifndef OPENOBD2_SOFTWARECANDECODER_H
#define OPENOBD2_SOFTWARECANDECODER_H

#include <stdint.h>
#include "IsoTpTransport.h"

namespace openobd2 {

// Portable, timing-independent CAN bit-processing primitives. Bits are 0
// (dominant) or 1 (recessive). This module does not sample CAN-H/CAN-L pins.
class SoftwareCanDecoder {
public:
  // Remove bit stuffing from a region ending at the CRC sequence. The caller
  // must not include CRC delimiter, ACK, EOF, or intermission bits.
  static bool destuff(const uint8_t* rawBits, uint16_t rawCount,
                      uint8_t* outputBits, uint16_t outputCapacity,
                      uint16_t& outputCount);

  // Classic CAN CRC-15 over an already de-stuffed bit stream.
  static uint16_t crc15(const uint8_t* bits, uint16_t bitCount);

  // Decode a de-stuffed standard 11-bit data frame from SOF through CRC.
  static bool decodeStandardFrame(const uint8_t* destuffedBits,
                                  uint16_t bitCount, CanFrame& frame);

  // Decode one complete standard 11-bit data frame bitstream from SOF through
  // EOF. The stream must contain CAN stuffing through the CRC sequence,
  // followed by CRC delimiter, ACK slot, ACK delimiter, and seven EOF bits.
  // ACK slot may be dominant (acknowledged) or recessive (not acknowledged).
  // No GPIO sampling, intermission, retransmission, or error-frame handling.
  static bool decodeRawStandardFrame(const uint8_t* rawBits,
                                     uint16_t rawCount, CanFrame& frame);
};

}  // namespace openobd2
#endif
