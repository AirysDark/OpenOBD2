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

// Incremental parser that finds the exact standard-frame boundary from DLC,
// de-stuffing state and the fixed CAN trailer. It does not perform sampling.
class SoftwareCanStreamParser {
public:
  enum Result { Incomplete, FrameReady, Invalid };
  SoftwareCanStreamParser();
  void reset();
  Result pushBit(uint8_t bit, CanFrame& frame);
  bool active() const { return capturing_; }
  uint16_t rawBitCount() const { return rawCount_; }
private:
  uint8_t rawBits_[128];
  uint8_t fieldBits_[98];
  uint16_t rawCount_;
  uint16_t fieldCount_;
  uint16_t targetCount_;
  uint8_t previous_;
  uint8_t run_;
  uint8_t trailerCount_;
  bool capturing_;
  bool expectingStuff_;
  bool inTrailer_;
};

// Fixed-capacity collector for a timing layer that already supplies one
// sampled logic bit at a time. It detects SOF and buffers through EOF, but
// deliberately does not implement GPIO timing or infer the EOF boundary.
// The caller must call finishFrame() exactly at the frame boundary.
class SoftwareCanFrameBuffer {
public:
  static const uint16_t kCapacity = 128;

  SoftwareCanFrameBuffer();
  void reset();
  // Recessive idle bits are ignored until a dominant SOF is seen. Returns
  // false for an invalid bit or a frame-buffer overflow.
  bool pushBit(uint8_t bit);
  bool finishFrame(CanFrame& frame);
  bool isCapturing() const { return capturing_; }
  bool overflowed() const { return overflowed_; }
  uint16_t bitCount() const { return count_; }

private:
  uint8_t bits_[kCapacity];
  uint16_t count_;
  bool capturing_;
  bool overflowed_;
};

}  // namespace openobd2
#endif
