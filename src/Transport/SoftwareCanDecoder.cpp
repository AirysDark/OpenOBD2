#include "SoftwareCanDecoder.h"

namespace openobd2 {

bool SoftwareCanDecoder::destuff(const uint8_t* rawBits, uint16_t rawCount,
                                 uint8_t* outputBits, uint16_t outputCapacity,
                                 uint16_t& outputCount) {
  outputCount = 0;
  if ((!rawBits && rawCount) || (!outputBits && outputCapacity)) return false;
  uint8_t previous = 2;
  uint8_t run = 0;
  for (uint16_t i = 0; i < rawCount; ++i) {
    const uint8_t bit = rawBits[i];
    if (bit > 1 || outputCount >= outputCapacity) {
      outputCount = 0;
      return false;
    }
    outputBits[outputCount++] = bit;
    if (bit == previous) {
      if (run < 6) ++run;
    } else {
      previous = bit;
      run = 1;
    }
    if (run == 5) {
      if (i + 1 >= rawCount || rawBits[i + 1] > 1 ||
          rawBits[i + 1] == previous) {
        outputCount = 0;
        return false;
      }
      previous = rawBits[++i];
      run = 1;
    }
  }
  return true;
}

uint16_t SoftwareCanDecoder::crc15(const uint8_t* bits, uint16_t bitCount) {
  if (!bits && bitCount) return 0;
  uint16_t crc = 0;
  for (uint16_t i = 0; i < bitCount; ++i) {
    if (bits[i] > 1) return 0;
    const bool feedback = ((crc >> 14) & 1U) != bits[i];
    crc = static_cast<uint16_t>((crc << 1) & 0x7FFFU);
    if (feedback) crc ^= 0x4599U;
  }
  return crc;
}

bool SoftwareCanDecoder::decodeStandardFrame(const uint8_t* bits,
                                              uint16_t bitCount,
                                              CanFrame& frame) {
  if (!bits || bitCount < 34 || bits[0] != 0) return false;
  for (uint16_t i = 0; i < bitCount; ++i)
    if (bits[i] > 1) return false;

  // Standard data frame: SOF, 11-bit identifier, RTR=0, IDE=0, r0=0, DLC.
  if (bits[12] != 0 || bits[13] != 0 || bits[14] != 0) return false;
  uint32_t id = 0;
  for (uint8_t i = 1; i <= 11; ++i) id = (id << 1) | bits[i];

  uint8_t dlc = 0;
  for (uint8_t i = 15; i <= 18; ++i)
    dlc = static_cast<uint8_t>((dlc << 1) | bits[i]);
  if (dlc > 8) return false;

  const uint16_t crcStart = static_cast<uint16_t>(19U + dlc * 8U);
  if (bitCount != static_cast<uint16_t>(crcStart + 15U)) return false;
  const uint16_t expected = crc15(bits, crcStart);
  uint16_t received = 0;
  for (uint16_t i = crcStart; i < bitCount; ++i)
    received = static_cast<uint16_t>((received << 1) | bits[i]);
  if (received != expected) return false;

  frame.id = id;
  frame.length = dlc;
  frame.extended = false;
  frame.remote = false;
  for (uint8_t byte = 0; byte < 8; ++byte) frame.data[byte] = 0;
  uint16_t offset = 19;
  for (uint8_t byte = 0; byte < dlc; ++byte) {
    uint8_t value = 0;
    for (uint8_t bit = 0; bit < 8; ++bit)
      value = static_cast<uint8_t>((value << 1) | bits[offset++]);
    frame.data[byte] = value;
  }
  return isValidClassicCanFrame(frame);
}

bool SoftwareCanDecoder::decodeRawStandardFrame(const uint8_t* rawBits,
                                                 uint16_t rawCount,
                                                 CanFrame& frame) {
  // A classic standard frame has at most 98 de-stuffed bits through CRC.
  if (!rawBits || rawCount < 44 || rawBits[0] != 0) return false;
  uint8_t bits[98] = {};
  uint16_t decodedCount = 0;
  uint16_t rawIndex = 0;
  uint8_t previous = 2;
  uint8_t run = 0;
  uint16_t targetCount = 0;

  while (rawIndex < rawCount && decodedCount < 98) {
    const uint8_t bit = rawBits[rawIndex++];
    if (bit > 1) return false;
    bits[decodedCount++] = bit;
    if (bit == previous) {
      if (run < 6) ++run;
    } else {
      previous = bit;
      run = 1;
    }

    // Determine exact stuffed-field endpoint once DLC is available.
    if (decodedCount == 19) {
      if (bits[12] != 0 || bits[13] != 0 || bits[14] != 0) return false;
      uint8_t dlc = 0;
      for (uint8_t i = 15; i <= 18; ++i)
        dlc = static_cast<uint8_t>((dlc << 1) | bits[i]);
      if (dlc > 8) return false;
      targetCount = static_cast<uint16_t>(19U + dlc * 8U + 15U);
    }

    // Stuffing applies through the final CRC bit as well.
    if (run == 5) {
      if (rawIndex >= rawCount || rawBits[rawIndex] > 1 ||
          rawBits[rawIndex] == previous) return false;
      previous = rawBits[rawIndex++];
      run = 1;
    }
    if (targetCount && decodedCount == targetCount) break;
  }

  if (!targetCount || decodedCount != targetCount) return false;
  // Remaining bits: CRC delimiter, ACK slot, ACK delimiter, seven EOF bits.
  if (rawCount - rawIndex != 10) return false;
  if (rawBits[rawIndex++] != 1) return false; // CRC delimiter
  if (rawBits[rawIndex] > 1) return false;     // ACK slot: either value
  ++rawIndex;
  if (rawBits[rawIndex++] != 1) return false; // ACK delimiter
  for (uint8_t i = 0; i < 7; ++i)
    if (rawBits[rawIndex++] != 1) return false; // EOF

  return decodeStandardFrame(bits, decodedCount, frame);
}


SoftwareCanFrameBuffer::SoftwareCanFrameBuffer() { reset(); }

void SoftwareCanFrameBuffer::reset() {
  count_ = 0;
  capturing_ = false;
  overflowed_ = false;
  frameComplete_ = false;
  recessiveRun_ = 0;
}

bool SoftwareCanFrameBuffer::pushBit(uint8_t bit) {
  if (bit > 1) return false;
  if (frameComplete_) return false;
  if (!capturing_) {
    if (bit != 0) return true;  // Ignore recessive bus idle.
    capturing_ = true;
  }
  if (overflowed_ || count_ >= kCapacity) {
    overflowed_ = true;
    return false;
  }
  bits_[count_++] = bit;
  if (bit == 1) {
    if (recessiveRun_ < 7) ++recessiveRun_;
    if (recessiveRun_ == 7) frameComplete_ = true;
  } else {
    recessiveRun_ = 0;
  }
  return true;
}

bool SoftwareCanFrameBuffer::finishFrame(CanFrame& frame) {
  if (!capturing_ || overflowed_ || count_ == 0) {
    reset();
    return false;
  }
  const bool valid = SoftwareCanDecoder::decodeRawStandardFrame(
      bits_, count_, frame);
  reset();
  return valid;
}

}  // namespace openobd2
