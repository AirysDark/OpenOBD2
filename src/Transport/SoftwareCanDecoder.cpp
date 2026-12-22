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
}

bool SoftwareCanFrameBuffer::pushBit(uint8_t bit) {
  if (bit > 1) return false;
  if (!capturing_) {
    if (bit != 0) return true;  // Ignore recessive bus idle.
    capturing_ = true;
  }
  if (overflowed_ || count_ >= kCapacity) {
    overflowed_ = true;
    return false;
  }
  bits_[count_++] = bit;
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


SoftwareCanStreamParser::SoftwareCanStreamParser() { reset(); }

void SoftwareCanStreamParser::reset() {
  rawCount_ = 0; fieldCount_ = 0; targetCount_ = 0;
  previous_ = 2; run_ = 0; trailerCount_ = 0;
  capturing_ = false; expectingStuff_ = false; inTrailer_ = false;
}

SoftwareCanStreamParser::Result SoftwareCanStreamParser::pushBit(
    uint8_t bit, CanFrame& frame) {
  if (bit > 1) { reset(); return Invalid; }
  if (!capturing_) {
    if (bit == 1) return Incomplete;
    capturing_ = true;
  }
  if (rawCount_ >= sizeof(rawBits_)) { reset(); return Invalid; }
  rawBits_[rawCount_++] = bit;

  if (inTrailer_) {
    if (++trailerCount_ < 10) return Incomplete;
    const bool valid = SoftwareCanDecoder::decodeRawStandardFrame(
        rawBits_, rawCount_, frame);
    reset();
    return valid ? FrameReady : Invalid;
  }
  if (expectingStuff_) {
    if (bit == previous_) { reset(); return Invalid; }
    previous_ = bit; run_ = 1; expectingStuff_ = false;
    if (targetCount_ && fieldCount_ == targetCount_) inTrailer_ = true;
    return Incomplete;
  }
  if (fieldCount_ >= sizeof(fieldBits_)) { reset(); return Invalid; }
  fieldBits_[fieldCount_++] = bit;
  if (bit == previous_) { if (run_ < 6) ++run_; }
  else { previous_ = bit; run_ = 1; }

  if (fieldCount_ == 19) {
    if (fieldBits_[12] || fieldBits_[13] || fieldBits_[14]) {
      reset(); return Invalid;
    }
    uint8_t dlc = 0;
    for (uint8_t i = 15; i <= 18; ++i)
      dlc = static_cast<uint8_t>((dlc << 1) | fieldBits_[i]);
    if (dlc > 8) { reset(); return Invalid; }
    targetCount_ = static_cast<uint16_t>(34U + dlc * 8U);
  }
  if (run_ == 5) expectingStuff_ = true;
  else if (targetCount_ && fieldCount_ == targetCount_) inTrailer_ = true;
  return Incomplete;
}

}  // namespace openobd2
