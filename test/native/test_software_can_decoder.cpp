#include <cassert>
#include <iostream>
#include "Transport/SoftwareCanDecoder.h"
#include "Transport/SoftwareCanTiming.h"
#include "Transport/SoftwareCanSampler.h"

static uint16_t makeFrame(uint8_t* bits, uint32_t id, uint8_t dlc,
                          const uint8_t* data) {
  uint16_t n = 0;
  bits[n++] = 0;
  for (int8_t i = 10; i >= 0; --i) bits[n++] = (id >> i) & 1U;
  bits[n++] = 0; // RTR
  bits[n++] = 0; // IDE
  bits[n++] = 0; // r0
  for (int8_t i = 3; i >= 0; --i) bits[n++] = (dlc >> i) & 1U;
  for (uint8_t b = 0; b < dlc; ++b)
    for (int8_t i = 7; i >= 0; --i) bits[n++] = (data[b] >> i) & 1U;
  const uint16_t crc = openobd2::SoftwareCanDecoder::crc15(bits, n);
  for (int8_t i = 14; i >= 0; --i) bits[n++] = (crc >> i) & 1U;
  return n;
}

static uint16_t stuffAndAppendTrailer(const uint8_t* bits, uint16_t count,
                                      uint8_t* raw, bool acked) {
  uint16_t n = 0;
  uint8_t previous = 2;
  uint8_t run = 0;
  for (uint16_t i = 0; i < count; ++i) {
    const uint8_t bit = bits[i];
    raw[n++] = bit;
    if (bit == previous) ++run;
    else { previous = bit; run = 1; }
    if (run == 5) {
      const uint8_t stuff = static_cast<uint8_t>(1U - previous);
      raw[n++] = stuff;
      previous = stuff;
      run = 1;
    }
  }
  raw[n++] = 1; // CRC delimiter
  raw[n++] = acked ? 0 : 1; // ACK slot
  raw[n++] = 1; // ACK delimiter
  for (uint8_t i = 0; i < 7; ++i) raw[n++] = 1; // EOF
  return n;
}

int main() {
  using openobd2::SoftwareCanDecoder;
  using openobd2::CanFrame;

  // Timing-plan arithmetic is portable and deterministic; it does not imply
  // that a target MCU can meet real-time CAN sampling deadlines.
  openobd2::SoftwareCanTiming timing;
  assert(!timing.configured());
  assert(timing.configure(16000000UL, 500000UL));
  assert(timing.bitTicks() == 32);
  assert(timing.sampleTicks() == 24);
  assert(timing.samplePointPermille() == 750);
  assert(timing.timerHz() == 16000000UL && timing.bitrate() == 500000UL);
  assert(timing.configure(16000000UL, 250000UL, 800));
  assert(timing.bitTicks() == 64 && timing.sampleTicks() == 51);
  assert(!timing.configure(0, 500000UL));
  assert(!timing.configured());
  assert(!timing.configure(16000000UL, 0));
  assert(!timing.configure(4000000UL, 1000000UL)); // Only four ticks/bit.
  assert(!timing.configure(16000000UL, 500000UL, 499));
  assert(!timing.configure(16000000UL, 500000UL, 876));
  assert(timing.configure(16000000UL, 500000UL));
  timing.reset();
  assert(!timing.configured());

  const uint8_t sample[] = {0, 0, 0, 0, 0, 0, 0, 0};
  assert(SoftwareCanDecoder::crc15(sample, sizeof(sample)) <= 0x7FFFU);
  const uint8_t invalid[] = {0, 1, 2};
  assert(SoftwareCanDecoder::crc15(invalid, sizeof(invalid)) == 0);

  const uint8_t stuffed[] = {0, 0, 0, 0, 0, 1, 1, 1};
  uint8_t destuffed[8] = {};
  uint16_t count = 0;
  assert(SoftwareCanDecoder::destuff(stuffed, sizeof(stuffed), destuffed,
                                     sizeof(destuffed), count));
  assert(count == 7);
  assert(destuffed[0] == 0 && destuffed[4] == 0 && destuffed[5] == 1);
  const uint8_t badStuff[] = {1, 1, 1, 1, 1, 1};
  assert(!SoftwareCanDecoder::destuff(badStuff, sizeof(badStuff), destuffed,
                                      sizeof(destuffed), count));
  const uint8_t invalidBit[] = {0, 1, 3};
  assert(!SoftwareCanDecoder::destuff(invalidBit, sizeof(invalidBit), destuffed,
                                      sizeof(destuffed), count));

  uint8_t bits[98] = {};
  uint8_t raw[128] = {};
  const uint8_t payload[] = {0xA5, 0x5A};
  const uint16_t bitCount = makeFrame(bits, 0x7E8, 2, payload);
  CanFrame frame = {};
  assert(SoftwareCanDecoder::decodeStandardFrame(bits, bitCount, frame));
  assert(frame.id == 0x7E8 && frame.length == 2);
  assert(!frame.extended && !frame.remote);
  assert(frame.data[0] == 0xA5 && frame.data[1] == 0x5A);

  const uint16_t rawCount = stuffAndAppendTrailer(bits, bitCount, raw, true);
  assert(SoftwareCanDecoder::decodeRawStandardFrame(raw, rawCount, frame));
  assert(frame.id == 0x7E8 && frame.data[0] == 0xA5 && frame.data[1] == 0x5A);

  // Exercise every legal classic-CAN DLC, boundary identifiers, varied data,
  // and both ACK-slot values. This validates frame sizing and trailer parsing.
  const uint32_t ids[] = {0x000U, 0x7E8U, 0x7FFU};
  for (uint8_t dlc = 0; dlc <= 8; ++dlc) {
    uint8_t data[8] = {};
    for (uint8_t i = 0; i < dlc; ++i)
      data[i] = static_cast<uint8_t>((i * 37U) ^ (dlc * 19U));
    for (uint8_t idIndex = 0; idIndex < 3; ++idIndex) {
      const uint16_t generatedCount =
          makeFrame(bits, ids[idIndex], dlc, data);
      assert(SoftwareCanDecoder::decodeStandardFrame(
          bits, generatedCount, frame));
      assert(frame.id == ids[idIndex] && frame.length == dlc);
      for (uint8_t i = 0; i < dlc; ++i) assert(frame.data[i] == data[i]);
      for (uint8_t ack = 0; ack < 2; ++ack) {
        const uint16_t generatedRawCount = stuffAndAppendTrailer(
            bits, generatedCount, raw, ack == 0);
        assert(SoftwareCanDecoder::decodeRawStandardFrame(
            raw, generatedRawCount, frame));
        assert(frame.id == ids[idIndex] && frame.length == dlc);
        for (uint8_t i = 0; i < dlc; ++i)
          assert(frame.data[i] == data[i]);

        // Exercise incremental boundary detection across every DLC, ID and
        // ACK-slot value, including frames with stuff bits near CRC/trailer.
        openobd2::SoftwareCanStreamParser parser;
        openobd2::SoftwareCanStreamParser::Result parseResult =
            openobd2::SoftwareCanStreamParser::Incomplete;
        for (uint16_t rawIndex = 0; rawIndex < generatedRawCount; ++rawIndex) {
          parseResult = parser.pushBit(raw[rawIndex], frame);
          if (rawIndex + 1U < generatedRawCount)
            assert(parseResult == openobd2::SoftwareCanStreamParser::Incomplete);
        }
        assert(parseResult == openobd2::SoftwareCanStreamParser::FrameReady);
        assert(!parser.active());
        assert(frame.id == ids[idIndex] && frame.length == dlc);
        for (uint8_t i = 0; i < dlc; ++i)
          assert(frame.data[i] == data[i]);
      }
    }
  }

  // Rebuild the original sample frame because the exhaustive loop above
  // reuses the raw-bit scratch buffer for its final generated frame.
  const uint16_t bufferFrameBits = makeFrame(bits, 0x7E8, 2, payload);
  const uint16_t bufferFrameRaw = stuffAndAppendTrailer(
      bits, bufferFrameBits, raw, true);

  // The streaming buffer ignores recessive idle, collects a complete
  // frame supplied by the caller's timing layer, and resets after completion.
  openobd2::SoftwareCanFrameBuffer rx;
  for (uint8_t i = 0; i < 12; ++i) assert(rx.pushBit(1));
  for (uint16_t i = 0; i < bufferFrameRaw; ++i) assert(rx.pushBit(raw[i]));
  assert(rx.isCapturing() && rx.bitCount() == bufferFrameRaw);
  assert(rx.finishFrame(frame));
  assert(!rx.isCapturing() && rx.bitCount() == 0);
  assert(frame.id == 0x7E8 && frame.length == 2);

  // A capture overflow is latched and rejected rather than writing past the
  // fixed buffer; reset allows a fresh capture.
  for (uint16_t i = 0; i < openobd2::SoftwareCanFrameBuffer::kCapacity; ++i)
    assert(rx.pushBit(static_cast<uint8_t>(i % 2U == 0 ? 0 : 1)));
  assert(!rx.pushBit(0));
  assert(rx.overflowed());
  assert(!rx.finishFrame(frame));
  assert(!rx.isCapturing() && !rx.overflowed());

  // CRC corruption and malformed EOF must both be rejected.
  bits[bitCount - 1] ^= 1U;
  assert(!SoftwareCanDecoder::decodeStandardFrame(bits, bitCount, frame));
  const uint16_t badRawCount = stuffAndAppendTrailer(bits, bitCount, raw, true);
  assert(!SoftwareCanDecoder::decodeRawStandardFrame(raw, badRawCount, frame));
  // Restore the valid CRC before exercising trailer-only failures.
  makeFrame(bits, 0x7E8, 2, payload);
  const uint16_t validRawCount = stuffAndAppendTrailer(
      static_cast<const uint8_t*>(bits), bitCount, raw, true);
  raw[validRawCount - 1] = 0;
  assert(!SoftwareCanDecoder::decodeRawStandardFrame(raw, validRawCount, frame));

  // Each fixed trailer field must be validated independently.
  const uint16_t trailerStart = static_cast<uint16_t>(validRawCount - 10U);
  const uint8_t trailerPositions[] = {
      static_cast<uint8_t>(trailerStart),       // CRC delimiter
      static_cast<uint8_t>(trailerStart + 2U),  // ACK delimiter
      static_cast<uint8_t>(validRawCount - 7U)  // first EOF bit
  };
  for (uint8_t i = 0; i < sizeof(trailerPositions); ++i) {
    const uint16_t countAgain = stuffAndAppendTrailer(bits, bitCount, raw, true);
    raw[trailerPositions[i]] = 0;
    assert(!SoftwareCanDecoder::decodeRawStandardFrame(raw, countAgain, frame));
  }
  const uint16_t ackSlotCount = stuffAndAppendTrailer(bits, bitCount, raw, true);
  raw[ackSlotCount - 9U] = 1; // Recessive ACK is valid too.
  assert(SoftwareCanDecoder::decodeRawStandardFrame(raw, ackSlotCount, frame));
  const uint16_t badAckDelimiterCount = stuffAndAppendTrailer(bits, bitCount, raw, true);
  raw[badAckDelimiterCount - 8U] = 0;
  assert(!SoftwareCanDecoder::decodeRawStandardFrame(raw, badAckDelimiterCount, frame));

  assert(!SoftwareCanDecoder::decodeStandardFrame(0, 0, frame));
  const uint8_t notSof[34] = {1};
  assert(!SoftwareCanDecoder::decodeStandardFrame(notSof, sizeof(notSof), frame));

  // Timestamp gate checks sample deadlines, tolerated jitter, timer rollover,
  // and fail-closed behaviour when a sample arrives outside its timing window.
  openobd2::SoftwareCanTiming sampleTiming;
  assert(sampleTiming.configure(16000000U, 500000U, 750));
  openobd2::SoftwareCanSampler sampler;
  openobd2::SoftwareCanFrameBuffer sampled;
  const uint32_t sofTick = 0xFFFFFFF0U;
  assert(sampler.begin(sampleTiming, sofTick, 2));
  assert(sampler.nextSampleTick() == sofTick + 24U);
  assert(sampler.acceptSample(sampler.nextSampleTick() + 1U, 0, sampled));
  assert(sampler.nextSampleTick() == sofTick + 56U);
  assert(sampler.acceptSample(sampler.nextSampleTick(), 1, sampled));
  assert(sampler.active());
  assert(!sampler.acceptSample(sampler.nextSampleTick() + 3U, 1, sampled));
  assert(!sampler.active());
  assert(!sampler.begin(sampleTiming, 0, 24));
  assert(sampler.begin(sampleTiming, 100U, 2));
  assert(!sampler.acceptSample(100U + 24U, 2, sampled));
  assert(!sampler.active());

  // End-to-end synthetic replay: timestamped samples pass through the
  // sampler into the frame collector, then decode as a standard CAN frame.
  const uint16_t replayBits = makeFrame(bits, 0x7E8, 2, payload);
  const uint16_t replayRawCount = stuffAndAppendTrailer(bits, replayBits, raw, true);
  openobd2::SoftwareCanSampler replaySampler;
  openobd2::SoftwareCanFrameBuffer replayBuffer;
  const uint32_t replaySof = 1000U;
  assert(replaySampler.begin(sampleTiming, replaySof, 2));
  uint32_t sampleTick = replaySof + sampleTiming.sampleTicks();
  for (uint16_t i = 0; i < replayRawCount; ++i) {
    assert(replaySampler.acceptSample(sampleTick, raw[i], replayBuffer));
    sampleTick += sampleTiming.bitTicks();
  }
  assert(replayBuffer.finishFrame(frame));
  assert(frame.id == 0x7E8 && frame.length == 2);
  assert(frame.data[0] == 0xA5 && frame.data[1] == 0x5A);

  // Incremental parser locates the frame boundary from DLC and stuffing.
  openobd2::SoftwareCanStreamParser stream;
  openobd2::SoftwareCanStreamParser::Result streamResult =
      openobd2::SoftwareCanStreamParser::Incomplete;
  for (uint8_t i = 0; i < 9; ++i)
    streamResult = stream.pushBit(1, frame);
  for (uint16_t i = 0; i < replayRawCount; ++i) {
    streamResult = stream.pushBit(raw[i], frame);
    if (i + 1U < replayRawCount)
      assert(streamResult == openobd2::SoftwareCanStreamParser::Incomplete);
  }
  assert(streamResult == openobd2::SoftwareCanStreamParser::FrameReady);
  assert(!stream.active());
  assert(frame.id == 0x7E8 && frame.length == 2);
  assert(frame.data[0] == 0xA5 && frame.data[1] == 0x5A);

  openobd2::SoftwareCanStreamParser badStream;
  assert(badStream.pushBit(0, frame) ==
         openobd2::SoftwareCanStreamParser::Incomplete);
  assert(badStream.pushBit(2, frame) ==
         openobd2::SoftwareCanStreamParser::Invalid);
  assert(!badStream.active());

  // Streaming parser must reject a frame when the EOF trailer is corrupt.
  const uint16_t malformedBits = makeFrame(bits, 0x7E8, 2, payload);
  const uint16_t malformedCount =
      stuffAndAppendTrailer(bits, malformedBits, raw, true);
  raw[malformedCount - 1U] = 0;
  openobd2::SoftwareCanStreamParser malformedParser;
  openobd2::SoftwareCanStreamParser::Result malformedResult =
      openobd2::SoftwareCanStreamParser::Incomplete;
  for (uint16_t i = 0; i < malformedCount; ++i)
    malformedResult = malformedParser.pushBit(raw[i], frame);
  assert(malformedResult == openobd2::SoftwareCanStreamParser::Invalid);
  assert(!malformedParser.active());

  // Consecutive frames must be independently delimited. Recessive idle
  // between frames must not start a capture, and the parser must be reusable
  // immediately after returning FrameReady.
  openobd2::SoftwareCanStreamParser consecutive;
  const uint16_t firstFieldCount = makeFrame(bits, 0x123, 1, payload);
  const uint16_t firstCount = stuffAndAppendTrailer(
      bits, firstFieldCount, raw, true);
  for (uint16_t i = 0; i < firstCount; ++i)
    streamResult = consecutive.pushBit(raw[i], frame);
  assert(streamResult == openobd2::SoftwareCanStreamParser::FrameReady);
  assert(frame.id == 0x123 && frame.length == 1);
  for (uint8_t i = 0; i < 3; ++i)
    assert(consecutive.pushBit(1, frame) ==
           openobd2::SoftwareCanStreamParser::Incomplete);
  const uint16_t secondFieldCount = makeFrame(bits, 0x456, 2, payload);
  const uint16_t secondCount = stuffAndAppendTrailer(
      bits, secondFieldCount, raw, false);
  for (uint16_t i = 0; i < secondCount; ++i) {
    streamResult = consecutive.pushBit(raw[i], frame);
    if (i + 1U < secondCount)
      assert(streamResult == openobd2::SoftwareCanStreamParser::Incomplete);
  }
  assert(streamResult == openobd2::SoftwareCanStreamParser::FrameReady);
  assert(frame.id == 0x456 && frame.length == 2);
  assert(frame.data[0] == 0xA5 && frame.data[1] == 0x5A);
  assert(!consecutive.active());

  std::cout << "OpenOBD2 software CAN decoder tests passed\n";
}
