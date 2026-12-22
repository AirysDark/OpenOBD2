#include <cassert>
#include <iostream>
#include "Transport/SoftwareCanDecoder.h"

int main() {
  using openobd2::SoftwareCanDecoder;
  using openobd2::CanFrame;

  // CRC primitive known consistency and invalid bit rejection.
  const uint8_t sample[] = {0, 0, 0, 0, 0, 0, 0, 0};
  const uint16_t crc = SoftwareCanDecoder::crc15(sample, sizeof(sample));
  assert(crc <= 0x7FFFU);
  const uint8_t invalid[] = {0, 1, 2};
  assert(SoftwareCanDecoder::crc15(invalid, sizeof(invalid)) == 0);

  // Five equal bits must be followed by a complementary stuffed bit.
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

  // Reject incomplete, non-SOF, and non-standard-frame inputs.
  CanFrame frame = {};
  assert(!SoftwareCanDecoder::decodeStandardFrame(0, 0, frame));
  const uint8_t notSof[34] = {1};
  assert(!SoftwareCanDecoder::decodeStandardFrame(notSof, sizeof(notSof), frame));

  std::cout << "OpenOBD2 software CAN decoder tests passed\n";
}
