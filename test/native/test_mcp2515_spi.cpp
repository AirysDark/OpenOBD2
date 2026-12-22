#include <cassert>
#include <cstdint>
#include "Transport/Mcp2515Spi.h"

SPIClass SPI;
uint8_t testSpiTx[64] = {};
uint8_t testSpiRx[64] = {};
uint8_t testSpiTxLength = 0;
uint8_t testSpiRxLength = 0;
uint8_t testSpiRxIndex = 0;
uint8_t testSpiBeginCount = 0;
uint8_t testPinModePin = 255;
uint8_t testPinModeValue = 255;
uint8_t testCsPin = 255;
uint8_t testCsLevel = 255;
uint8_t testCsLowCount = 0;
uint8_t testCsHighCount = 0;

void pinMode(uint8_t pin, uint8_t mode) {
  testPinModePin = pin;
  testPinModeValue = mode;
}
void digitalWrite(uint8_t pin, uint8_t level) {
  testCsPin = pin;
  testCsLevel = level;
  if (level == LOW) ++testCsLowCount;
  if (level == HIGH) ++testCsHighCount;
}
void SPIClass::begin() { ++testSpiBeginCount; }
uint8_t SPIClass::transfer(uint8_t value) {
  if (testSpiTxLength < static_cast<uint8_t>(sizeof(testSpiTx))) testSpiTx[testSpiTxLength++] = value;
  if (testSpiRxIndex < testSpiRxLength) return testSpiRx[testSpiRxIndex++];
  return 0;
}
uint32_t millis() { return 0; }
void delay(uint32_t) {}
void delayMicroseconds(uint32_t) {}

static void clearTx() {
  testSpiTxLength = 0;
  testSpiRxIndex = 0;
}
static void expectTx(const uint8_t* expected, uint8_t length) {
  assert(testSpiTxLength == length);
  for (uint8_t i = 0; i < length; ++i) assert(testSpiTx[i] == expected[i]);
  assert(testCsLevel == HIGH);
}

int main() {
  openobd2::Mcp2515Spi spi(10);
  spi.begin();
  assert(testPinModePin == 10 && testPinModeValue == OUTPUT);
  assert(testCsPin == 10 && testCsLevel == HIGH);
  assert(testSpiBeginCount == 1);

  clearTx();
  spi.reset();
  const uint8_t resetCmd[] = {0xC0};
  expectTx(resetCmd, sizeof(resetCmd));

  clearTx();
  testSpiRx[0] = 0;
  testSpiRx[1] = 0;
  testSpiRx[2] = 0x5C;
  testSpiRxLength = 3;
  assert(spi.readRegister(0x2A) == 0x5C);
  const uint8_t readCmd[] = {0x03, 0x2A, 0x00};
  expectTx(readCmd, sizeof(readCmd));

  clearTx();
  testSpiRxLength = 0;
  spi.writeRegister(0x2B, 0xA5);
  const uint8_t writeCmd[] = {0x02, 0x2B, 0xA5};
  expectTx(writeCmd, sizeof(writeCmd));

  clearTx();
  spi.bitModify(0x2C, 0xF0, 0x30);
  const uint8_t modifyCmd[] = {0x05, 0x2C, 0xF0, 0x30};
  expectTx(modifyCmd, sizeof(modifyCmd));

  clearTx();
  testSpiRx[0] = 0;
  testSpiRx[1] = 0xC5;
  testSpiRxLength = 2;
  assert(spi.readStatus() == 0xC5);
  const uint8_t statusCmd[] = {0xA0, 0x00};
  expectTx(statusCmd, sizeof(statusCmd));

  assert(testCsLowCount == testCsHighCount - 1);
  return 0;
}
