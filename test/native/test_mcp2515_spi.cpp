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
uint32_t testMillis = 0;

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
uint32_t millis() { return testMillis; }
void delay(uint32_t ms) { testMillis += ms; }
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

  clearTx();
  testSpiRxLength = 0;
  testSpiRx[0] = 0x00; testSpiRx[1] = 0x00;
  testSpiRx[2] = 0x11; testSpiRx[3] = 0x22; testSpiRx[4] = 0x33;
  testSpiRxLength = 5;
  uint8_t burstRead[3] = {};
  assert(spi.readRegisters(0x20, burstRead, 3));
  assert(burstRead[0] == 0x11 && burstRead[1] == 0x22 && burstRead[2] == 0x33);
  const uint8_t burstReadCmd[] = {0x03, 0x20, 0x00, 0x00, 0x00};
  expectTx(burstReadCmd, sizeof(burstReadCmd));

  clearTx();
  testSpiRxLength = 0;
  const uint8_t burstWrite[] = {0xA1, 0xB2, 0xC3};
  assert(spi.writeRegisters(0x30, burstWrite, 3));
  const uint8_t burstWriteCmd[] = {0x02, 0x30, 0xA1, 0xB2, 0xC3};
  expectTx(burstWriteCmd, sizeof(burstWriteCmd));

  clearTx();
  assert(spi.requestMode(openobd2::Mcp2515Spi::MODE_CONFIGURATION));
  const uint8_t configModeCmd[] = {0x05, 0x0F, 0xE0, 0x80};
  expectTx(configModeCmd, sizeof(configModeCmd));

  clearTx();
  assert(spi.requestMode(openobd2::Mcp2515Spi::MODE_NORMAL));
  const uint8_t normalModeCmd[] = {0x05, 0x0F, 0xE0, 0x00};
  expectTx(normalModeCmd, sizeof(normalModeCmd));

  clearTx();
  testSpiRx[0] = 0; testSpiRx[1] = 0; testSpiRx[2] = 0x80;
  testSpiRxLength = 3;
  assert(spi.readOperatingMode() == openobd2::Mcp2515Spi::MODE_CONFIGURATION);
  const uint8_t readModeCmd[] = {0x03, 0x0E, 0x00};
  expectTx(readModeCmd, sizeof(readModeCmd));

  clearTx();
  testSpiRx[0] = 0; testSpiRx[1] = 0; testSpiRx[2] = 0x00;
  testSpiRxLength = 3;
  assert(spi.readOperatingMode() == openobd2::Mcp2515Spi::MODE_NORMAL);
  expectTx(readModeCmd, sizeof(readModeCmd));

  clearTx();
  clearTx();
  testMillis = 100;
  testSpiRx[0] = 0; testSpiRx[1] = 0; testSpiRx[2] = 0x00;
  testSpiRx[3] = 0; testSpiRx[4] = 0; testSpiRx[5] = 0x80;
  testSpiRxLength = 6;
  assert(spi.waitForMode(openobd2::Mcp2515Spi::MODE_CONFIGURATION, 10));
  assert(testMillis == 101);

  clearTx();
  testMillis = 200;
  testSpiRxLength = 0;
  assert(!spi.waitForMode(openobd2::Mcp2515Spi::MODE_CONFIGURATION, 3));
  assert(testMillis == 203);
  clearTx();
  assert(!spi.waitForMode(5, 10));
  assert(testSpiTxLength == 0);

  clearTx();
  testSpiRxLength = 0;
  assert(!spi.configureBitTiming(16000000UL, 500));
  assert(testSpiTxLength == 3);

  clearTx();
  testSpiRx[0] = 0; testSpiRx[1] = 0; testSpiRx[2] = 0x80;
  testSpiRx[10] = 0x83; testSpiRx[11] = 0xE5; testSpiRx[12] = 0x40;
  testSpiRxLength = 13;
  assert(spi.configureBitTiming(16000000UL, 500));
  const uint8_t timingTx[] = {0x03,0x0E,0x00, 0x02,0x28,0x83,0xE5,0x40, 0x03,0x28,0x00,0x00,0x00};
  expectTx(timingTx, sizeof(timingTx));

  clearTx();
  testSpiRx[0] = 0; testSpiRx[1] = 0; testSpiRx[2] = 0x80;
  testSpiRxLength = 3;
  assert(!spi.configureBitTiming(12000000UL, 500));

  clearTx();
  assert(!spi.requestMode(5));
  assert(testSpiTxLength == 0);

  clearTx();
  const uint8_t obdRequest[] = {0x01, 0x0C};
  assert(spi.loadTransmitBuffer(0, 0x7DF, obdRequest, sizeof(obdRequest)));
  const uint8_t tx0Expected[] = {0x02,0x31,0xFB,0xE0,0x00,0x00,0x02,0x01,0x0C};
  expectTx(tx0Expected, sizeof(tx0Expected));

  clearTx();
  const uint8_t oneByte[] = {0xAA};
  assert(spi.loadTransmitBuffer(2, 0x7E0, oneByte, sizeof(oneByte)));
  const uint8_t tx2Expected[] = {0x02,0x51,0xFC,0x00,0x00,0x00,0x01,0xAA};
  expectTx(tx2Expected, sizeof(tx2Expected));

  clearTx();
  assert(!spi.loadTransmitBuffer(3, 0x7DF, obdRequest, sizeof(obdRequest)));
  assert(testSpiTxLength == 0);
  assert(!spi.loadTransmitBuffer(0, 0x800, obdRequest, sizeof(obdRequest)));
  assert(testSpiTxLength == 0);
  assert(!spi.loadTransmitBuffer(0, 0x7DF, obdRequest, 9));
  assert(testSpiTxLength == 0);
  assert(!spi.loadTransmitBuffer(0, 0x7DF, 0, 1));
  assert(testSpiTxLength == 0);

  clearTx();
  assert(spi.requestTransmit(0x01));
  const uint8_t rts0[] = {0x81};
  expectTx(rts0, sizeof(rts0));
  clearTx();
  assert(spi.requestTransmit(0x07));
  const uint8_t rtsAll[] = {0x87};
  expectTx(rtsAll, sizeof(rtsAll));
  clearTx();
  assert(!spi.requestTransmit(0));
  assert(testSpiTxLength == 0);
  assert(!spi.requestTransmit(0x08));
  assert(testSpiTxLength == 0);

  clearTx();
  assert(!spi.readRegisters(0x20, 0, 3));
  assert(!spi.readRegisters(0x20, burstRead, 0));
  assert(!spi.writeRegisters(0x20, 0, 3));
  assert(!spi.writeRegisters(0x20, burstWrite, 0));
  assert(testSpiTxLength == 0);


  clearTx();
  // Mock response includes one ignored byte for the READ RX BUFFER command.
  testSpiRxLength = 0;
  testSpiRx[1] = 0xFD; testSpiRx[2] = 0x00; testSpiRx[3] = 0x00;
  testSpiRx[4] = 0x00; testSpiRx[5] = 0x03;
  testSpiRx[6] = 0x41; testSpiRx[7] = 0x0C; testSpiRx[8] = 0x1A;
  testSpiRxLength = 14;
  uint32_t rxId = 0;
  bool rxExtended = true, rxRemote = true;
  uint8_t rxData[8] = {}, rxLength = 0;
  assert(spi.readReceiveBuffer(0, rxId, rxExtended, rxRemote, rxData, rxLength));
  assert(rxId == 0x7E8 && !rxExtended && !rxRemote && rxLength == 3);
  assert(rxData[0] == 0x41 && rxData[1] == 0x0C && rxData[2] == 0x1A);
  const uint8_t readRx0Expected[] = {0x90,0,0,0,0,0,0,0,0,0,0,0,0,0, 0x05,0x2C,0x01,0x00};
  expectTx(readRx0Expected, sizeof(readRx0Expected));

  clearTx();
  testSpiRxLength = 0;
  assert(spi.clearReceiveInterrupt(1));
  const uint8_t clearRx1Expected[] = {0x05,0x2C,0x02,0x00};
  expectTx(clearRx1Expected, sizeof(clearRx1Expected));
  clearTx();
  assert(!spi.clearReceiveInterrupt(2));
  assert(!spi.readReceiveBuffer(2, rxId, rxExtended, rxRemote, rxData, rxLength));
  assert(!spi.readReceiveBuffer(0, rxId, rxExtended, rxRemote, 0, rxLength));
  assert(testSpiTxLength == 0);

  clearTx();
  testSpiRxLength = 0;
  testSpiRx[1] = 0; testSpiRx[2] = 0; testSpiRx[3] = 0;
  testSpiRx[4] = 0; testSpiRx[5] = 0x09;
  testSpiRxLength = 6;
  assert(!spi.readReceiveBuffer(1, rxId, rxExtended, rxRemote, rxData, rxLength));
  const uint8_t malformedRxCleared[] = {
      0x94,0,0,0,0,0,0,0,0,0,0,0,0,0,
      0x05,0x2C,0x02,0x00};
  expectTx(malformedRxCleared, sizeof(malformedRxCleared));

  assert(testCsLowCount == testCsHighCount - 1);
  return 0;
}
