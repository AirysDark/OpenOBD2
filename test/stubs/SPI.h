#ifndef OPENOBD2_TEST_SPI_H
#define OPENOBD2_TEST_SPI_H
#include <stdint.h>
class SPIClass {
public:
  void begin();
  uint8_t transfer(uint8_t value);
};
extern SPIClass SPI;
extern uint8_t testSpiTx[64];
extern uint8_t testSpiRx[64];
extern uint8_t testSpiTxLength;
extern uint8_t testSpiRxLength;
extern uint8_t testSpiRxIndex;
extern uint8_t testSpiBeginCount;
#endif
