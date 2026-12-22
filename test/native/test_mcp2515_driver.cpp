#include <cassert>
#include <cstdint>
#include "Transport/Mcp2515CanDriver.h"

uint32_t testNow = 0;
uint32_t testDelayedUs = 0;
uint8_t testCanBeginResult = 0;
uint8_t testCanBeginMode = 255;
uint8_t testCanBeginBitrate = 0;
uint8_t testCanBeginClock = 255;
uint8_t testCanMode = 255;
uint32_t testCanSentId = 0;
uint8_t testCanSentExtended = 0;
uint8_t testCanSentLength = 0;
uint8_t testCanSentData[8] = {};
uint32_t testCanReceiveId = 0;
uint8_t testCanReceiveExtended = 0;
uint8_t testCanReceiveRemote = 0;
uint8_t testCanReceiveLength = 0;
uint8_t testCanReceiveData[8] = {};
uint8_t testCanHasMessage = 0;
uint8_t testCanCsPin = 255;

uint32_t millis() { return testNow; }
void delay(uint32_t durationMs) { testNow += durationMs; }
void delayMicroseconds(uint32_t durationUs) { testDelayedUs += durationUs; }

int main() {
  openobd2::Mcp2515CanDriver driver(10, 16000000UL, 500);
  assert(driver.begin());
  assert(testCanCsPin == 10);
  assert(testCanBeginMode == MCP_ANY);
  assert(testCanBeginBitrate == CAN_500KBPS);
  assert(testCanBeginClock == MCP_16MHZ);
  assert(testCanMode == MCP_NORMAL);

  driver.delayUs(700);
  assert(testDelayedUs == 700);

  openobd2::CanFrame tx = {};
  tx.id = 0x7DF;
  tx.length = 2;
  tx.data[0] = 0x01;
  tx.data[1] = 0x0C;
  assert(driver.send(tx));
  assert(testCanSentId == 0x7DF);
  assert(testCanSentLength == 2);
  assert(testCanSentData[0] == 0x01 && testCanSentData[1] == 0x0C);

  // Failed reinitialization must invalidate a previously active driver.
  testCanBeginResult = 1;
  assert(!driver.begin());
  assert(!driver.send(tx));
  testCanBeginResult = CAN_OK;
  assert(driver.begin());

  testCanReceiveId = 0x7E8;
  testCanReceiveLength = 4;
  testCanReceiveData[0] = 0x04;
  testCanReceiveData[1] = 0x41;
  testCanReceiveData[2] = 0x0C;
  testCanReceiveData[3] = 0x1A;
  testCanHasMessage = 1;
  openobd2::CanFrame rx = {};
  assert(driver.receive(rx, 10));
  assert(rx.id == 0x7E8 && rx.length == 4);
  assert(rx.data[0] == 0x04 && rx.data[1] == 0x41);
  assert(!rx.extended && !rx.remote);

  testCanReceiveId = 0x18DAF110UL;
  testCanReceiveExtended = 1;
  testCanHasMessage = 1;
  assert(driver.receive(rx, 10));
  assert(rx.id == 0x18DAF110UL && rx.extended && !rx.remote);

  testCanReceiveId = 0x7E8;
  testCanReceiveExtended = 0;
  testCanReceiveRemote = 1;
  testCanHasMessage = 1;
  assert(driver.receive(rx, 10));
  assert(rx.id == 0x7E8 && rx.remote && !rx.extended);
  testCanReceiveRemote = 0;

  tx.id = 0x2000;
  assert(!driver.send(tx));
  tx.id = 0x7DF;
  tx.length = 9;
  assert(!driver.send(tx));

  openobd2::Mcp2515CanDriver invalidClock(10, 12000000UL, 500);
  assert(!invalidClock.begin());
  openobd2::Mcp2515CanDriver invalidRate(10, 16000000UL, 333);
  assert(!invalidRate.begin());
  return 0;
}
