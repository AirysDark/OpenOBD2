#ifndef OPENOBD2_TEST_MCP_CAN_H
#define OPENOBD2_TEST_MCP_CAN_H
#include <stdint.h>
#define MCP_ANY 0
#define MCP_NORMAL 0
#define MCP_8MHZ 0
#define MCP_16MHZ 1
#define CAN_125KBPS 1
#define CAN_250KBPS 2
#define CAN_500KBPS 3
#define CAN_1000KBPS 4
#define CAN_OK 0
#define CAN_MSGAVAIL 1

extern uint8_t testCanBeginResult;
extern uint8_t testCanBeginMode;
extern uint8_t testCanBeginBitrate;
extern uint8_t testCanBeginClock;
extern uint8_t testCanMode;
extern uint32_t testCanSentId;
extern uint8_t testCanSentExtended;
extern uint8_t testCanSentLength;
extern uint8_t testCanSentData[8];
extern uint32_t testCanReceiveId;
extern uint8_t testCanReceiveExtended;
extern uint8_t testCanReceiveRemote;
extern uint8_t testCanReceiveLength;
extern uint8_t testCanReceiveData[8];
extern uint8_t testCanHasMessage;
extern uint8_t testCanCsPin;

class MCP_CAN {
public:
  explicit MCP_CAN(uint8_t csPin) { testCanCsPin = csPin; }
  uint8_t begin(uint8_t mode, uint8_t bitrate, uint8_t clock) {
    testCanBeginMode = mode; testCanBeginBitrate = bitrate;
    testCanBeginClock = clock; return testCanBeginResult;
  }
  uint8_t setMode(uint8_t mode) { testCanMode = mode; return CAN_OK; }
  uint8_t sendMsgBuf(unsigned long id, uint8_t ext, uint8_t len, uint8_t* data) {
    testCanSentId = id; testCanSentExtended = ext; testCanSentLength = len;
    for (uint8_t i = 0; i < len && i < 8; ++i) testCanSentData[i] = data[i];
    return CAN_OK;
  }
  uint8_t checkReceive() { return testCanHasMessage ? CAN_MSGAVAIL : 0; }
  uint8_t readMsgBuf(unsigned long* id, uint8_t* len, uint8_t* data) {
    *id = testCanReceiveId;
    if (testCanReceiveExtended) *id |= 0x80000000UL;
    if (testCanReceiveRemote) *id |= 0x40000000UL;
    *len = testCanReceiveLength;
    for (uint8_t i = 0; i < *len && i < 8; ++i) data[i] = testCanReceiveData[i];
    testCanHasMessage = 0;
    return CAN_OK;
  }
};
#endif
