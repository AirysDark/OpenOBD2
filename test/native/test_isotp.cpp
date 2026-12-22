#include <cassert>
#include <cstdint>
#include "Transport/IsoTpTransport.h"

class FakeCan : public openobd2::ICanDriver {
public:
  openobd2::CanFrame queue[8] = {};
  uint8_t queued = 0;
  uint8_t readIndex = 0;
  uint32_t now = 0;
  uint32_t delayedUs = 0;
  uint8_t flowControlStmin = 0;
  bool flowControlRemote = false;
  bool flowControlExtended = false;
  uint8_t flowControlLength = 8;
  bool injectMalformedResponses = false;
  uint8_t flowControlWaitFrames = 0;
  uint8_t flowControlFinalStatus = 0;
  uint8_t sentConsecutiveFrames = 0;

  bool begin() override { return true; }

  void enqueue(uint32_t id, const uint8_t* bytes, uint8_t length) {
    assert(queued < 8);
    openobd2::CanFrame& frame = queue[queued++];
    frame = {};
    frame.id = id;
    frame.length = 8;
    for (uint8_t i = 0; i < length && i < 8; ++i) frame.data[i] = bytes[i];
  }

  bool send(const openobd2::CanFrame& frame) override {
    assert(frame.id == 0x7DF);
    assert(frame.length == 8);
    const uint8_t pciType = frame.data[0] >> 4U;
    if (pciType == 0) {
      assert(frame.data[0] == 2);
      assert(frame.data[1] == 1);
      assert(frame.data[2] == 0x0C);
      const uint8_t response[] = {4, 0x41, 0x0C, 0x1A, 0xF8};
      if (injectMalformedResponses) {
        enqueue(0x7E8, response, sizeof(response));
        queue[queued - 1].remote = true;
        enqueue(0x7E8, response, sizeof(response));
        queue[queued - 1].extended = true;
        enqueue(0x800, response, sizeof(response));
      }
      enqueue(0x7E8, response, sizeof(response));
    } else if (pciType == 1) {
      const uint8_t unrelatedFc[] = {0x30, 0, 0};
      const uint8_t waitFc[] = {0x31, 0, 0};
      const uint8_t validFc[] = {
          static_cast<uint8_t>(0x30U | flowControlFinalStatus), 0, flowControlStmin};
      enqueue(0x123, unrelatedFc, sizeof(unrelatedFc));
      for (uint8_t i = 0; i < flowControlWaitFrames; ++i)
        enqueue(0x7E8, waitFc, sizeof(waitFc));
      enqueue(0x7E8, validFc, sizeof(validFc));
      queue[queued - 1].remote = flowControlRemote;
      queue[queued - 1].extended = flowControlExtended;
      queue[queued - 1].length = flowControlLength;
    } else if (pciType == 2) {
      ++sentConsecutiveFrames;
      const uint8_t response[] = {4, 0x41, 0x0C, 0x1A, 0xF8};
      enqueue(0x7E8, response, sizeof(response));
    }
    return true;
  }

  bool receive(openobd2::CanFrame& frame, uint32_t timeoutMs) override {
    (void)timeoutMs;
    if (readIndex >= queued) return false;
    frame = queue[readIndex++];
    return true;
  }

  uint32_t millis() const override { return now; }
  void delayMs(uint8_t ms) override { now += ms; }
  void delayUs(uint16_t us) override { delayedUs += us; }
};

int main() {
  // Frame-level CAN validation is independent of the physical CAN controller.
  {
    openobd2::CanFrame frame = {};
    frame.id = 0x7DF;
    frame.length = 8;
    assert(openobd2::isValidClassicCanFrame(frame));
    frame.id = 0x800;
    assert(!openobd2::isValidClassicCanFrame(frame));
    frame.id = 0x7DF;
    frame.length = 9;
    assert(!openobd2::isValidClassicCanFrame(frame));
    frame.extended = true;
    frame.id = 0x1FFFFFFF;
    frame.length = 8;
    assert(openobd2::isValidClassicCanFrame(frame));
    frame.id = 0x20000000;
    assert(!openobd2::isValidClassicCanFrame(frame));
  }

  // Reject invalid standard-CAN addressing before transmitting any frames.
  {
    FakeCan can;
    openobd2::IsoTpConfig config;
    config.requestId = 0x800;
    openobd2::IsoTpTransport transport(can, config);
    const uint8_t request[] = {0x01, 0x0C};
    uint8_t response[8] = {};
    uint8_t responseLength = 0;
    assert(!transport.exchange(request, sizeof(request), response,
                               sizeof(response), responseLength, 100));
    assert(can.queued == 0);
  }

  {
    FakeCan can;
    openobd2::IsoTpConfig config;
    config.responseIdMin = 0x7F0;
    config.responseIdMax = 0x7E8;
    openobd2::IsoTpTransport transport(can, config);
    const uint8_t request[] = {0x01, 0x0C};
    uint8_t response[8] = {};
    uint8_t responseLength = 0;
    assert(!transport.exchange(request, sizeof(request), response,
                               sizeof(response), responseLength, 100));
    assert(can.queued == 0);
  }

  {
    FakeCan can;
    openobd2::IsoTpTransport transport(can);
    const uint8_t request[] = {0x01, 0x0C};
    uint8_t response[8] = {};
    uint8_t responseLength = 0;
    assert(transport.exchange(request, sizeof(request), response,
                              sizeof(response), responseLength, 100));
    assert(responseLength == 4);
    assert(response[0] == 0x41 && response[1] == 0x0C);
    assert(response[2] == 0x1A && response[3] == 0xF8);
  }

  {
    FakeCan can;
    can.injectMalformedResponses = true;
    openobd2::IsoTpTransport transport(can);
    const uint8_t request[] = {0x01, 0x0C};
    uint8_t response[8] = {};
    uint8_t responseLength = 0;
    // Ignore remote, extended-ID and out-of-range response frames; accept the
    // following valid standard-ID response instead.
    assert(transport.exchange(request, sizeof(request), response,
                              sizeof(response), responseLength, 100));
    assert(responseLength == 4);
    assert(response[0] == 0x41 && response[1] == 0x0C);
  }

  {
    FakeCan can;
    can.flowControlWaitFrames = 1;  // WAIT must be followed by CTS.
    openobd2::IsoTpTransport transport(can);
    const uint8_t request[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    uint8_t response[8] = {};
    uint8_t responseLength = 0;
    assert(transport.exchange(request, sizeof(request), response,
                              sizeof(response), responseLength, 100));
    assert(can.sentConsecutiveFrames == 1);
  }

  {
    FakeCan can;
    can.flowControlWaitFrames = 4;  // More than three WAIT frames must abort.
    openobd2::IsoTpTransport transport(can);
    const uint8_t request[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    uint8_t response[8] = {};
    uint8_t responseLength = 0;
    assert(!transport.exchange(request, sizeof(request), response,
                               sizeof(response), responseLength, 100));
    assert(can.sentConsecutiveFrames == 0);
  }

  {
    FakeCan can;
    can.flowControlFinalStatus = 2;  // Flow-control overflow must abort.
    openobd2::IsoTpTransport transport(can);
    const uint8_t request[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    uint8_t response[8] = {};
    uint8_t responseLength = 0;
    assert(!transport.exchange(request, sizeof(request), response,
                               sizeof(response), responseLength, 100));
    assert(can.sentConsecutiveFrames == 0);
  }

  {
    FakeCan can;
    can.flowControlStmin = 0xF3;  // 300 microseconds between frames.
    openobd2::IsoTpTransport transport(can);
    const uint8_t request[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    uint8_t response[8] = {};
    uint8_t responseLength = 0;
    assert(transport.exchange(request, sizeof(request), response,
                              sizeof(response), responseLength, 100));
    assert(can.sentConsecutiveFrames == 1);
    assert(can.delayedUs == 300);
    assert(responseLength == 4);
    assert(response[0] == 0x41 && response[1] == 0x0C);
  }

  {
    FakeCan can;
    can.flowControlRemote = true;  // Remote frames cannot carry ISO-TP flow control.
    openobd2::IsoTpTransport transport(can);
    const uint8_t request[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    uint8_t response[8] = {};
    uint8_t responseLength = 0;
    assert(!transport.exchange(request, sizeof(request), response,
                               sizeof(response), responseLength, 100));
    assert(can.sentConsecutiveFrames == 0);
  }

  {
    FakeCan can;
    can.flowControlExtended = true;  // Extended-ID frames are outside this transport.
    openobd2::IsoTpTransport transport(can);
    const uint8_t request[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    uint8_t response[8] = {};
    uint8_t responseLength = 0;
    assert(!transport.exchange(request, sizeof(request), response,
                               sizeof(response), responseLength, 100));
    assert(can.sentConsecutiveFrames == 0);
  }

  {
    FakeCan can;
    can.flowControlLength = 7;  // Truncated control frames must be ignored.
    openobd2::IsoTpTransport transport(can);
    const uint8_t request[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    uint8_t response[8] = {};
    uint8_t responseLength = 0;
    assert(!transport.exchange(request, sizeof(request), response,
                               sizeof(response), responseLength, 100));
    assert(can.sentConsecutiveFrames == 0);
  }

  {
    FakeCan can;
    can.flowControlStmin = 0xF0;  // Reserved STmin must be rejected.
    openobd2::IsoTpTransport transport(can);
    const uint8_t request[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    uint8_t response[8] = {};
    uint8_t responseLength = 0;
    assert(!transport.exchange(request, sizeof(request), response,
                               sizeof(response), responseLength, 100));
  }
  return 0;
}
