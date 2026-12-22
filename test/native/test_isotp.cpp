#include <cassert>
#include <cstdint>
#include "Transport/IsoTpTransport.h"

class FakeCan : public openobd2::ICanDriver {
public:
  bool sent = false;
  uint32_t now = 0;
  uint8_t receiveIndex = 0;

  bool begin() override { return true; }
  bool send(const openobd2::CanFrame& frame) override {
    assert(frame.id == 0x7DF);
    assert(frame.length == 8);
    assert(frame.data[0] == 2);
    assert(frame.data[1] == 1);
    assert(frame.data[2] == 0x0C);
    sent = true;
    return true;
  }
  bool receive(openobd2::CanFrame& frame, uint32_t timeoutMs) override {
    (void)timeoutMs;
    if (!sent || receiveIndex++) return false;
    frame = {};
    frame.id = 0x7E8;
    frame.length = 8;
    frame.data[0] = 4;
    frame.data[1] = 0x41;
    frame.data[2] = 0x0C;
    frame.data[3] = 0x1A;
    frame.data[4] = 0xF8;
    return true;
  }
  uint32_t millis() const override { return now; }
  void delayMs(uint8_t ms) override { now += ms; }
};

int main() {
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
  return 0;
}
