#include <cassert>
#include <cstring>
#include <iostream>
#include "ELM/ELMCommandInterpreter.h"

class FakeTransport : public openobd2::IDiagnosticTransport {
public:
  bool fail = false;
  bool wrongPid = false;
  uint8_t selectedProtocol = 6;
  bool protocolSupported = true;
  bool canIdSupported = true;
  uint32_t responseCanId = 0x7E8;
  bool setProtocol(uint8_t protocol) override {
    if (!protocolSupported || protocol != 6) return false;
    selectedProtocol = protocol;
    return true;
  }
  bool supportsResponseCanId() const override { return canIdSupported; }
  bool getLastResponseCanId(uint32_t& canId) const override {
    if (!canIdSupported) return false;
    canId = responseCanId;
    return true;
  }
  bool getProtocol(uint8_t& protocol) const override {
    if (!protocolSupported) return false;
    protocol = selectedProtocol;
    return true;
  }
  bool exchange(const uint8_t* q, uint8_t n, uint8_t* r, uint8_t cap,
                uint8_t& len, uint32_t) override {
    if (fail || !q || !r || cap < 4) return false;
    if (n == 2 && q[0] == 0x01 && q[1] == 0x0C) {
      r[0]=0x41; r[1]=wrongPid ? 0x0D : 0x0C; r[2]=0x1A; r[3]=0xF8; len=4; return true;
    }
    if (n == 1 && q[0] == 0x03) {
      r[0]=0x43; r[1]=0x01; r[2]=0x33; r[3]=0; len=4; return true;
    }
    return false;
  }
};

int main() {
  FakeTransport transport;
  openobd2::ELMCommandInterpreter elm(transport);
  char out[192];
  assert(elm.processLine("ATI", out, sizeof(out)));
  assert(std::strstr(out, "OpenOBD2 ELM-compatible interpreter") != nullptr);
  assert(elm.processLine("ATE0", out, sizeof(out)));
  assert(std::strstr(out, "OK") != nullptr);
  assert(elm.processLine("010C", out, sizeof(out)));
  assert(std::strstr(out, "41 0C 1A F8") != nullptr);
  transport.wrongPid = true;
  assert(elm.processLine("010C", out, sizeof(out)));
  assert(std::strstr(out, "DATA ERROR") != nullptr);
  transport.wrongPid = false;
  assert(elm.processLine("ATS0", out, sizeof(out)));
  assert(elm.processLine("010C", out, sizeof(out)));
  assert(std::strstr(out, "410C1AF8") != nullptr);
  transport.fail = true;
  assert(elm.processLine("010C", out, sizeof(out)));
  assert(std::strstr(out, "NO DATA") != nullptr);
  transport.fail = false;
  assert(elm.processLine("ATSP6", out, sizeof(out)));
  assert(std::strstr(out, "OK") != nullptr);
  assert(elm.processLine("ATDPN", out, sizeof(out)));
  assert(std::strstr(out, "6") != nullptr);
  assert(elm.processLine("ATDP", out, sizeof(out)));
  assert(std::strstr(out, "ISO 15765-4 (CAN 11/500)") != nullptr);
  assert(elm.processLine("ATSP0", out, sizeof(out)));
  assert(std::strstr(out, "?") != nullptr);
  transport.protocolSupported = false;
  assert(elm.processLine("ATDPN", out, sizeof(out)));
  assert(std::strstr(out, "?") != nullptr);
  transport.protocolSupported = true;
  assert(elm.processLine("ATS1", out, sizeof(out)));
  assert(elm.processLine("ATH1", out, sizeof(out)));
  assert(std::strstr(out, "OK") != nullptr);
  assert(elm.processLine("010C", out, sizeof(out)));
  assert(std::strstr(out, "7E8 41 0C 1A F8") != nullptr);
  assert(elm.processLine("ATS0", out, sizeof(out)));
  assert(elm.processLine("010C", out, sizeof(out)));
  assert(std::strstr(out, "7E8410C1AF8") != nullptr);
  assert(elm.processLine("ATH0", out, sizeof(out)));
  assert(std::strstr(out, "OK") != nullptr);
  assert(elm.processLine("010C", out, sizeof(out)));
  assert(std::strstr(out, "7E8") == nullptr);
  transport.canIdSupported = false;
  assert(elm.processLine("ATH1", out, sizeof(out)));
  assert(std::strstr(out, "?") != nullptr);
  transport.canIdSupported = true;
  assert(elm.processLine("03", out, sizeof(out)));
  assert(std::strstr(out, "43") != nullptr);
  assert(elm.processLine("ATZ", out, sizeof(out)));
  assert(std::strstr(out, "OpenOBD2 v0.1") != nullptr);
  assert(elm.processLine("INVALID", out, sizeof(out)));
  assert(std::strstr(out, "?") != nullptr);
  std::cout << "ELM interpreter tests passed\n";
}
