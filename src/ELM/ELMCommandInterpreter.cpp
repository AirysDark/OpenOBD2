#include "ELMCommandInterpreter.h"
#include <ctype.h>
#include <string.h>

namespace openobd2 {
namespace {
bool equalsIgnoreCase(const char* a, const char* b) {
  if (!a || !b) return false;
  while (*a && *b) {
    if (toupper(static_cast<unsigned char>(*a)) != toupper(static_cast<unsigned char>(*b))) return false;
    ++a; ++b;
  }
  return *a == '\0' && *b == '\0';
}
void copyText(char* out, size_t cap, const char* text) {
  if (!out || cap == 0) return;
  size_t i = 0;
  while (text[i] && i + 1 < cap) { out[i] = text[i]; ++i; }
  out[i] = '\0';
}
bool appendText(char* out, size_t cap, size_t& used, const char* text) {
  for (size_t i = 0; text[i]; ++i) {
    if (used + 1 >= cap) return false;
    out[used++] = text[i];
  }
  out[used] = '\0';
  return true;
}
}

ELMCommandInterpreter::ELMCommandInterpreter(IDiagnosticTransport& transport)
  : transport_(transport), echo_(true), linefeeds_(true), spaces_(true), headers_(false) {}

void ELMCommandInterpreter::reset() {
  echo_ = true;
  linefeeds_ = true;
  spaces_ = true;
  headers_ = false;
}

bool ELMCommandInterpreter::parseHexByte(const char* text, uint8_t& value) {
  if (!text || !text[0] || !text[1] || text[2]) return false;
  uint8_t result = 0;
  for (uint8_t i = 0; i < 2; ++i) {
    const char c = static_cast<char>(toupper(static_cast<unsigned char>(text[i])));
    uint8_t digit;
    if (c >= '0' && c <= '9') digit = static_cast<uint8_t>(c - '0');
    else if (c >= 'A' && c <= 'F') digit = static_cast<uint8_t>(c - 'A' + 10);
    else return false;
    result = static_cast<uint8_t>((result << 4) | digit);
  }
  value = result;
  return true;
}

void ELMCommandInterpreter::appendHex(char* output, size_t capacity, size_t& used, uint8_t value) {
  static const char digits[] = "0123456789ABCDEF";
  if (used + 2 >= capacity) return;
  output[used++] = digits[value >> 4];
  output[used++] = digits[value & 0x0F];
  output[used] = '\0';
}

bool ELMCommandInterpreter::processLine(const char* line, char* output, size_t capacity) {
  if (!line || !output || capacity < 4) return false;
  output[0] = '\0';
  size_t start = 0;
  while (line[start] && isspace(static_cast<unsigned char>(line[start]))) ++start;
  size_t end = strlen(line);
  while (end > start && isspace(static_cast<unsigned char>(line[end - 1]))) --end;
  if (end == start) { copyText(output, capacity, "\r\n>"); return true; }

  char command[32];
  const size_t length = end - start;
  if (length >= sizeof(command)) { copyText(output, capacity, "?\r\n>"); return true; }
  for (size_t i = 0; i < length; ++i)
    command[i] = static_cast<char>(toupper(static_cast<unsigned char>(line[start + i])));
  command[length] = '\0';

  size_t used = 0;
  if (echo_) {
    if (!appendText(output, capacity, used, command) ||
        !appendText(output, capacity, used, linefeeds_ ? "\r\n" : "\r")) return false;
  }
  char response[224];
  response[0] = '\0';
  if (command[0] == 'A' && command[1] == 'T') executeAT(command, response, sizeof(response));
  else executeOBD(command, response, sizeof(response));
  if (!appendText(output, capacity, used, response)) return false;
  if (!appendText(output, capacity, used, linefeeds_ ? "\r\n>" : "\r>")) return false;
  return true;
}

bool ELMCommandInterpreter::executeAT(const char* command, char* output, size_t capacity) {
  if (equalsIgnoreCase(command, "ATZ")) {
    reset();
    copyText(output, capacity, "OpenOBD2 v0.1");
  } else if (equalsIgnoreCase(command, "ATI")) {
    copyText(output, capacity, "OpenOBD2 ELM-compatible interpreter");
  } else if (equalsIgnoreCase(command, "ATE0")) { echo_ = false; copyText(output, capacity, "OK"); }
  else if (equalsIgnoreCase(command, "ATE1")) { echo_ = true; copyText(output, capacity, "OK"); }
  else if (equalsIgnoreCase(command, "ATL0")) { linefeeds_ = false; copyText(output, capacity, "OK"); }
  else if (equalsIgnoreCase(command, "ATL1")) { linefeeds_ = true; copyText(output, capacity, "OK"); }
  else if (equalsIgnoreCase(command, "ATS0")) { spaces_ = false; copyText(output, capacity, "OK"); }
  else if (equalsIgnoreCase(command, "ATS1")) { spaces_ = true; copyText(output, capacity, "OK"); }
  else if (equalsIgnoreCase(command, "ATH0")) {
    if (transport_.supportsResponseCanId()) { headers_ = false; copyText(output, capacity, "OK"); }
    else copyText(output, capacity, "?");
  } else if (equalsIgnoreCase(command, "ATH1")) {
    if (transport_.supportsResponseCanId()) { headers_ = true; copyText(output, capacity, "OK"); }
    else copyText(output, capacity, "?");
  }
  else if (equalsIgnoreCase(command, "ATSP6")) {
    copyText(output, capacity, transport_.setProtocol(6) ? "OK" : "?");
  } else if (equalsIgnoreCase(command, "ATSP0")) {
    // Automatic protocol detection is not implemented.
    copyText(output, capacity, "?");
  } else if (equalsIgnoreCase(command, "ATDPN")) {
    uint8_t protocol = 0;
    if (transport_.getProtocol(protocol) && protocol == 6) copyText(output, capacity, "6");
    else copyText(output, capacity, "?");
  } else if (equalsIgnoreCase(command, "ATDP")) {
    uint8_t protocol = 0;
    if (transport_.getProtocol(protocol) && protocol == 6)
      copyText(output, capacity, "ISO 15765-4 (CAN 11/500)");
    else copyText(output, capacity, "?");
  } else copyText(output, capacity, "?");
  return true;
}

bool ELMCommandInterpreter::executeOBD(const char* command, char* output, size_t capacity) {
  const size_t n = strlen(command);
  if (n < 2 || (n & 1U) != 0 || n > 12) { copyText(output, capacity, "?"); return true; }
  uint8_t request[6];
  uint8_t requestLength = 0;
  for (size_t i = 0; i < n; i += 2) {
    char pair[3] = {command[i], command[i + 1], '\0'};
    if (!parseHexByte(pair, request[requestLength])) { copyText(output, capacity, "?"); return true; }
    ++requestLength;
  }
  if (request[0] != 0x01 && request[0] != 0x03 && request[0] != 0x04) {
    copyText(output, capacity, "?"); return true;
  }
  if (request[0] == 0x01 && requestLength != 2) { copyText(output, capacity, "?"); return true; }
  if (request[0] != 0x01 && requestLength != 1) { copyText(output, capacity, "?"); return true; }

  uint8_t response[64];
  uint8_t responseLength = 0;
  if (!transport_.exchange(request, requestLength, response, sizeof(response), responseLength, 1000)) {
    copyText(output, capacity, "NO DATA"); return true;
  }
  if (responseLength == 0 || responseLength > sizeof(response)) {
    copyText(output, capacity, "DATA ERROR"); return true;
  }

  // Reject unrelated or malformed positive responses before displaying them.
  // A negative diagnostic response (0x7F) is retained as raw hex so callers
  // can inspect the ECU's service and negative-response code.
  if (response[0] != 0x7F) {
    const uint8_t expectedService = static_cast<uint8_t>(request[0] + 0x40U);
    if (response[0] != expectedService) {
      copyText(output, capacity, "DATA ERROR"); return true;
    }
    if (request[0] == 0x01 &&
        (responseLength < 2 || response[1] != request[1])) {
      copyText(output, capacity, "DATA ERROR"); return true;
    }
    if (request[0] == 0x03 && responseLength < 1) {
      copyText(output, capacity, "DATA ERROR"); return true;
    }
  } else if (responseLength < 3) {
    copyText(output, capacity, "DATA ERROR"); return true;
  }

  size_t used = 0;
  if (headers_) {
    uint32_t canId = 0;
    if (!transport_.getLastResponseCanId(canId) || canId > 0x7FFU) {
      copyText(output, capacity, "DATA ERROR");
      return true;
    }
    static const char digits[] = "0123456789ABCDEF";
    const size_t headerLength = spaces_ ? 5U : 4U;
    if (capacity < headerLength) { copyText(output, capacity, "BUFFER FULL"); return true; }
    output[used++] = digits[(canId >> 8U) & 0x0FU];
    output[used++] = digits[(canId >> 4U) & 0x0FU];
    output[used++] = digits[canId & 0x0FU];
    if (spaces_) output[used++] = ' ';
    output[used] = '\0';
  }
  for (uint8_t i = 0; i < responseLength; ++i) {
    if (i && spaces_) {
      if (used + 1 >= capacity) { copyText(output, capacity, "BUFFER FULL"); return true; }
      output[used++] = ' ';
    }
    if (used + 2 >= capacity) { copyText(output, capacity, "BUFFER FULL"); return true; }
    appendHex(output, capacity, used, response[i]);
  }
  output[used] = '\0';
  return true;
}
} // namespace openobd2
