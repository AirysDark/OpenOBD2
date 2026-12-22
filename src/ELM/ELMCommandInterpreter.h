#ifndef OPENOBD2_ELM_COMMAND_INTERPRETER_H
#define OPENOBD2_ELM_COMMAND_INTERPRETER_H

#include <stddef.h>
#include <stdint.h>
#include "../Transport/IDiagnosticTransport.h"

namespace openobd2 {

// A small, host-testable ELM-style text command interpreter.
// One complete command line is passed to processLine(); output includes CRLF
// and the familiar '>' prompt. Vehicle transport remains independently injected.
class ELMCommandInterpreter {
public:
  explicit ELMCommandInterpreter(IDiagnosticTransport& transport);

  // Returns false only for invalid output arguments. Unsupported commands are
  // returned as "?" rather than treated as a transport failure.
  bool processLine(const char* line, char* output, size_t outputCapacity);

  void reset();

private:
  IDiagnosticTransport& transport_;
  bool echo_;
  bool linefeeds_;
  bool spaces_;
  bool headers_;
  uint8_t protocol_; // 0 = automatic selection request, 6 = ISO 15765-4 11-bit/500 kbit/s

  bool executeAT(const char* command, char* output, size_t capacity);
  bool executeOBD(const char* command, char* output, size_t capacity);
  static void appendHex(char* output, size_t capacity, size_t& used, uint8_t value);
  static bool parseHexByte(const char* text, uint8_t& value);
};

} // namespace openobd2
#endif
