#ifndef OPENOBD2_PID_DATABASE_H
#define OPENOBD2_PID_DATABASE_H
#include <stdint.h>
namespace openobd2 {
struct PIDDescriptor { uint8_t mode; uint8_t pid; uint8_t responseBytes; const char* name; const char* units; };
const PIDDescriptor* findPID(uint8_t mode, uint8_t pid);
// Return the descriptor at a stable database index, or null when index is out of range.
const PIDDescriptor* pidAt(uint8_t index);
uint8_t pidCount();
}
#endif
