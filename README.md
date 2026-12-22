# OpenOBD2

Original, modular Arduino OBD-II library. No ELM327 module or firmware dependency.

## Stage 1: core scaffold

The core API, PID metadata, decoders, mock example, native tests, and an initial ELM-style text command interpreter are in place. The repository now also includes a hardware-independent ISO-TP transport for classic 8-byte CAN frames using standard 11-bit OBD-II IDs. It handles single-frame and multi-frame payloads, flow control, and bounded response reassembly. A board-specific CAN driver is still required to connect this transport to a microcontroller's CAN controller and external transceiver.

### Architecture

`Application -> OpenOBD2 client -> IsoTpTransport -> ICanDriver -> CAN controller/transceiver -> vehicle`

`ICanDriver` is the board-specific boundary. A compatible implementation for UNO R4 Minima, UNO R4 WiFi, or Keyestudio MAX can plug into the same `IsoTpTransport`; board support is not implemented yet. This removes the need for an ELM327-style protocol adapter, but not the physical CAN transceiver.

### ELM-style command interpreter (initial subset)\n\n`src/ELM/ELMCommandInterpreter.*` accepts a complete text command line and formats a terminal-style response. The initial subset includes `ATZ`, `ATI`, `ATE0/1`, `ATL0/1`, `ATS0/1`, `ATH0/1`, `ATSP0/6`, `ATDP`, `ATDPN`, Mode 01 requests, Mode 03, and Mode 04. It is independently written and does not include copied PIC firmware. This is not yet full ELM327 conformance: `ATSP0/6` records interpreter state but does not configure the CAN driver; CAN headers are not emitted because the current transport API does not return CAN IDs. Positive ECU responses are checked for the expected service and (for Mode 01) PID before being displayed. Mode 04 can clear diagnostic information and readiness monitors, so use it only when intentionally requested.\n\nFirmware research notes: [`docs/ELM327_FIRMWARE_RESEARCH.md`](docs/ELM327_FIRMWARE_RESEARCH.md).\n\n### Included Mode 01 decoders

- PID 04 engine load
- PID 05 coolant temperature
- PID 0B intake manifold pressure
- PID 0C engine RPM
- PID 0D vehicle speed
- PID 0F intake air temperature
- PID 10 mass airflow
- PID 11 throttle position
- PID 42 control module voltage

### Build native tests

```sh
g++ -std=c++11 -Wall -Wextra -Werror -Isrc src/OpenOBD2.cpp src/Translation/Decoder.cpp src/PIDs/PIDDatabase.cpp test/native/test_main.cpp -o openobd2_tests
./openobd2_tests
```

### Status and safety

This is not yet a vehicle-ready interface. A board-specific `ICanDriver`, correct CAN bit timing, STmin handling for sub-millisecond values, automotive electrical protection, and real-vehicle validation remain. The initial ISO-TP implementation supports classic CAN with standard 11-bit IDs only; it does not implement CAN FD, extended addressing, or every ISO-TP flow-control variation. Never connect Arduino GPIO directly to OBD-II CAN pins; use an appropriate automotive-protected transceiver/interface. Mode 04 can clear emissions diagnostic information and reset readiness monitors. Mode 08 can control vehicle systems; any future write/control support must be explicitly scoped and safety-reviewed.
