# OpenOBD2

**Live firmware flasher:** https://airysdark.github.io/OpenOBD2/

Original, modular Arduino OBD-II library. It does not depend on ELM327 hardware or firmware.

## Stage 1: core scaffold

The core API, PID metadata, decoders, mock example, native tests, and an initial ELM-style text command interpreter are in place. The repository includes a hardware-independent ISO-TP transport for classic 8-byte CAN frames using standard 11-bit OBD-II IDs. It handles single-frame and multi-frame payloads, flow control, and bounded response reassembly.

### Architecture

`Application -> OpenOBD2 client -> IsoTpTransport -> ICanDriver -> CAN controller/transceiver -> vehicle`

`ICanDriver` is the board-specific boundary. A concrete MCP2515 adapter is included for the Keyestudio MAX example. Adapters for UNO R4 Minima and UNO R4 WiFi are not yet implemented. The library avoids an ELM327-style hardware adapter, but still requires a suitable CAN controller and physical CAN transceiver.

### Keyestudio MAX + MCP2515 example

The example at `examples/KeyestudioMaxMcp2515/` currently targets a **Keyestudio MAX KS0500/KS0501 ATmega328P / Uno-compatible configuration**. The firmware workflow compiles it with the Arduino AVR Uno target (`arduino:avr:uno`). Confirm the exact board SKU and MCU marking before flashing; this build is not for a Mega 2560 / ATmega2560 target.

Hardware assumptions:
- Uno-compatible SPI: SCK D13, MISO D12, MOSI D11.
- MCP2515 chip-select: D10 by default; configurable in the example.
- MCP2515 oscillator: 16 MHz by default; change the constructor to 8 MHz if that matches the module.
- CAN bitrate: 500 kbit/s.
- Use an automotive-protected CAN interface. Never connect MCU GPIO directly to OBD-II CAN-H/CAN-L.

The adapter uses the third-party `MCP_CAN_lib` API (`mcp_can.h`). The Keyestudio board does not thereby gain built-in CAN; an MCP2515 CAN controller module with a transceiver is required. The example polls engine RPM once per second. It has been compile-tested, but has not been validated on a physical vehicle. A timeout can mean the ECU is asleep, ignition is off, wiring/bitrate/oscillator is wrong, or the vehicle does not respond on the expected OBD-II CAN IDs.

### ELM-style command interpreter (initial subset)

`src/ELM/ELMCommandInterpreter.*` accepts a complete text command line and formats a terminal-style response. The initial subset includes `ATZ`, `ATI`, `ATE0/1`, `ATL0/1`, `ATS0/1`, `ATH0/1`, `ATSP0/6`, `ATDP`, `ATDPN`, Mode 01 requests, Mode 03, and Mode 04. This is independently written and does not include copied PIC firmware. It is not yet full ELM327 conformance: `ATSP0/6` records interpreter state but does not configure the CAN driver; CAN headers are not emitted because the current transport API does not return CAN IDs. Positive ECU responses are checked for the expected service and (for Mode 01) PID before being displayed. Mode 04 can clear diagnostic information and reset readiness monitors, so use it only when intentionally requested.

Firmware research notes: [`docs/ELM327_FIRMWARE_RESEARCH.md`](docs/ELM327_FIRMWARE_RESEARCH.md).

### Included Mode 01 decoders

- PID 04 engine load
- PID 05 coolant temperature
- PID 0A fuel pressure
- PID 0B intake manifold pressure
- PID 0C engine RPM
- PID 0D vehicle speed
- PID 0E timing advance
- PID 0F intake air temperature
- PID 10 mass airflow
- PID 11 throttle position
- PID 2F fuel tank level
- PID 42 control module voltage
- PID 46 ambient air temperature

Supported-PID bitmap helpers are also available to query which Mode 01 PIDs an ECU reports as supported.

### Build native tests

```sh
g++ -std=c++11 -Wall -Wextra -Werror -Isrc src/OpenOBD2.cpp src/Translation/Decoder.cpp src/PIDs/PIDDatabase.cpp src/Transport/IsoTpTransport.cpp test/native/test_main.cpp -o openobd2_tests
./openobd2_tests
```

GitHub Actions also compiles and runs the core, ISO-TP, ELM interpreter, and MCP2515 adapter tests.

### GitHub Pages firmware flasher

**Open the flasher:** https://airysdark.github.io/OpenOBD2/

GitHub Pages is configured to publish from the `main` branch and `/docs` folder. Keep that source configuration; the Actions workflow validates the page and firmware file rather than taking over Pages deployment.

The firmware build workflow compiles `examples/KeyestudioMaxMcp2515` for `arduino:avr:uno`, publishes the resulting Intel HEX image to `docs/firmware.hex`, and uploads a downloadable workflow artifact. Use desktop Chrome or Microsoft Edge with Web Serial support to use the browser flasher.

The `Drivers/` folder contains the CP210x Windows driver ZIP and self-contained PowerShell installer copied from `AirysDark/Mini-refrigerator-`. Run the installer manually on Windows if the board's USB serial port is not detected.

### Status and safety

This is not yet a vehicle-ready interface. UNO R4 Minima and UNO R4 WiFi CAN adapters, real-vehicle validation, automotive electrical protection review, and hardware-specific verification remain outstanding. The current ISO-TP implementation supports classic CAN with standard 11-bit IDs only; it does not implement CAN FD, extended addressing, or every ISO-TP flow-control variation. the MCP2515 adapter implements microsecond delays for the ISO-TP 100–900 µs STmin range and rejects reserved STmin encodings. Never connect Arduino GPIO directly to OBD-II CAN pins; use an appropriate automotive-protected interface. Mode 04 can clear emissions diagnostic information and reset readiness monitors. Mode 08 can control vehicle systems; any future write/control support must be explicitly scoped and safety-reviewed.
