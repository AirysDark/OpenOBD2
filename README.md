# OpenOBD2

**Live firmware flasher:** https://airysdark.github.io/OpenOBD2/


Original, modular Arduino OBD-II library. No ELM327 module or firmware dependency.

## Stage 1: core scaffold

The core API, PID metadata, decoders, mock example, native tests, and an initial ELM-style text command interpreter are in place. The repository now also includes a hardware-independent ISO-TP transport for classic 8-byte CAN frames using standard 11-bit OBD-II IDs. It handles single-frame and multi-frame payloads, flow control, and bounded response reassembly. A board-specific CAN driver is still required to connect this transport to a microcontroller's CAN controller and external transceiver.

### Architecture

`Application -> OpenOBD2 client -> IsoTpTransport -> ICanDriver -> CAN controller/transceiver -> vehicle`

`ICanDriver` is the board-specific boundary. A compatible implementation for UNO R4 Minima, UNO R4 WiFi, or Keyestudio MAX can plug into the same `IsoTpTransport`; board support is not implemented yet. This removes the need for an ELM327-style protocol adapter, but not the physical CAN transceiver.

### Keyestudio MAX CAN hardware path

An MCP2515 adapter is now provided in `src/Transport/Mcp2515CanDriver.*`, with an example in `examples/KeyestudioMaxMcp2515/`. This target currently assumes the Keyestudio MAX board is Mega 2560-compatible; the prior project chats did not record an exact board SKU or MCU marking, so verify the board's silkscreen before wiring. The adapter is separate from the hardware-independent core.

This adapter uses the third-party **MCP_CAN_lib** API (`mcp_can.h`) and requires an MCP2515 controller module with a CAN transceiver. It does not mean the Keyestudio board has CAN built in.

Example wiring assumptions:
- Mega-compatible SPI: MOSI D51, MISO D50, SCK D52.
- MCP2515 chip-select: D10 in the example (configurable in code).
- MCP2515 crystal: 16 MHz in the example; set the constructor to 8 MHz if that is what the module's crystal says.
- CAN bitrate: 500 kbit/s for the standard OBD-II CAN protocol used here.
- The module must connect through a suitable automotive-protected CAN interface; do not connect GPIO directly to CAN-H/CAN-L.

Open `examples/KeyestudioMaxMcp2515/KeyestudioMaxMcp2515.ino` in the Arduino IDE, install MCP_CAN_lib, select the correct Mega-compatible board/port, and build. The example reads engine RPM only; a timeout can mean the ECU is asleep, the ignition is off, wiring/bitrate/oscillator is wrong, or the vehicle does not respond on the expected OBD CAN IDs. It has not yet been validated on a physical vehicle.

### ELM-style command interpreter (initial subset)

`src/ELM/ELMCommandInterpreter.*` accepts a complete text command line and formats a terminal-style response. The initial subset includes `ATZ`, `ATI`, `ATE0/1`, `ATL0/1`, `ATS0/1`, `ATH0/1`, `ATSP0/6`, `ATDP`, `ATDPN`, Mode 01 requests, Mode 03, and Mode 04. It is independently written and does not include copied PIC firmware. This is not yet full ELM327 conformance: `ATSP0/6` records interpreter state but does not configure the CAN driver; CAN headers are not emitted because the current transport API does not return CAN IDs. Positive ECU responses are checked for the expected service and (for Mode 01) PID before being displayed. Mode 04 can clear diagnostic information and readiness monitors, so use it only when intentionally requested.

Firmware research notes: [`docs/ELM327_FIRMWARE_RESEARCH.md`](docs/ELM327_FIRMWARE_RESEARCH.md).

### Included Mode 01 decoders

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


## GitHub Pages firmware flasher

**Open the flasher:** https://airysdark.github.io/OpenOBD2/

The page is deployed by the **Deploy OpenOBD2 flasher to GitHub Pages** workflow in `.github/workflows/deploy-flasher.yml`. In the repository settings, set **Settings → Pages → Build and deployment → Source** to **GitHub Actions**, then run that workflow from the Actions tab if the site has not been published yet.

The workflow compiles `examples/KeyestudioMaxMcp2515` for `arduino:avr:uno` and publishes the Intel HEX image for browser-based USB flashing. Use desktop Chrome or Edge with Web Serial support.

The `Drivers/` folder contains the CP210x Windows driver ZIP and self-contained PowerShell installer copied from `AirysDark/Mini-refrigerator-`. Run the installer manually on Windows if the board's USB serial port is not detected.

**Hardware assumption to verify:** the example currently targets an ATmega328P / Uno-compatible board, with MCP2515 CS on D10 and SPI on D11/D12/D13, and assumes a 16 MHz MCP2515 oscillator at 500 kbit/s. Confirm the exact board and CAN module before flashing or connecting to a vehicle. Never connect MCU GPIO directly to OBD-II CAN-H/CAN-L.

