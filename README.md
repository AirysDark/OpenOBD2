# OpenOBD2

**Live firmware flasher:** https://airysdark.github.io/OpenOBD2/

OpenOBD2 is an original, modular Arduino OBD-II library. It does not depend on ELM327 hardware or firmware. The goal is to build a reusable OBD-II stack with separate CAN hardware, ISO-TP transport, request handling, PID metadata/decoding, and diagnostics.

## Project requirement: OpenOBD2 is Arduino firmware

**OpenOBD2 is firmware flashed directly onto the Arduino board itself.** The intended user connection is CAN-H and CAN-L straight to the OpenOBD2 board's CAN connection. The user should not need a separate ELM327 adapter or a plug-in MCP2515 adapter module.

**Signal translation is part of OpenOBD2 firmware.** The firmware must process the received CAN data, handle CAN frames and ISO-TP, issue OBD-II requests, validate ECU responses, and translate PID payloads into useful values. No external adapter or external software is to perform the CAN/OBD-II protocol translation on OpenOBD2's behalf.

The final product is intended to be one integrated board that accepts the vehicle CAN connection directly. Keep the physical signal-acquisition function distinct from the firmware's protocol and data translation: the board must provide a compatible way for the Arduino to receive the electrical CAN signal, while OpenOBD2 firmware performs the CAN/ISO-TP/OBD-II processing. Do not describe the intended setup as requiring the user to attach a separate adapter.

This is the project requirement, not a claim that the current prototype has already been verified on physical CAN hardware. Native tests and firmware compilation validate software/build behaviour only; real electrical reception and vehicle communication remain unverified until bench-tested.

## Software CAN decoding investigation

OpenOBD2 is now developing a software CAN-decoding path alongside the existing prototype MCP2515 driver. The aim is to keep CAN framing, ISO-TP, OBD-II requests/responses, and PID translation in firmware and avoid requiring a separate plug-in CAN adapter module.

The first reusable software primitives are implemented in `src/Transport/SoftwareCanDecoder.{h,cpp}`:
- CAN 2.0 bit de-stuffing for a caller-selected region ending at the CRC sequence.
- CAN CRC-15 calculation using polynomial `0x4599`.
- Validation and extraction of standard 11-bit classic CAN **data frames** from a de-stuffed SOF-through-CRC bit sequence, including DLC and CRC checks.
- `decodeRawStandardFrame()` now accepts a complete stuffed standard data-frame bitstream from SOF through EOF. It removes stuffing through CRC, checks the CRC delimiter, accepts either ACK-slot value, validates ACK delimiter and all seven EOF bits, then returns the decoded `CanFrame`.
- `SoftwareCanFrameBuffer` provides a fixed-capacity, allocation-free collector for a timing layer that supplies sampled logic bits. It ignores recessive idle until SOF, buffers bits, rejects overflow, and decodes when the caller explicitly signals the frame boundary. It does **not** provide GPIO sampling, bit timing, or automatic EOF detection.
- `SoftwareCanTiming` adds a portable timer-tick plan for a selected timer frequency, bitrate, and sample point. It validates the configuration and calculates bit/sample offsets (for example, 16 MHz at 500 kbit/s gives 32 timer ticks per bit and a 24-tick sample offset at 75%). It does **not** schedule hardware timers, capture bus edges, recover clock phase, or prove that the MCU can meet the real-time deadline.
- Native tests build valid synthetic frames, add CAN stuffing and trailer bits, verify payload extraction, and check CRC/trailer corruption. The native CI workflow compiles and runs these tests.

Reference projects informed the direction: [can2040](https://github.com/KevinOConnor/can2040) demonstrates software CAN-controller logic on RP2040/RP2350, while [VanBus](https://github.com/0xCAFEDECAF/VanBus) documents a receive-only resistor/GPIO experiment for the different VAN vehicle bus. The transferable ideas are software frame processing and testable bit-level stages—not copying a VAN circuit as an automotive CAN interface.

**Scope limitation:** these primitives are not yet a complete bit-banged CAN driver. They do not sample GPIO, synchronize to live bus edges, perform hard real-time timer scheduling, validate CRC delimiter/ACK/EOF at the electrical receiver, arbitrate or transmit frames, handle error frames/bus-off, or connect to `ICanDriver`. They are a tested software foundation, not evidence of working physical CAN communication. At 500 kbit/s a bit is 2 µs (32 CPU cycles on a 16 MHz ATmega328P), so real-time sampling on UNO R3/Keyestudio MAX remains a significant feasibility test.

No plug-in adapter is part of the intended final user setup. The board must nevertheless have a safe electrical method to sense the differential CAN bus and drive it for transmission. A standard CAN transceiver is the conventional solution; a discrete alternative must be separately designed and bench-validated. A resistor divider alone is not established as a reliable, bidirectional automotive CAN interface. Do not connect unprotected vehicle CAN wires directly to Arduino GPIO.

See [Software CAN decoder design](docs/SOFTWARE_CAN_DECODER_DESIGN.md) for implementation details, source inspirations, limitations, and the next test gates.
 
## Current project status

**Stage 1 — core scaffold and initial transport: implemented; active development continues.**

| Area | Current state |
|---|---|
| Core request API and response validation | Implemented; native-tested |
| Mode 01 PID metadata and decoders | Implemented for the listed PIDs below |
| Supported-PID bitmap queries | Implemented |
| ISO-TP over classic CAN, standard 11-bit IDs | Initial implementation; native-tested |
| Classic CAN frame validation | Added for standard 11-bit and extended 29-bit frame bounds; native-tested |
| ELM-style text command interpreter | Initial command subset; native-tested; explicit protocol 6 selection/reporting is supported when the transport advertises it |
| Keyestudio MAX firmware build | Arduino AVR Uno target compiles in GitHub Actions |
| Browser firmware flasher | Published through GitHub Pages; physical USB flashing not yet verified |
| Supported boards | Arduino Uno R3 and Keyestudio MAX only |
| Real vehicle testing | Not yet performed |

Recent CI checks are available from the repository's Actions tab. Native tests and AVR compilation verify software/build compatibility only; they do not validate a physical CAN board or vehicle connection.
- GitHub Pages is configured to deploy through **GitHub Actions**, not directly from `main` → `/docs`. The deployment workflow is kept separate from native tests and firmware compilation.

## Architecture

`Application -> OpenOBD2 client -> IsoTpTransport -> ICanDriver -> CAN controller/transceiver -> vehicle`

The `ICanDriver` interface is the hardware boundary. The target is a direct vehicle connection without an ELM327 or a separate MCP2515 adapter module. The Uno R3's ATmega328P and a standard ATmega328P-based Keyestudio MAX do not have a built-in CAN controller. A compatible physical-layer signal interface is required. A conventional CAN transceiver is the standard approach; the software-controller/discrete-front-end path is being investigated to avoid requiring a plug-in controller module. The ATmega328P has no built-in CAN controller, so a software controller would have to meet real-time timing, arbitration, CRC, acknowledgement, and error-handling requirements itself. Frame validation and ISO-TP are software layers; they do not themselves generate the precisely timed CAN electrical waveform. The current MCP2515 example remains a prototype only.

## Direct-connect CAN hardware design

The firmware layers are being prepared for a **single integrated OpenOBD2 board**, rather than requiring the user to plug in a separate CAN-adapter module. The Uno R3 / Keyestudio MAX still needs a CAN controller IC: its ATmega328P has no CAN peripheral, and a transceiver alone is not a controller. The existing `Mcp2515CanDriver` is the current software bridge to an MCP2515 controller; the controller and transceiver can be placed on the OpenOBD2 PCB instead of a removable module.

The `Mcp2515Spi` primitive implements MCP2515 reset, register access, operating-mode requests and polling, supported bit-timing presets, standard-frame TX buffer loading/RTS, and RXB0/RXB1 frame extraction with identifier/DLC validation. `Mcp2515CanDriver` now uses these primitives directly for startup, bit timing, receive-all buffer configuration, standard-ID transmission with bounded completion polling, and receive polling. The production driver no longer depends on `MCP_CAN_lib`. `requestMode()` updates `CANCTRL.REQOP` for the five documented modes and rejects reserved mode values. `readOperatingMode()` reads `CANSTAT.OPMOD`; `waitForMode()` polls that status with a timeout using wrap-safe `millis()` elapsed-time arithmetic, returning false for invalid modes or when the requested mode is not reached before the deadline. Native mock-SPI tests validate command bytes, returned burst bytes, mode-request register/mask/value, invalid-mode rejection, chip-select framing, successful mode polling, timeout behaviour, and cleanup of the RX interrupt flag when a malformed DLC is detected. The standalone driver translation unit is compile-checked separately; full register-simulated runtime tests of `Mcp2515CanDriver` itself are still outstanding. The burst-read mock fixture was corrected to account for the command and address clocks, and the latest native test run passed: [commit `52f7d98` native tests](https://github.com/AirysDark/OpenOBD2/actions/runs/51063608171). This is an initial standalone register-level driver and is not yet hardware-validated. It transmits standard 11-bit frames, decodes standard and extended frames on receive, and uses bounded polling for receive and transmit completion. Bus-off recovery, detailed error-counter reporting, extended-ID transmission, and hardware-in-the-loop verification remain outstanding.

The production driver now uses `Mcp2515Spi` directly and no longer requires `MCP_CAN_lib`. The example may still show a separate module for bring-up, but the intended final assembly puts the controller IC and CAN transceiver directly on the OpenOBD2 PCB. This software change does not prove the physical board or vehicle connection is validated.

See [Direct-connect CAN hardware design](docs/DIRECT_CONNECT_CAN_DESIGN.md) for the integration boundary, SPI pins, circuit blocks, and validation gates. No schematic has yet been bench-verified, and no direct-connect hardware should be treated as vehicle-ready.

## Supported Mode 01 PIDs

Public reader methods and decoders currently cover:

| PID | Parameter | Conversion / unit |
|---|---|---|
| `0x03` | Fuel system status, banks 1 and 2 | Status enum decoded from each byte's low two bits |
| `0x06` | Short-term fuel trim, bank 1 | % (A − 128) × 100 / 128 |
| `0x07` | Long-term fuel trim, bank 1 | % (A − 128) × 100 / 128 |
| `0x08` | Short-term fuel trim, bank 2 | % (A − 128) × 100 / 128 |
| `0x09` | Long-term fuel trim, bank 2 | % (A − 128) × 100 / 128 |
| `0x04` | Calculated engine load | % |
| `0x05` | Engine coolant temperature | °C |
| `0x0A` | Fuel pressure | kPa |
| `0x0B` | Intake manifold absolute pressure | kPa |
| `0x0C` | Engine speed | rpm |
| `0x0D` | Vehicle speed | km/h |
| `0x0E` | Timing advance | degrees |
| `0x0F` | Intake air temperature | °C |
| `0x10` | Mass air flow | g/s |
| `0x11` | Throttle position | % |
| `0x14` | Oxygen sensor 1 voltage and short-term fuel trim | A / 200 V; (B − 128) × 100 / 128 % |
| `0x15` | Oxygen sensor 2 voltage and short-term fuel trim | A / 200 V; (B − 128) × 100 / 128 % |
| `0x16` | Oxygen sensor 3 voltage and short-term fuel trim | A / 200 V; (B − 128) × 100 / 128 % |
| `0x17` | Oxygen sensor 4 voltage and short-term fuel trim | A / 200 V; (B − 128) × 100 / 128 % |
| `0x18` | Oxygen sensor 5 voltage and short-term fuel trim | A / 200 V; (B − 128) × 100 / 128 % |
| `0x19` | Oxygen sensor 6 voltage and short-term fuel trim | A / 200 V; (B − 128) × 100 / 128 % |
| `0x1A` | Oxygen sensor 7 voltage and short-term fuel trim | A / 200 V; (B − 128) × 100 / 128 % |
| `0x1B` | Oxygen sensor 8 voltage and short-term fuel trim | A / 200 V; (B − 128) × 100 / 128 % |
| `0x1F` | Run time since engine start | seconds |
| `0x21` | Distance travelled with MIL on | km |
| `0x2C` | Commanded EGR | % (A × 100 / 255) |
| `0x2D` | EGR error | % ((A − 128) × 100 / 128) |
| `0x2E` | Commanded evaporative purge | % (A × 100 / 255) |
| `0x2F` | Fuel tank level input | % |
| `0x31` | Distance since diagnostic trouble codes cleared | km |
| `0x32` | Evaporative system vapor pressure | Pa, `(AB − 32768) / 4` |
| `0x33` | Barometric pressure | kPa (A) |
| `0x42` | Control module voltage | V |
| `0x43` | Absolute load value | % (`AB × 100 / 255`) |
| `0x44` | Commanded equivalence ratio | ratio (`AB × 2 / 65536`) |
| `0x45` | Relative throttle position | % (`A × 100 / 255`) |
| `0x46` | Ambient air temperature | °C |
| `0x4C` | Commanded throttle actuator | % (`A × 100 / 255`) |
| `0x4D` | Time run with MIL on | minutes |
| `0x4E` | Time since diagnostic trouble codes cleared | minutes |

The public API also includes `readShortTermFuelTrimBank1()`, `readLongTermFuelTrimBank1()`, `readShortTermFuelTrimBank2()`, and `readLongTermFuelTrimBank2()`; each returns a decoded percentage through a `float` reference. The native fake-transport tests verify the API path from a Mode 01 response through PID lookup and decoding. The public API includes `readRunTimeSinceEngineStart()`, `readDistanceWithMILOn()`, and `readDistanceSinceCodesCleared()` for the three two-byte PIDs above. It also includes `readSupportedPidBitmap()` and `isPidSupported()` to query the Mode 01 PID support bitmap advertised by an ECU. The ECU must support a PID for a read to succeed. PID support and reported values vary by vehicle. The public API now also exposes `readOxygenSensor8()` for PID `0x1B` and `readOxygenSensor7()` for PID `0x1A`.

## Latest translation milestone

Mode 01 now also includes relative throttle position (PID `0x45`), commanded throttle actuator (PID `0x4C`), time run with the malfunction indicator lamp (MIL) on (PID `0x4D`), and time since diagnostic trouble codes were cleared (PID `0x4E`). The throttle values use `A × 100 / 255` percent; the two time values are returned as unsigned 16-bit minutes. Each has PID metadata, a typed public reader, and native decoder/fake-transport regression coverage, including truncated-payload rejection. These additions are software-only and remain subject to ECU PID support.

Mode 01 translation now includes absolute load (PID `0x43`) and commanded equivalence ratio (PID `0x44`). Absolute load uses the two-byte conversion `AB × 100 / 255`; commanded equivalence ratio uses `AB × 2 / 65536`. Both have typed public readers and native decoder/fake-transport regression coverage for representative values and truncated input. These are software translation tests, not vehicle validation.

Mode 01 translation also includes commanded EGR (PID `0x2C`), EGR error (PID `0x2D`), commanded evaporative purge (PID `0x2E`), evaporative-system vapor pressure (PID `0x32`), and barometric pressure (PID `0x33`). Typed `OpenOBD2` readers expose these values; the EGR/purge percentage conversions and signed EGR-error conversion have native decoder and fake-transport API regression coverage. Evaporative-system vapor pressure uses the signed offset formula `(AB − 32768) / 4` and is returned in pascals; tests cover zero, the −0.25 Pa boundary sample, and truncated payload rejection. Barometric pressure is returned directly in kPa. These tests validate software conversion paths only; ECU support and physical CAN operation vary by vehicle and remain to be tested.

Mode 01 PID `0x1B` now exposes legacy narrowband oxygen sensor 8 through `readOxygenSensor8()`. It reuses the shared two-byte voltage/trim decoder, with PID metadata and fake-transport API regression coverage, including a non-zero trim sample (`0x90` → 12.5%). PIDs `0x14`–`0x1B` are now covered by the public oxygen-sensor readers. This extends software translation only and does not alter the CAN controller hardware requirement.


Mode 01 PIDs `0x14`, `0x15`, and `0x16` now expose oxygen sensors 1, 2, and 3 through `readOxygenSensor1()`, `readOxygenSensor2()`, and `readOxygenSensor3()`, returning an `OxygenSensorReading` containing voltage and short-term fuel trim. Both use the same standards-based conversion. The first response byte is converted to volts (`A / 200`); the second byte is converted to trim percent (`(B − 128) × 100 / 128`). Native tests cover 0.5 V, 0.25 V, and 0.32 V sample readings, zero trim, truncated input at the shared decoder, PID metadata, and the public API path. These are the first three legacy narrowband sensor records; wide-range sensor PIDs and the remaining sensor records are not yet exposed by typed public readers.

Mode 01 PID `0x03` now has a typed reader for both fuel-system banks. `FuelSystemStatus` distinguishes open loop due to insufficient temperature, closed loop using oxygen-sensor feedback, open loop due to load/deceleration, and open loop due to a system fault. Native tests exercise the decoder, API path, and short-payload rejection. The status enum represents the two low-order status bits; other bits are not exposed by this API.

Mode 01 translation now includes short-term and long-term fuel trim for banks 1 and 2 (PIDs `0x06`–`0x09`). Each one-byte value is decoded as `(A − 128) × 100 / 128` percent, yielding −100% at `0x00`, 0% at `0x80`, and approximately 99.22% at `0xFF`. Native tests cover these boundary values, missing input bytes, and PID metadata. These are software decoding tests; they do not imply physical CAN hardware is complete.

## ISO-TP transport

The current transport supports classic CAN frames up to 8 data bytes and standard 11-bit OBD-II request/response IDs. `isValidClassicCanFrame()` checks decoded frame identifier width and data length. ISO-TP transmit paths validate outbound frames, and flow-control handling rejects malformed, remote, extended-ID, or truncated control frames. These are software-layer checks; they are not a physical-layer CAN controller or bit-banging implementation. During multi-frame request transmission, flow-control status CTS is accepted, up to three WAIT frames are tolerated before CTS, and overflow/reserved statuses or excessive WAIT frames abort the transaction; native regression coverage exercises WAIT followed by CTS, rejects a fourth WAIT frame, and rejects FlowStatus=Overflow. Its optional protocol capability reports protocol 6; this reports the transport's addressing/protocol mode and does not configure the physical CAN bitrate. It implements single-frame and multi-frame payload handling, flow-control exchange, bounded response reassembly, and separation-time delays including the 100–900 µs STmin range. Reserved STmin encodings are rejected.

Known limitations include CAN FD, extended addressing/29-bit diagnostic IDs, complete coverage of ISO-TP flow-control edge cases, and vehicle-level validation. Do not treat the current transport as a complete implementation of every ISO 15765-2 option.

## Legacy MCP2515 prototype (not the final direct-connect design)

Example: `examples/KeyestudioMaxMcp2515/KeyestudioMaxMcp2515.ino`

The GitHub Actions firmware workflow currently compiles this example for the Arduino AVR Uno target (`arduino:avr:uno`), which is an **ATmega328P / Uno-compatible build**. Confirm the exact Keyestudio MAX board SKU and MCU marking before flashing. This build is not a Mega 2560 / ATmega2560 firmware image.

Hardware assumptions:
- Uno-compatible SPI: SCK D13, MISO D12, MOSI D11.
- MCP2515 chip-select: D10 by default; configurable in the example.
- MCP2515 oscillator: 16 MHz by default; change the constructor to 8 MHz if that matches the module.
- CAN bitrate: 500 kbit/s.
- An MCP2515 controller **and CAN transceiver** module is required; the board does not gain built-in CAN from this library.

This example uses a separate MCP2515 controller module and is retained only as a transport-development/CI compile test. **It does not meet the final direct-connect hardware goal.** Do not mistake its HEX image for finished direct-connect firmware. The example polls engine RPM once per second and has not been tested on a physical board or vehicle.

## ELM-style command interpreter

`src/ELM/ELMCommandInterpreter.*` accepts a complete text command line and formats a terminal-style response. The initial subset includes `ATZ`, `ATI`, `ATE0/1`, `ATL0/1`, `ATS0/1`, Mode 01 requests, Mode 03, and Mode 04. Commands `ATH0/1` control CAN response-header display when the transport exposes response IDs. `ATSP0` currently returns `?`. `ATSP6`, `ATDP`, and `ATDPN` use the transport's optional protocol capability hooks; unsupported transports return `?` rather than claiming a protocol.

This is an independently written initial interpreter, not a complete ELM327 implementation and not copied PIC firmware. Important gaps:
- Explicit protocol 6 selection (`ATSP6`) and reporting (`ATDP`, `ATDPN`) use optional transport capability hooks. The current ISO-TP transport identifies as protocol 6 (ISO 15765-4 CAN, 11-bit IDs, 500 kbit/s); the CAN driver itself must still be configured for 500 kbit/s. Automatic protocol detection (`ATSP0`) is not implemented.
- `ATH1` prefixes ECU responses with the three-digit 11-bit CAN ID (for example, `7E8 41 0C ...`); `ATH0` disables that prefix. Header spacing follows `ATS0/ATS1`. Both commands return `?` when the transport does not expose a response ID. The ISO-TP transport clears the cached ID before each exchange and publishes it only after a complete response is received.
- Only a subset of AT commands and diagnostic services is supported.

Positive ECU responses are checked for the expected service and, for Mode 01, PID before display. Mode 04 can clear diagnostic information and reset readiness monitors; use it only when deliberately requested.

Firmware research notes: [`docs/ELM327_FIRMWARE_RESEARCH.md`](docs/ELM327_FIRMWARE_RESEARCH.md).

## Build and run native tests

The native test workflow uses a C++11 compiler and treats warnings as errors. On a machine with `g++`, the core suite can be built and run with:

```sh
g++ -std=c++11 -Wall -Wextra -Werror -Isrc \
  src/OpenOBD2.cpp src/Translation/Decoder.cpp src/PIDs/PIDDatabase.cpp \
  src/Transport/IsoTpTransport.cpp test/native/test_main.cpp \
  -o openobd2_tests
./openobd2_tests
```

GitHub Actions additionally builds and runs dedicated ISO-TP, extended PID, ELM interpreter, and MCP2515 SPI primitive tests. The standalone `Mcp2515CanDriver.cpp` translation unit is compile-checked, but its complete startup/TX/RX behaviour is not yet exercised by a register-simulated runtime test. See the [native test workflow](.github/workflows/native-tests.yml) and [latest native run](https://github.com/AirysDark/OpenOBD2/actions).

## GitHub Pages firmware flasher

**Open the flasher:** https://airysdark.github.io/OpenOBD2/

GitHub Pages is configured to deploy through **GitHub Actions**. Keep the Pages source set to GitHub Actions; do not switch it to the `main` branch `/docs` setting. The deployment workflow publishes the site, while the firmware build workflow compiles the Keyestudio MAX example and produces the HEX artifact.

The current flasher/HEX output is still based on the legacy MCP2515 prototype, not the intended direct-connect hardware. Treat it as a development image only; the direct-connect hardware driver and matching firmware image remain outstanding. Actual USB flashing, bootloader communication, verification and board compatibility still need physical testing.

The `Drivers/` folder contains the CP210x Windows driver ZIP and a PowerShell installer copied from `AirysDark/Mini-refrigerator-`. Run the installer manually on Windows if the board's USB serial port is not detected.

## Recent development log
- Expanded raw software CAN frame regression tests to independently corrupt the CRC delimiter, ACK delimiter, and EOF, and to verify both dominant and recessive ACK-slot values are accepted. These are synthetic bitstream tests; live sampling and bus timing remain unimplemented.

- Fixed the software CAN frame-buffer test fixture: the exhaustive DLC/identifier loop reused the raw-bit scratch array, so the later buffer test was feeding a different frame while asserting the original frame's length. The fixture now regenerates the exact OBD-response sample immediately before the buffer test. This is a test-data correction; the collector still requires an external timing/sampling layer to supply bits and identify the frame boundary.

- Expanded software CAN decoder regression coverage across every classic-CAN DLC from 0 through 8, boundary standard identifiers (0x000 and 0x7FF) plus the OBD response ID 0x7E8, varied payload bytes, and both dominant/recessive ACK-slot values. These are generated-bitstream tests; they do not validate real-time GPIO sampling or electrical connection to a vehicle.
- Added `isRegisteredPidSupported(pid, supported)` to combine local Mode 01 decoder registration with the ECU's Mode 01 support bitmap. Native fake-transport tests cover a supported registered PID, a registered-but-not-advertised PID, and an unregistered PID. This is ECU-advertisement logic tested with simulated responses, not a live-vehicle test.
- Hardened `readSupportedPidBitmap()` so its four-byte output is cleared before validation or transport, preventing callers from accidentally using stale support bits after an invalid range or failed request. Native tests cover failed transport and invalid base-PID handling.
- Fixed the PID metadata table after the indexed-enumeration regression test exposed a duplicate `0x4D` entry and incorrect ordering around `0x4C`. The table now contains one descriptor per PID in ascending order, so `pidAt(i)` and `findPID(mode, pid)` resolve to the same descriptor.
- Added `pidAt(index)` for indexed PID metadata enumeration; applications can iterate the registered descriptors using `pidCount()` without maintaining a duplicate PID list. Tests check descriptor consistency, payload bounds, and out-of-range handling.
- Added `readMode01Raw()` as a generic Mode 01 payload API for applications that want to apply their own translation. It validates PID metadata, checks capacity, strips the positive-response prefix, and clears output length on failure; native tests cover success, insufficient capacity, and unsupported PID.
- Added Mode 01 PIDs `0x45`, `0x4C`, `0x4D`, and `0x4E`: relative throttle position, commanded throttle actuator, time run with MIL on, and time since codes cleared. Added PID metadata, typed readers, decoders, and native regression coverage.
- Added Mode 01 PID `0x43` absolute-load and PID `0x44` commanded-equivalence-ratio decoders, PID metadata, typed `OpenOBD2` readers, and native regression coverage for 100% absolute load, a 1.0 equivalence ratio, and short-payload rejection.
- Added Mode 01 PID `0x32` evaporative-system vapor-pressure translation using `(AB − 32768) / 4` Pa, with a typed public reader and regression coverage for zero pressure, a negative boundary sample, and truncated payload rejection.
- Hardened MCP2515 receive handling: when RXB0/RXB1 reports an invalid classic-CAN DLC (> 8), the SPI layer now clears that buffer's receive interrupt flag before returning failure, preventing a malformed frame from remaining pending and repeatedly blocking polling. Added a mock-SPI regression assertion for the full READ RX BUFFER plus CANINTF clear sequence. This is software regression coverage only; the driver still needs register-simulated runtime tests and hardware validation.
- Added sequential MCP2515 SPI burst reads/writes with input validation and mock-SPI tests; corrected the test fixture to account for command/address clocks, then confirmed the native suite passed on commit `52f7d98`.
- Added documented MCP2515 operating-mode requests through `CANCTRL.REQOP`, plus `readOperatingMode()` to decode `CANSTAT.OPMOD`. Native tests cover configuration/normal requests, mode-register reads, and rejection of reserved mode values. A timeout-bounded transition wait and full controller initialization are still outstanding.
- Added Mode 01 PID `0x1B` oxygen sensor 8 voltage/trim translation, PID metadata, and fake-transport API regression coverage.
- Added Mode 01 PID `0x1A` oxygen sensor 7 voltage/trim translation, PID metadata, and fake-transport API regression coverage.
- Added Mode 01 PID `0x1A` oxygen sensor 7 voltage/trim translation, PID metadata, and fake-transport API regression coverage.
- Hardened MCP2515 driver startup to clear its active state before reinitialization; mock-driver regression coverage verifies failed startup cannot leave transmission enabled.
- Added Mode 01 PID `0x15` oxygen sensor 2 voltage/trim translation and public reader; shares the PID `0x14` conversion and has fake-transport API regression coverage.
- Added Mode 01 PID `0x03` fuel-system status translation for banks 1 and 2, with typed status values and native tests for decoding and truncated payload rejection. This adds a diagnostic data translation path; it does not change the physical CAN interface requirements.

- Added supported Mode 01 PID bitmap helpers.
- Added and tested Mode 01 decoders/readers for fuel pressure, timing advance, fuel tank level, ambient temperature, engine run time, distance travelled with the MIL on, and distance since diagnostic trouble codes were cleared.
- Added optional response-CAN-ID capability hooks and implemented `ATH0/ATH1` header display for ISO-TP responses, with regression tests for supported and unsupported transports.
- Fixed the ATH0/ATH1 command handler to enable or disable response headers only when the transport exposes a CAN ID; tests cover supported and unsupported cases.
- Protocol selection/query and response-header commands return `?` when the transport cannot support them.
- Expanded PID metadata and updated the README list to match the implemented reader set.
- Added automated extended-PID tests to GitHub Actions.
- Documented the integrated CAN-controller/transceiver path so the final product can use a single custom board rather than a separate MCP2515 module; the ATmega328P still requires a CAN controller IC.
- Improved ISO-TP separation-time handling for 100–900 µs values and added tests for valid and reserved encodings.
- Fixed the DTC decoder's output-string terminator and confirmed the native suite passed afterwards.
- Corrected documentation to identify the current firmware target as Uno-compatible ATmega328P and preserve the GitHub Actions-based Pages deployment.
- Hardened ISO-TP transmit/flow-control frame validation and added regression tests proving that remote, extended-ID, and truncated flow-control frames are rejected.
- Added receive-path regression coverage confirming that remote, extended-ID, and out-of-range response frames are ignored before a valid standard-ID OBD response is accepted.
- Improved ISO-TP multi-frame request handling to honour bounded FlowStatus=WAIT frames before Continue-To-Send, while rejecting overflow/reserved statuses and preventing unbounded waits. Added native regression tests for WAIT followed by CTS, excessive WAIT frames, and FlowStatus=Overflow.

## Safety and outstanding work

This is a development-stage library, not a vehicle-ready interface. Before vehicle use, the hardware interface and power supply need an automotive electrical protection review, and the design needs controlled testing on the bench before connection to a vehicle. Never connect Arduino GPIO directly to OBD-II CAN-H/CAN-L; use a suitable CAN transceiver and automotive-protected interface.

Remaining work includes:
1. Define the direct-connect CAN controller/transceiver circuit for Uno R3 and Keyestudio MAX; neither board has a built-in CAN controller.
2. Test the browser flasher on desktop Chrome/Edge with the board disconnected from the vehicle first.
3. Validate CAN/ISO-TP and supported PIDs on a controlled bench setup, then carefully on a compatible vehicle.
4. Implement an `ICanDriver` for the defined direct-connect circuit and remove the MCP2515 dependency from the final firmware build.
5. Expand transport configuration to control CAN bitrate and protocol selection in the hardware driver; `ATSP6` currently validates addressing mode but does not set bitrate. Continue expanding ISO-TP and interpreter tests.
6. Add broader diagnostic-service coverage with explicit safety review. Mode 08 can control vehicle systems and must not be exposed casually; Mode 04 can erase diagnostic information and reset readiness monitors.

## Direct-connect CAN development note

This development step adds bounded ISO-TP FlowStatus=WAIT handling before Continue-To-Send and tests the WAIT→CTS sequence, alongside earlier transmit/flow-control validation and malformed response-frame rejection. The direct-connect target remains Uno R3 and Keyestudio MAX only. No ELM327 or separate MCP2515 module is the end goal; the next hardware-dependent milestone is a controller/transceiver design that can be integrated into the project's own circuit and driven by a dedicated `ICanDriver`.


### MCP2515 mode-transition verification

The standalone SPI primitive now includes `waitForMode(mode, timeoutMs)`. After `requestMode()`, callers can wait for `CANSTAT.OPMOD` to report the requested operating mode, with a bounded timeout rather than an unbounded polling loop. Elapsed-time arithmetic is safe across `millis()` rollover. Native tests exercise a transition that becomes ready after one poll, a timeout when the controller remains in the wrong mode, and rejection of a reserved mode value. The first CI run exposed a test-fixture assertion that retained SPI traffic from the preceding timeout case; the fixture now clears its captured transaction before asserting that an invalid mode performs no SPI access. This verifies the polling logic against a mock SPI device only; real controller timing and electrical behaviour still require hardware validation.


### MCP2515 bit-timing presets

The register-level SPI primitive now supports `configureBitTiming(oscillatorHz, bitrateKbps)` for preset combinations at 8 MHz and 16 MHz: 125, 250, 500, and 1000 kbit/s. It refuses to configure timing unless `CANSTAT.OPMOD` reports configuration mode, writes `CNF3` through `CNF1` as a single burst, and reads those registers back to verify the values. Unsupported oscillator/rate pairs and readback mismatches fail closed. The crystal frequency passed to the API must match the actual controller board. Native tests cover the configuration-mode gate, a 16 MHz / 500 kbit/s register sequence, and an unsupported oscillator. Presets and SPI readback are not a substitute for measuring bus timing and validating communication on real hardware.


### Register-level MCP2515 transmit-buffer groundwork

The standalone SPI primitive now packs standard 11-bit classic-CAN frames into MCP2515 TX buffers 0–2 using the controller's SIDH/SIDL/EID/DLC/data register layout. It rejects invalid buffer indices, identifiers outside 0x000–0x7FF, payloads over 8 bytes, and null payloads when data is requested. `requestTransmit()` issues the MCP2515 RTS command for one or more selected TX buffers. Native mock-SPI tests cover standard-ID packing, buffer addressing, input rejection, and RTS command bytes. This is a low-level transmit primitive only: it does not yet poll TX completion or recover arbitration/bus errors, and it is not yet connected as the project's production `ICanDriver`. It also does not remove the controller IC/transceiver requirement on Uno R3 or Keyestudio MAX. The preceding native CI run exposed a stale-transaction assertion in the test fixture for an invalid mode request; this commit clears that fixture before the no-SPI assertion.


### Generic raw Mode 01 PID reader

`OpenOBD2::readMode01Raw(pid, data, capacity, dataLength, timeoutMs)` now provides a common route for applications that want to handle PID translation themselves. It validates the PID against the local metadata database, checks the caller's buffer capacity, validates the positive response through the shared request path, and copies only the PID data bytes (not the `0x41` service byte or PID echo). `dataLength` is cleared on failure and set to the registered payload length on success. Native regression coverage checks a two-byte PID response, undersized output buffer rejection, and unsupported PID rejection. The reader is bounded by the current classic response buffer and registered PID metadata; it does not imply that every standard PID has been implemented or that a live ECU has been tested.


### Enumerating PID metadata

The PID database now exposes `pidAt(index)` alongside `pidCount()` and `findPID(mode, pid)`. Applications can iterate the registered descriptor table without duplicating its PID list:

```cpp
for (uint8_t i = 0; i < openobd2::pidCount(); ++i) {
  const openobd2::PIDDescriptor* pid = openobd2::pidAt(i);
  if (pid) {
    // pid->mode, pid->pid, pid->responseBytes, pid->name, pid->units
  }
}
```

`pidAt()` returns `nullptr` for an index outside the table. The native extended-PID suite checks every descriptor is usable, can be found again by mode/PID, has a bounded payload length, and that an out-of-range index is rejected. The metadata list is a list of PIDs registered by this library, not a guarantee that a particular ECU supports them; query the ECU's supported-PID bitmap separately. `isRegisteredPidSupported(pid, supported)` combines both checks: it returns `false` for an unregistered PID or a failed bitmap query, and otherwise sets `supported` to the ECU's advertised bit value. This prevents an application from confusing a PID implemented by the library with one the connected ECU says it supports.


### Timestamp-checked software CAN sampling gate

Added `SoftwareCanSampler`, a portable timestamp gate that computes the first sample deadline from the SOF-edge timestamp and the configured sample point, advances by one bit period per accepted sample, tolerates a caller-selected timing window, handles 32-bit timer rollover, and stops capture on invalid levels or timing errors. Native tests cover sample-point scheduling, tolerated jitter, rollover, excessive lateness, invalid logic levels, and invalid tolerance settings.

This is a scheduler-facing primitive, not a live CAN receiver: board-specific code must still detect the SOF edge, configure and service a hardware timer, sample the protected logic-level signal at the deadlines, and establish frame termination/error handling. It does not read pins or schedule interrupts itself. The ATmega328P 16 MHz / 500 kbit/s plan has 32 CPU clock ticks per bit, so actual interrupt latency and generated code must be measured before claiming reliable reception. No vehicle connection or physical CAN test has been performed.
