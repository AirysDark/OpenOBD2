# Direct-connect CAN hardware design

## Goal

Build OpenOBD2 as one integrated board for an Arduino Uno R3 / Keyestudio MAX (ATmega328P) design, with no separate plug-in CAN adapter module. The board must include the CAN controller, CAN transceiver, and automotive-protected vehicle interface. Firmware alone cannot replace these physical functions.

## What the ATmega328P does and does not provide

The ATmega328P on the Uno-compatible target has SPI, but **does not contain a CAN controller**. It cannot connect CAN-H/CAN-L directly to GPIO or SPI. A CAN transceiver only converts logic-level TX/RX to differential CAN signals; it does not schedule CAN frames, arbitration, acknowledgements, filters, or receive buffers.

For the existing target, an MCP2515 controller IC plus a suitable CAN transceiver can be soldered directly onto the OpenOBD2 PCB. That is an integrated design, not a separate adapter module. Another MCU with a built-in CAN controller would be a different hardware target and would require its own driver and build configuration.

## Current firmware boundary

`IsoTpTransport` handles OBD-II ISO-TP segmentation/reassembly and calls `ICanDriver`. `Mcp2515CanDriver` currently implements that interface through `MCP_CAN_lib`.

- Driver: `src/Transport/Mcp2515CanDriver.h/.cpp`
- Interface and frame type: `src/Transport/IsoTpTransport.h`
- Current prototype sketch: `examples/KeyestudioMaxMcp2515/KeyestudioMaxMcp2515.ino`

The present implementation is useful as a software integration baseline, but the example assumes a separate MCP2515 module. Initialization clears the driver's active flag before each startup attempt; the mock regression test verifies a failed retry blocks sends until a successful restart. The final product should route the controller IC and transceiver onto the custom PCB and use the same SPI interface. Removing the module does not remove the need for these ICs.

## ATmega328P SPI signals

| Signal | Uno R3 / Keyestudio MAX pin | Integrated MCP2515 connection |
|---|---:|---|
| SCK | D13 | SCK |
| MISO | D12 | SO / MISO |
| MOSI | D11 | SI / MOSI |
| Chip select | D10 by current example | CS (can be changed in firmware) |
| Reset | Dedicated board net | MCP2515 RESET, with datasheet-compliant reset/power-up design |
| INT | Not used by current polling driver | Optional interrupt to a suitable MCU pin for a future interrupt-driven driver |

Use the exact voltage ratings and clock frequency specified by the selected controller and transceiver datasheets. The current example assumes a 16 MHz MCP2515 clock and 500 kbit/s CAN. Do not copy that clock assumption if the PCB uses an 8 MHz part.

## Required circuit blocks

1. **Protected vehicle power input:** fuse/current limiting, reverse-polarity protection, transient suppression and a regulator sized for automotive transients and the board's load. A generic 12 V-to-5 V module alone is not an automotive protection design.
2. **CAN controller:** MCP2515 or a deliberately selected alternative with a matching firmware driver and verified timing.
3. **CAN transceiver:** a part suitable for the intended vehicle CAN physical layer and logic voltage, with standby/wake behaviour considered.
4. **Bus protection and connector:** protection components and layout chosen from the transceiver manufacturer's application guidance; correctly labelled OBD-II connector pins and appropriate grounding.
5. **Signal integrity:** short SPI traces, controller clock/layout guidance, CAN differential routing, and termination only where the circuit's bus role requires it. Do not add a permanent 120-ohm termination blindly to an OBD port; the vehicle network already has its own topology and termination.
6. **Programming/debug access:** USB-to-UART/bootloader access and safe test points that do not expose the vehicle bus to MCU pins.

This document describes functional blocks, not a production schematic or a certified automotive interface. Component values and protection ratings must be selected against the exact parts, vehicle environment, and layout.

## Integration gate: module-free PCB

The intended assembly is a single OpenOBD2 PCB with the MCP2515 controller IC and CAN transceiver fitted directly to the board. The existing example's external module is a bring-up fixture only, not a requirement for the final physical design. The software abstraction should remain `ICanDriver` so the register-level controller implementation can replace the prototype library without changing OBD PID decoding or ISO-TP.

Before calling the integrated design ready, verify the chosen MCP2515 oscillator frequency against the driver timing configuration, validate reset and SPI chip-select behaviour, test CAN receive/transmit and error states on a current-limited bench setup, and review vehicle power/bus protection against the selected component datasheets. These are explicit acceptance checks; the current repository does not establish that the PCB has been fabricated or bench-validated.

## Firmware work required before removing the module assumption

- Keep ISO-TP independent of the controller implementation through `ICanDriver`.
- Complete the standalone register-level driver from the SPI primitives, then replace the `MCP_CAN_lib` adapter without changing `IsoTpTransport` or PID decoding.
- Ensure driver startup fails closed on unsupported clock/bitrate combinations and reports configuration errors.
- Verify standard 11-bit identifiers, classic CAN DLC limits, transmit failure handling, receive timeouts and bus-off/error behaviour.
- Add hardware-in-the-loop tests with a CAN bench partner before attempting vehicle tests.
- Update the flasher workflow only after the final integrated-board firmware compiles reproducibly and the physical design is verified.

## Validation gates

1. **Native software tests:** ISO-TP and decoder tests pass; this only validates software logic.
2. **Compile gate:** Arduino AVR build succeeds for the exact intended board/MCU.
3. **Controller bench gate:** scope/logic-analyser checks for SPI transactions and a CAN analyser verifies bit timing, frame IDs, DLC, acknowledgements and error handling.
4. **Bus bench gate:** test OBD request/response exchange with a simulator or isolated bench ECU, including no-response and malformed-frame cases.
5. **Automotive electrical gate:** review power protection, transceiver limits, connector wiring, ESD/transients and thermal behaviour before connection to a vehicle.

## Current status

- Software ISO-TP and Mode 01 translation: implemented in stages with native tests.
- MCP2515 driver: currently implemented through `MCP_CAN_lib`; the existing example still uses a separate module.
- Integrated controller/transceiver schematic and PCB: not yet created or bench-verified.
- Direct-connect firmware on physical hardware and vehicle-level operation: not yet verified.
