# ELM327 Firmware Research and Porting Plan

Research snapshot: 2026-12-22

This document records the initial repository-level investigation before copying or porting code. OpenOBD2 is an independent implementation; do not copy third-party source until its license and dependencies are confirmed.

## 1. ObdDiagNet/ELM327

Repository: https://github.com/ObdDiagNet/ELM327

The public repository page describes an ELM327 adapter built around the PIC18F25K80 and says it includes firmware, schematic material and an Eagle PCB layout. Its root contains directories named `1/`, `2/`, `3/`, `firmware/`, `images/`, and `README.md`. The README describes a hardware design based on PIC18F25K80; it notes a VCAP/VDDCORE decoupling capacitor difference versus the PIC18F2480 design, and hardware changes for J1850 signal handling.

**What is verified:** repository description, root directory names, PIC target and broad hardware context from the public repository page.

**What is not yet verified:** exact source filenames, which firmware archive contains source versus precompiled artifacts, build toolchain/version, source license, completeness of the source, and which functions implement AT parsing, CAN, K-Line or J1850. Do not assume the repository is a drop-in Arduino port.

## 2. darkspr1te/elm327_clone

Repository: https://github.com/darkspr1te/elm327_clone

The repository describes itself as firmware for PIC18F25K80 clone adapters and contains the MPLAB X project directory `igeek_obd.X/` plus a README. This is a useful second comparison point, but its visible README is minimal. The source-level command flow, hardware register use, compiler version and license still need to be inspected before reuse.

## 3. uholeschak/ediabaslib / Deep OBD

Repository: https://github.com/uholeschak/ediabaslib

This is primarily a .NET BMW/VAG EDIABAS interpreter and tooling project, not a general Arduino ELM327 firmware project. Its documentation describes a separate replacement firmware source tree named `CanAdapterElm` for PIC18F25K80 adapters, including CAN and K-Line support and firmware variants for different Bluetooth/Wi-Fi modules. It also documents vehicle/protocol-specific requirements; for example, the standard ELM adapter mode described there supports D-CAN only, while replacement firmware expands protocol support.

Useful references:
- https://github.com/uholeschak/ediabaslib/blob/master/docs/Replacement_firmware_for_ELM327.md
- https://github.com/uholeschak/ediabaslib/blob/master/docs/AdapterTypes.md

The replacement firmware is hardware-specific PIC firmware. The .NET EDIABAS interpreter itself is not a direct Arduino library.

## 4. Architecture findings

An ELM-like device has at least four distinct layers:

1. **Command front end:** UART/Bluetooth/Wi-Fi text input, line editing, echo, AT command parser, response formatting and `>` prompt.
2. **OBD request interpreter:** parses service/mode and PID, validates lengths and supported commands.
3. **Diagnostic transport:** CAN ISO-TP, ISO 9141/K-Line, or other protocol-specific transport. CAN transport requires both CAN frame access and ISO-TP segmentation/reassembly.
4. **Electrical interface:** protected vehicle supply and physical transceiver/line interface. Software cannot replace this physical layer.

OpenOBD2 already separates the high-level OBD request/decoder API from its transport abstraction. The ELM-compatible command interpreter should sit above that API and must not include board register code.

## 5. Porting and license rules

- The original Elm Electronics ELM327 firmware is proprietary; independent implementations must not be described as original ELM firmware.
- Repository availability does not itself grant permission to copy or redistribute code. Confirm each repository's explicit license before transplanting code.
- Prefer independently written, testable code based on public protocol behaviour when a source license is absent or unclear.
- PIC-specific register names, interrupt handlers, timing loops, ADC/comparator setup, pin mappings and compiler intrinsics must not be copied into the hardware-independent layer.
- Build a host-testable command parser first, then connect it to the existing `IDiagnosticTransport` abstraction. Only after that should board-specific CAN/K-Line physical drivers be added.

## 6. Current OpenOBD2 status and next inspection

OpenOBD2 currently has a hardware-independent `IDiagnosticTransport` interface and Mode 01 PID decoders. The next implementation stage is a text command interpreter with a deliberately small, testable subset of ELM-style commands. Initial AT support is compatibility-oriented, not a claim of complete ELM327 conformance. Real vehicle communication remains dependent on a verified transport and electrically safe interface.
