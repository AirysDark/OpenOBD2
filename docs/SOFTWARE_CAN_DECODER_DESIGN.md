# Software CAN signal decoding design

## Objective

OpenOBD2 is Arduino firmware. The firmware must perform CAN-frame decoding, ISO-TP, OBD-II request/response handling, and PID translation itself. The intended product connection is CAN-H and CAN-L to the OpenOBD2 board, without an external ELM327 or plug-in CAN adapter performing translation.

This document evaluates a software-decoding path; it is a design proposal, not a claim that raw CAN wires can safely connect to stock Arduino GPIO pins.

## Proposed firmware pipeline

```text
CAN-H / CAN-L
    -> board-level safe signal acquisition
    -> paired digital samples / dominant-recessive decision
    -> bit timing and synchronization
    -> bit un-stuffing
    -> frame fields, CRC and ACK/error checks
    -> receive/transmit queues
    -> ICanDriver
    -> ISO-TP
    -> OBD-II services and PID decoder
```

All protocol and data translation after signal acquisition belongs in OpenOBD2 firmware. No ELM-style command processor or external adapter is required for that work.

## Software receiver experiment

A software-only CAN receiver can be investigated as a **bit-banged receiver** when the MCU can safely observe a logic-level representation of both bus wires. The experiment would:

1. Use a tightly bounded, cycle-counted sampling routine, not `analogRead()`, to sample both inputs at a fixed phase of each bit.
2. Classify the pair as dominant or recessive according to the selected front-end's truth table; reject invalid pairs.
3. Synchronize on a start-of-frame edge and maintain a bit-time counter for nominal 500 kbit/s (2 microseconds per bit).
4. Apply CAN bit de-stuffing from SOF through the CRC sequence.
5. Parse identifier, RTR, control/DLC, data, CRC, ACK, EOF, and intermission fields; reject invalid DLC, CRC, stuffing, and frame format.
6. Feed valid frames into the existing `ICanDriver` boundary so the existing ISO-TP and OBD-II layers remain reusable.
7. Add a separate transmitter state machine for arbitration, bit monitoring, ACK checking, retransmission/error handling, and bus-off state before considering active bus operation.

At 500 kbit/s, each bit lasts only 2 microseconds. An ATmega328P at 16 MHz has only 32 CPU cycles per bit. A reliable implementation would require cycle-level timing analysis, interrupt exclusion during critical sampling windows, and strict accounting for every branch. It is not enough to sample occasionally in a normal Arduino loop. The receiver experiment should start in listen-only mode and use recorded/generated test waveforms before attempting transmission.

## Electrical boundary: raw CAN is not a GPIO logic signal

The software receiver cannot make raw CAN-H/CAN-L voltages safe for MCU pins. CAN is a differential physical layer with common-mode voltage and automotive transients; the nominal bus levels are not guaranteed to stay within the MCU's absolute-maximum pin ratings. A stock UNO R3 / ATmega328P GPIO input is also not a differential comparator, and its digital threshold does not provide a robust CAN receiver decision across component tolerances, noise, temperature, and bus common-mode conditions.

Therefore, do **not** connect vehicle CAN-H or CAN-L directly to unprotected Arduino GPIO pins. A board-level input stage must make the signal electrically safe and provide a reliable dominant/recessive logic indication. This can be integrated on the OpenOBD2 PCB and need not be a plug-in adapter. If the requirement is literally no signal-conditioning circuitry at all, firmware alone cannot satisfy it on a stock UNO R3 / ATmega328P.

## Incremental implementation and acceptance gates

1. Define a `SoftwareCanSampler` interface that accepts timestamped dominant/recessive samples; test it with synthetic sample streams.
2. Implement and unit-test bit de-stuffing, frame parsing, CRC-15 calculation, DLC validation, and standard 11-bit frame extraction independently of GPIO timing.
3. Add recorded waveform fixtures for valid frames, stuffing errors, CRC errors, malformed DLC, and interrupted frames.
4. Measure the sampling routine's cycle budget and jitter on the exact MCU/compiler build.
5. Only after safe signal acquisition is defined, perform receive-only tests against a CAN waveform generator on an isolated bench.
6. Add transmitter/arbitration/error recovery only after receive timing is reliable and verified.

No software bit-banging implementation is currently claimed as complete. Existing MCP2515 code remains a prototype driver; the existing ISO-TP and PID-decoding code can be reused above a future driver. Native tests and compilation alone do not prove physical-layer operation.
