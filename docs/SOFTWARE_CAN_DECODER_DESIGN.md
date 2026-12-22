# Software CAN signal decoding design

## Objective

OpenOBD2 is Arduino firmware. The firmware must perform CAN-frame decoding, ISO-TP, OBD-II request/response handling, and PID translation itself. The intended product connection is CAN-H and CAN-L to the OpenOBD2 board, without an external ELM327 or plug-in CAN adapter performing translation.

This document records the software-decoding investigation. The timing-independent bit-processing primitives are now implemented; live GPIO sampling and the electrical front end remain unimplemented and unverified. Raw CAN wires must not be connected directly to stock Arduino GPIO pins.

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

## Implemented software foundation
A fixed-capacity `SoftwareCanFrameBuffer` now sits between a future timing/sampling layer and the frame decoder. It ignores recessive idle until SOF, buffers sampled bits without dynamic allocation. The legacy `SoftwareCanFrameBuffer` still requires the caller to signal frame completion. A separate `SoftwareCanStreamParser` now incrementally tracks de-stuffing, reads DLC to calculate the expected SOF-through-CRC length, and then counts the fixed CRC delimiter/ACK/EOF trailer. It reports `FrameReady` only after the complete frame passes the existing CRC and trailer validation; malformed bits or overflow conditions fail closed. This avoids a guessed run-of-ones EOF detector. It remains a timing-independent parser, not a live sampler. It does not implement timer/GPIO sampling, SOF edge detection, or scheduling.


`src/Transport/SoftwareCanDecoder.h/.cpp` now contains portable, timing-independent primitives:

- `destuff()` removes stuff bits from a caller-selected raw-bit region. The caller must stop the region at the end of the CRC sequence; CRC delimiter/ACK/EOF are not part of the stuffed region.
- `crc15()` calculates classic CAN CRC-15 with polynomial `0x4599` over de-stuffed bits.
- `decodeStandardFrame()` checks SOF, standard 11-bit data-frame control bits, DLC (0–8), exact field length, and CRC, then extracts the identifier and payload into the existing `CanFrame` type. It accepts a de-stuffed SOF-through-CRC sequence.
- `decodeRawStandardFrame()` accepts a stuffed standard data frame from SOF through EOF. It de-stuffs the frame through the CRC sequence, determines the stuffed-field endpoint from DLC, checks CRC, validates CRC delimiter/ACK delimiter/seven EOF bits, and extracts the frame. It does not perform live sampling.
- `SoftwareCanStreamParser` consumes one normalized logic bit at a time and returns `Incomplete`, `FrameReady`, or `Invalid`. It finds the stuffed field boundary using the decoded DLC and the stuffing state, then validates the exact trailer using `decodeRawStandardFrame()`.
- `test/native/test_software_can_decoder.cpp` generates synthetic frames, inserts stuff bits, appends trailer fields, verifies decoded payload bytes, checks malformed CRC/trailer/stuffing, and replays a complete frame through the timestamp gate and collector, and exercises the incremental parser across DLC 0–8, boundary standard identifiers, both ACK-slot values, and malformed EOF. The native CI workflow compiles and runs this test.

These pieces are intentionally independent of a particular MCU so they can be tested on a desktop compiler and reused by a board-specific sampler/driver. `SoftwareCanTiming` calculates integer bit/sample offsets; `SoftwareCanSampler` advances sample deadlines from an externally detected SOF edge and rejects samples outside a configured timing tolerance. Native tests now replay a complete synthetic frame through the timestamp gate and collector into the decoder. These are timestamp-processing primitives only: they do not detect edges, schedule hardware timer interrupts, read GPIO, infer frame boundaries, or prove real-time timing on an Arduino. Transmission, arbitration, error frames, and bus-off recovery are not implemented by this software sampler.

## Next implementation and acceptance gates

1. Implement board-specific SOF edge detection, timer scheduling, and GPIO sampling to feed `SoftwareCanSampler`; test with a logic analyser and generated CAN waveforms.
2. Add standard/extended identifiers and remote-frame support, or continue explicitly rejecting unsupported frame types.
3. Decide how the sampler will expose a valid dominant/recessive state from the on-board electrical front end, then connect its samples to the raw-frame parser.
4. Measure sampling cycle budget and jitter on each target board/compiler. At 500 kbit/s the bit time is 2 microseconds; the ATmega328P at 16 MHz has 32 CPU cycles per bit. Do not claim a reliable AVR receiver until measured on hardware.
5. Define and validate a safe on-board electrical signal acquisition/transmit stage. A plug-in adapter is not part of the product requirement, but the circuit must still correctly sense and drive the differential bus.
6. Bench-test receive-only against generated CAN waveforms before implementing active transmit, arbitration, ACK monitoring, retransmission, and error recovery.

The current software primitives are an initial implementation, not a complete software bit-banging driver. Existing MCP2515 code remains a separate prototype driver. Native tests validate the bit-processing code only and do not prove live CAN timing or vehicle compatibility.
