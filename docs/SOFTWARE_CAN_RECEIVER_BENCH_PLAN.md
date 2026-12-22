# Software CAN receiver bench plan

## Purpose

Define a measurable acceptance gate for the OpenOBD2 software-CAN receiver before it is connected to a vehicle. OpenOBD2 remains firmware flashed directly to the board; the intended product has an integrated board-level CAN signal stage and does not require a separate plug-in adapter.

## Current baseline

- Native software parser, CRC, stuffing, trailer validation, timing-plan and timestamp-gate tests pass in GitHub Actions.
- The parser can accept consecutive synthetic frames with recessive idle between them.
- No board-specific GPIO sampler, timer interrupt routine, differential signal stage, or live CAN test has been validated.
- The current Keyestudio MAX workflow compiles for ATmega328P/Arduino Uno. Passing that compile is not evidence of real-time CAN reception.

## Required equipment

- A controlled CAN waveform source or second CAN node on an isolated bench bus.
- Logic analyser or oscilloscope capable of resolving 2 microsecond bit times.
- A current-limited, protected test setup with a correctly designed board-level signal stage.
- Serial/debug output for counters only outside the critical sampling window.

Do not use raw CAN-H/CAN-L directly on unprotected MCU GPIO pins. Do not start on a vehicle bus.

## Stage A — electrical front end

1. Document the actual circuit, component values, tolerances, voltage limits, common-mode range, protection and dominant/recessive truth table.
2. Verify the MCU-facing logic outputs stay within the MCU's allowed voltage range under all intended test conditions.
3. Verify dominant and recessive states, invalid input states, startup behaviour and loss-of-power behaviour.
4. Do not proceed to MCU sampling until the circuit has a reviewed schematic and measured safe logic levels.

## Stage B — timing instrumentation

1. Choose and document the exact board, MCU clock, compiler/core version, timer peripheral, GPIO pins and timer ownership.
2. Configure a nominal 500 kbit/s bit period (2 microseconds) and a declared sample point.
3. Toggle a dedicated debug pin at the sampling event so the analyser can measure period and jitter without printing inside the critical path.
4. Measure timer interval and worst-case sample jitter with all intended interrupts and application activity enabled; then repeat with the critical section configuration.
5. Record compiler flags, binary size, SRAM usage and any interrupts that must be masked.

For an ATmega328P at 16 MHz, a 500 kbit/s bit is only 32 CPU cycles. If the sample schedule cannot be maintained with measured margin, do not claim software receive support for that target; investigate a faster target or a different on-board implementation.

## Stage C — receive-only waveform replay

1. Begin with generated, known-good standard classic-CAN data frames at 500 kbit/s.
2. Feed sampled dominant/recessive states into `SoftwareCanStreamParser`; never transmit onto the test bus at this stage.
3. Cover DLC 0–8, identifiers 0x000/0x7E8/0x7FF, payload patterns with frequent stuff bits, back-to-back frames, and varying idle gaps.
4. Inject CRC errors, malformed stuffing, bad delimiters/EOF and timing offsets. Confirm invalid frames are discarded and the parser recovers at the next valid SOF.
5. Run at least 100,000 generated frames. Record sent, accepted, rejected and misdecoded counts; the required misdecoded count is zero. Record rejection rate and timing margin rather than hiding rejected frames.
6. Repeat across voltage and temperature conditions appropriate to the documented board-level signal stage.

## Stage D — integration and active bus operation

Only after receive-only testing passes:
1. Implement the driver boundary and bounded frame queue; prove no frame-buffer overflow under expected traffic.
2. Validate ISO-TP and OBD-II requests against a controlled ECU simulator or test ECU.
3. Design and test the transmit state machine separately: bit monitoring, arbitration loss, ACK handling, error signalling/recovery and bus-off behaviour.
4. Verify bus-off and fault conditions cannot leave the output driving the bus indefinitely.
5. Test vehicle compatibility only after electrical, receive-only and transmit acceptance gates pass.

## Acceptance record template

| Metric | Result |
|---|---|
| Board / MCU / clock | Not measured |
| Compiler and core version | Not recorded |
| Bit period and sample point | Not measured on hardware |
| Worst-case sample jitter | Not measured |
| Frames sent / accepted / rejected | Not measured |
| Misdecoded frames | Not measured |
| Back-to-back frame recovery | Synthetic native test passes; hardware untested |
| Electrical limits verified | Not measured |
| Vehicle communication | Not tested |

## Current decision

The host-side parser is ready for hardware-in-the-loop experiments, but the project is **not yet a working live software-CAN interface**. The next implementation task is the board-specific timer/GPIO sampler for a confirmed board and signal-stage truth table. Do not claim success based solely on native tests or firmware compilation.
