# OpenOBD2

Original, modular Arduino OBD-II library. No ELM327 module or firmware dependency.

## Stage 1: core scaffold

This stage establishes the hardware-independent request/response API, standard PID metadata, pure data decoders, mock example, and native tests. The protocol transport is deliberately abstract: the client exchanges complete OBD service payloads, while a future ISO-TP/CAN adapter will handle CAN frames, addressing, segmentation, and reassembly.

### Architecture

`Application -> OpenOBD2 client -> IDiagnosticTransport -> future ISO-TP / board CAN adapter -> CAN transceiver -> vehicle`

Translation is independent of board hardware. UNO R4 Minima, UNO R4 WiFi, and Keyestudio MAX can share the core as long as each receives a compatible transport implementation.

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

Stage 1 is a core scaffold, not yet a complete vehicle-ready interface. Real CAN/ISO-TP, timing, hardware adapters, electrical protection, and vehicle validation are subsequent stages. Never connect Arduino GPIO directly to OBD-II CAN pins; use an appropriate automotive-protected transceiver/interface. Mode 04 can clear emissions diagnostic information and reset readiness monitors. Mode 08 can control vehicle systems; any future write/control support must be explicitly scoped and safety-reviewed.
