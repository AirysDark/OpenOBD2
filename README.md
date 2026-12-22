# OpenOBD2

Original, modular Arduino OBD-II library. No ELM327 module or firmware dependency.

## Stage 1: core scaffold

The core API, PID metadata, decoders, mock example, and native tests are in place. The repository now also includes a hardware-independent ISO-TP transport for classic 8-byte CAN frames using standard 11-bit OBD-II IDs. It handles single-frame and multi-frame payloads, flow control, and bounded response reassembly. A board-specific CAN driver is still required to connect this transport to a microcontroller's CAN controller and external transceiver.

### Architecture

`Application -> OpenOBD2 client -> IsoTpTransport -> ICanDriver -> CAN controller/transceiver -> vehicle`

`ICanDriver` is the board-specific boundary. A compatible implementation for UNO R4 Minima, UNO R4 WiFi, or Keyestudio MAX can plug into the same `IsoTpTransport`; board support is not implemented yet. This removes the need for an ELM327-style protocol adapter, but not the physical CAN transceiver.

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
