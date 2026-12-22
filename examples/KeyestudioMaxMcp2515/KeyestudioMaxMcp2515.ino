/*
  OpenOBD2 on a Keyestudio MAX KS0500/KS0501 (ATmega328P / Uno-compatible board) with an MCP2515
  CAN controller module.

  Hardware assumptions for this example:
  - Uno-compatible SPI: SCK=D13, MISO=D12, MOSI=D11.
  - MCP2515 CS is wired to D10 (change CAN_CS_PIN if needed).
  - MCP2515 crystal is 16 MHz (change CAN_OSCILLATOR_HZ if it is 8 MHz).
  - OBD-II CAN bus is 500 kbit/s.
  - Use an automotive-protected CAN transceiver/interface.
  - Never connect Arduino GPIO directly to OBD-II CAN-H/CAN-L.
*/
#include <SPI.h>
#include <OpenOBD2.h>
#include <Transport/IsoTpTransport.h>
#include <Transport/Mcp2515CanDriver.h>

const uint8_t CAN_CS_PIN = 10;
const uint32_t CAN_OSCILLATOR_HZ = 16000000UL;

openobd2::Mcp2515CanDriver canDriver(CAN_CS_PIN, CAN_OSCILLATOR_HZ, 500);
openobd2::IsoTpTransport transport(canDriver);
openobd2::OpenOBD2 obd(transport);
bool canReady = false;

void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  Serial.println(F("OpenOBD2 - Keyestudio MAX / MCP2515"));
  canReady = canDriver.begin();
  if (!canReady) {
    Serial.println(F("CAN init failed: check CS pin, oscillator, module and wiring."));
    return;
  }
  Serial.println(F("MCP2515 initialized at 500 kbit/s."));
}

void loop() {
  static uint32_t lastRead = 0;
  if (!canReady || (uint32_t)(millis() - lastRead) < 1000) return;
  lastRead = millis();

  uint16_t rpm = 0;
  if (obd.readRPM(rpm, 500)) {
    Serial.print(F("Engine RPM: "));
    Serial.println(rpm);
  } else {
    Serial.println(F("RPM unavailable (ignition/ECU, CAN setup, or response timeout)."));
  }
}
