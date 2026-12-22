#include <OpenOBD2.h>
// Offline mock only: this is not a vehicle CAN adapter.
class MockTransport:public openobd2::IDiagnosticTransport{public:bool exchange(const uint8_t* q,uint8_t n,uint8_t* r,uint8_t cap,uint8_t& len,uint32_t)override{if(!q||n<2||!r||cap<4||q[0]!=1||q[1]!=0x0C)return false;r[0]=0x41;r[1]=0x0C;r[2]=0x1A;r[3]=0xF8;len=4;return true;}};
MockTransport transport;openobd2::OpenOBD2 obd(transport);
void setup(){Serial.begin(115200);uint16_t rpm=0;if(obd.readRPM(rpm)){Serial.print("Mock RPM: ");Serial.println(rpm);}else Serial.println("Mock request failed");}
void loop(){}
