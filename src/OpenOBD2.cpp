#include "OpenOBD2.h"
#include "Translation/Decoder.h"
#include "PIDs/PIDDatabase.h"
namespace openobd2 {
OpenOBD2::OpenOBD2(IDiagnosticTransport& t):transport_(t){}
Status OpenOBD2::request(uint8_t mode,uint8_t pid,const uint8_t* extra,uint8_t extraLen,uint8_t* resp,uint8_t cap,uint8_t& len,uint32_t timeout){
 len=0;if(!resp||!cap||(extraLen&&!extra))return Status::MalformedResponse;uint8_t req[8];if(static_cast<uint16_t>(extraLen)+2U>sizeof(req))return Status::BufferTooSmall;req[0]=mode;req[1]=pid;for(uint8_t i=0;i<extraLen;++i)req[i+2]=extra[i];
 if(!transport_.exchange(req,static_cast<uint8_t>(extraLen+2),resp,cap,len,timeout))return Status::TransportError;
 if(!len)return Status::MalformedResponse;if(resp[0]==0x7F)return Status::NegativeResponse;if(resp[0]!=static_cast<uint8_t>(mode+0x40U)||len<2||resp[1]!=pid)return Status::MalformedResponse;return Status::Ok;
}
bool OpenOBD2::readMode01(uint8_t pid,uint8_t* data,uint8_t need,uint32_t timeout){if(!data)return false;const PIDDescriptor* d=findPID(1,pid);if(!d||d->responseBytes!=need)return false;uint8_t r[8],n=0;if(request(1,pid,0,0,r,sizeof(r),n,timeout)!=Status::Ok||n<static_cast<uint8_t>(need+2))return false;for(uint8_t i=0;i<need;++i)data[i]=r[i+2];return true;}
bool OpenOBD2::readRPM(uint16_t& o,uint32_t t){uint8_t d[2];return readMode01(0x0C,d,2,t)&&Decoder::mode01RPM(d,2,o);}
bool OpenOBD2::readVehicleSpeed(uint8_t& o,uint32_t t){uint8_t d[1];return readMode01(0x0D,d,1,t)&&Decoder::mode01VehicleSpeed(d,1,o);}
bool OpenOBD2::readCoolantTemperature(int16_t& o,uint32_t t){uint8_t d[1];return readMode01(0x05,d,1,t)&&Decoder::mode01CoolantTemperature(d,1,o);}
bool OpenOBD2::readEngineLoad(float& o,uint32_t t){uint8_t d[1];return readMode01(0x04,d,1,t)&&Decoder::mode01EngineLoad(d,1,o);}
bool OpenOBD2::readIntakePressure(uint8_t& o,uint32_t t){uint8_t d[1];return readMode01(0x0B,d,1,t)&&Decoder::mode01IntakePressure(d,1,o);}
bool OpenOBD2::readIntakeTemperature(int16_t& o,uint32_t t){uint8_t d[1];return readMode01(0x0F,d,1,t)&&Decoder::mode01IntakeTemperature(d,1,o);}
bool OpenOBD2::readMassAirFlow(float& o,uint32_t t){uint8_t d[2];return readMode01(0x10,d,2,t)&&Decoder::mode01MassAirFlow(d,2,o);}
bool OpenOBD2::readThrottlePosition(float& o,uint32_t t){uint8_t d[1];return readMode01(0x11,d,1,t)&&Decoder::mode01ThrottlePosition(d,1,o);}
bool OpenOBD2::readControlModuleVoltage(float& o,uint32_t t){uint8_t d[2];return readMode01(0x42,d,2,t)&&Decoder::mode01ControlModuleVoltage(d,2,o);}
}
