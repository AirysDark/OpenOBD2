#include <cassert>
#include <cmath>
#include <iostream>
#include "OpenOBD2.h"
#include "Translation/Decoder.h"
#include "PIDs/PIDDatabase.h"
class Fake:public openobd2::IDiagnosticTransport{public:bool fail=false;bool exchange(const uint8_t*q,uint8_t n,uint8_t*r,uint8_t cap,uint8_t&len,uint32_t)override{if(fail||!q||n!=2||q[0]!=1||q[1]!=0x0C||cap<4)return false;r[0]=0x41;r[1]=0x0C;r[2]=0x1A;r[3]=0xF8;len=4;return true;}};
int main(){uint16_t rpm=0;uint8_t rb[]={0x1A,0xF8};assert(openobd2::Decoder::mode01RPM(rb,2,rpm)&&rpm==1726);assert(!openobd2::Decoder::mode01RPM(rb,1,rpm));int16_t temp=0;uint8_t tb[]={0};assert(openobd2::Decoder::mode01CoolantTemperature(tb,1,temp)&&temp==-40);float load=0;uint8_t lb[]={255};assert(openobd2::Decoder::mode01EngineLoad(lb,1,load)&&std::fabs(load-100.0f)<0.001f);float maf=0;uint8_t mb[]={1,244};assert(openobd2::Decoder::mode01MassAirFlow(mb,2,maf)&&std::fabs(maf-5.0f)<0.001f);char dtc[6];assert(openobd2::Decoder::decodeDTC(1,0x33,dtc)&&dtc[0]=='P'&&dtc[1]=='0'&&dtc[2]=='1'&&dtc[3]=='3'&&dtc[4]=='3');assert(openobd2::findPID(1,0x0C)&&!openobd2::findPID(1,0xFE));Fake f;openobd2::OpenOBD2 obd(f);assert(obd.readRPM(rpm)&&rpm==1726);f.fail=true;assert(!obd.readRPM(rpm));std::cout<<"OpenOBD2 native tests passed\n";}
