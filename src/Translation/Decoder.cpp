#include "Decoder.h"
namespace openobd2 { namespace Decoder {
static bool has(const uint8_t* d, uint8_t n, uint8_t need) { return d != 0 && n >= need; }
static float pct(uint8_t a) { return (static_cast<float>(a) * 100.0f) / 255.0f; }
static uint16_t word(const uint8_t* d) { return static_cast<uint16_t>(static_cast<uint16_t>(d[0]) * 256U + d[1]); }
bool mode01FuelSystemStatus(const uint8_t* d,uint8_t n,FuelSystemStatus& bank1,FuelSystemStatus& bank2){if(!has(d,n,2))return false;bank1=static_cast<FuelSystemStatus>(d[0]&0x03U);bank2=static_cast<FuelSystemStatus>(d[1]&0x03U);return true;}
bool mode01EngineLoad(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=pct(d[0]);return true;}
static float fuelTrim(uint8_t a) { return (static_cast<float>(a) - 128.0f) * (100.0f / 128.0f); }
bool mode01OxygenSensor(const uint8_t* d,uint8_t n,OxygenSensorReading& o){if(!has(d,n,2))return false;o.voltage=static_cast<float>(d[0])/200.0f;o.shortTermFuelTrimPercent=fuelTrim(d[1]);return true;}
bool mode01ShortTermFuelTrimBank1(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=fuelTrim(d[0]);return true;}
bool mode01LongTermFuelTrimBank1(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=fuelTrim(d[0]);return true;}
bool mode01ShortTermFuelTrimBank2(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=fuelTrim(d[0]);return true;}
bool mode01LongTermFuelTrimBank2(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=fuelTrim(d[0]);return true;}
bool mode01CoolantTemperature(const uint8_t* d,uint8_t n,int16_t& o){if(!has(d,n,1))return false;o=static_cast<int16_t>(d[0])-40;return true;}
bool mode01FuelPressure(const uint8_t* d,uint8_t n,uint16_t& o){if(!has(d,n,1))return false;o=static_cast<uint16_t>(d[0])*3U;return true;}
bool mode01IntakePressure(const uint8_t* d,uint8_t n,uint8_t& o){if(!has(d,n,1))return false;o=d[0];return true;}
bool mode01RPM(const uint8_t* d,uint8_t n,uint16_t& o){if(!has(d,n,2))return false;o=static_cast<uint16_t>(word(d)/4U);return true;}
bool mode01VehicleSpeed(const uint8_t* d,uint8_t n,uint8_t& o){if(!has(d,n,1))return false;o=d[0];return true;}
bool mode01TimingAdvance(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=static_cast<float>(d[0])/2.0f-64.0f;return true;}
bool mode01IntakeTemperature(const uint8_t* d,uint8_t n,int16_t& o){if(!has(d,n,1))return false;o=static_cast<int16_t>(d[0])-40;return true;}
bool mode01MassAirFlow(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,2))return false;o=static_cast<float>(word(d))/100.0f;return true;}
bool mode01ThrottlePosition(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=pct(d[0]);return true;}
bool mode01FuelTankLevel(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=pct(d[0]);return true;}
bool mode01CommandedEgr(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=pct(d[0]);return true;}
bool mode01EgrError(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=fuelTrim(d[0]);return true;}
bool mode01CommandedEvaporativePurge(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=pct(d[0]);return true;}
bool mode01BarometricPressure(const uint8_t* d,uint8_t n,uint8_t& o){if(!has(d,n,1))return false;o=d[0];return true;}
bool mode01EvapSystemVaporPressure(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,2))return false;o=(static_cast<float>(word(d))-32768.0f)/4.0f;return true;}
bool mode01AbsoluteLoad(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,2))return false;o=(static_cast<float>(word(d))*100.0f)/255.0f;return true;}
bool mode01CommandedEquivalenceRatio(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,2))return false;o=(static_cast<float>(word(d))*2.0f)/65536.0f;return true;}
bool mode01RelativeThrottlePosition(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=pct(d[0]);return true;}
bool mode01CommandedThrottleActuator(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,1))return false;o=pct(d[0]);return true;}
bool mode01RunTimeWithMILOn(const uint8_t* d,uint8_t n,uint16_t& o){if(!has(d,n,2))return false;o=word(d);return true;}
bool mode01TimeSinceCodesCleared(const uint8_t* d,uint8_t n,uint16_t& o){if(!has(d,n,2))return false;o=word(d);return true;}
bool mode01ControlModuleVoltage(const uint8_t* d,uint8_t n,float& o){if(!has(d,n,2))return false;o=static_cast<float>(word(d))/1000.0f;return true;}
bool mode01AmbientTemperature(const uint8_t* d,uint8_t n,int16_t& o){if(!has(d,n,1))return false;o=static_cast<int16_t>(d[0])-40;return true;}
bool mode01RunTimeSinceEngineStart(const uint8_t* d,uint8_t n,uint16_t& o){if(!has(d,n,2))return false;o=word(d);return true;}
bool mode01DistanceWithMILOn(const uint8_t* d,uint8_t n,uint16_t& o){if(!has(d,n,2))return false;o=word(d);return true;}
bool mode01DistanceSinceCodesCleared(const uint8_t* d,uint8_t n,uint16_t& o){if(!has(d,n,2))return false;o=word(d);return true;}
bool decodeDTC(uint8_t a,uint8_t b,char out[6]){if(!out)return false;static const char family[]={'P','C','B','U'};static const char hex[]="0123456789ABCDEF";out[0]=family[(a>>6)&3U];out[1]=static_cast<char>('0'+((a>>4)&3U));out[2]=hex[a&15U];out[3]=hex[(b>>4)&15U];out[4]=hex[b&15U];out[5]='\0';return true;}
} }
