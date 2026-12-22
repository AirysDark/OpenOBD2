#ifndef OPENOBD2_H
#define OPENOBD2_H
#include <stdint.h>
#include "Transport/IDiagnosticTransport.h"
#include "Translation/Decoder.h"
namespace openobd2 {
enum class Status:uint8_t{Ok=0,TransportError,Timeout,BufferTooSmall,NegativeResponse,MalformedResponse,UnsupportedPid};
class OpenOBD2 {
public:
 explicit OpenOBD2(IDiagnosticTransport& transport);
 Status request(uint8_t mode,uint8_t pid,const uint8_t* extra,uint8_t extraLength,uint8_t* response,uint8_t responseCapacity,uint8_t& responseLength,uint32_t timeoutMs=1000);
 // Read the four-byte Mode 01 support bitmap for base PID 00, 20, 40, ... C0.
 // Bit 7 of bitmap[0] describes basePid+1; bit 0 of bitmap[3] describes basePid+32.
 bool readSupportedPidBitmap(uint8_t basePid,uint8_t bitmap[4],uint32_t timeoutMs=1000);
 // Reports whether the ECU's Mode 01 support bitmap advertises PID 01..E0.
 bool isPidSupported(uint8_t pid,bool& supported,uint32_t timeoutMs=1000);
 // Combines local PID registration with the ECU's advertised support bitmap.
 bool isRegisteredPidSupported(uint8_t pid,bool& supported,uint32_t timeoutMs=1000);
 // Read raw Mode 01 PID data bytes (without the positive-response mode/PID prefix).
 // dataLength is set to zero on failure; capacity must fit the PID's registered payload.
 bool readMode01Raw(uint8_t pid,uint8_t* data,uint8_t capacity,uint8_t& dataLength,uint32_t timeoutMs=1000);
 bool readFuelSystemStatus(FuelSystemStatus& bank1,FuelSystemStatus& bank2,uint32_t timeoutMs=1000);
 bool readOxygenSensor1(OxygenSensorReading& reading,uint32_t timeoutMs=1000);
 bool readOxygenSensor2(OxygenSensorReading& reading,uint32_t timeoutMs=1000);
 bool readOxygenSensor3(OxygenSensorReading& reading,uint32_t timeoutMs=1000);
 bool readOxygenSensor4(OxygenSensorReading& reading,uint32_t timeoutMs=1000);
 bool readOxygenSensor5(OxygenSensorReading& reading,uint32_t timeoutMs=1000);
 bool readOxygenSensor6(OxygenSensorReading& reading,uint32_t timeoutMs=1000);
 bool readOxygenSensor7(OxygenSensorReading& reading,uint32_t timeoutMs=1000);
 bool readOxygenSensor8(OxygenSensorReading& reading,uint32_t timeoutMs=1000);
 bool readRPM(uint16_t&,uint32_t timeoutMs=1000); bool readVehicleSpeed(uint8_t&,uint32_t timeoutMs=1000);
 bool readShortTermFuelTrimBank1(float& percent,uint32_t timeoutMs=1000);
 bool readLongTermFuelTrimBank1(float& percent,uint32_t timeoutMs=1000);
 bool readShortTermFuelTrimBank2(float& percent,uint32_t timeoutMs=1000);
 bool readLongTermFuelTrimBank2(float& percent,uint32_t timeoutMs=1000);
 bool readCoolantTemperature(int16_t&,uint32_t timeoutMs=1000); bool readEngineLoad(float&,uint32_t timeoutMs=1000);
 bool readFuelPressure(uint16_t&,uint32_t timeoutMs=1000); bool readIntakePressure(uint8_t&,uint32_t timeoutMs=1000); bool readTimingAdvance(float&,uint32_t timeoutMs=1000); bool readIntakeTemperature(int16_t&,uint32_t timeoutMs=1000);
 bool readMassAirFlow(float&,uint32_t timeoutMs=1000); bool readThrottlePosition(float&,uint32_t timeoutMs=1000); bool readFuelTankLevel(float&,uint32_t timeoutMs=1000); bool readControlModuleVoltage(float&,uint32_t timeoutMs=1000); bool readAmbientTemperature(int16_t&,uint32_t timeoutMs=1000);
 bool readCommandedEgr(float& percent,uint32_t timeoutMs=1000);
 bool readEgrError(float& percent,uint32_t timeoutMs=1000);
 bool readCommandedEvaporativePurge(float& percent,uint32_t timeoutMs=1000);
 bool readBarometricPressure(uint8_t& kPa,uint32_t timeoutMs=1000);
 bool readRunTimeSinceEngineStart(uint16_t& seconds,uint32_t timeoutMs=1000);
 bool readDistanceWithMILOn(uint16_t& kilometres,uint32_t timeoutMs=1000);
 bool readDistanceSinceCodesCleared(uint16_t& kilometres,uint32_t timeoutMs=1000);
 bool readEvapSystemVaporPressure(float& pressurePa,uint32_t timeoutMs=1000);
 bool readAbsoluteLoad(float& percent,uint32_t timeoutMs=1000);
 bool readCommandedEquivalenceRatio(float& ratio,uint32_t timeoutMs=1000);
 bool readRelativeThrottlePosition(float& percent,uint32_t timeoutMs=1000);
 bool readCommandedThrottleActuator(float& percent,uint32_t timeoutMs=1000);
 bool readRunTimeWithMILOn(uint16_t& minutes,uint32_t timeoutMs=1000);
 bool readTimeSinceCodesCleared(uint16_t& minutes,uint32_t timeoutMs=1000);
private:
 IDiagnosticTransport& transport_;
 bool readMode01(uint8_t pid,uint8_t* data,uint8_t requiredBytes,uint32_t timeoutMs);
};
}
#endif
