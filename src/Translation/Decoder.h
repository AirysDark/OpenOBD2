#ifndef OPENOBD2_DECODER_H
#define OPENOBD2_DECODER_H
#include <stdint.h>
namespace openobd2 {
struct OxygenSensorReading { float voltage; float shortTermFuelTrimPercent; };
enum class FuelSystemStatus : uint8_t { OpenLoopInsufficientTemperature = 0, ClosedLoopOxygenFeedback = 1, OpenLoopLoadOrDeceleration = 2, OpenLoopSystemFault = 3 };
namespace Decoder {
bool mode01FuelSystemStatus(const uint8_t*, uint8_t, FuelSystemStatus&, FuelSystemStatus&);
bool mode01OxygenSensor(const uint8_t*, uint8_t, OxygenSensorReading&);
bool mode01EngineLoad(const uint8_t*, uint8_t, float&);
bool mode01ShortTermFuelTrimBank1(const uint8_t*, uint8_t, float&);
bool mode01LongTermFuelTrimBank1(const uint8_t*, uint8_t, float&);
bool mode01ShortTermFuelTrimBank2(const uint8_t*, uint8_t, float&);
bool mode01LongTermFuelTrimBank2(const uint8_t*, uint8_t, float&);
bool mode01CoolantTemperature(const uint8_t*, uint8_t, int16_t&);
bool mode01FuelPressure(const uint8_t*, uint8_t, uint16_t&);
bool mode01IntakePressure(const uint8_t*, uint8_t, uint8_t&);
bool mode01RPM(const uint8_t*, uint8_t, uint16_t&);
bool mode01VehicleSpeed(const uint8_t*, uint8_t, uint8_t&);
bool mode01TimingAdvance(const uint8_t*, uint8_t, float&);
bool mode01IntakeTemperature(const uint8_t*, uint8_t, int16_t&);
bool mode01MassAirFlow(const uint8_t*, uint8_t, float&);
bool mode01ThrottlePosition(const uint8_t*, uint8_t, float&);
bool mode01FuelTankLevel(const uint8_t*, uint8_t, float&);
bool mode01CommandedEgr(const uint8_t*, uint8_t, float&);
bool mode01EgrError(const uint8_t*, uint8_t, float&);
bool mode01CommandedEvaporativePurge(const uint8_t*, uint8_t, float&);
bool mode01BarometricPressure(const uint8_t*, uint8_t, uint8_t&);
bool mode01EvapSystemVaporPressure(const uint8_t*, uint8_t, float& pressurePa);
bool mode01AbsoluteLoad(const uint8_t*, uint8_t, float& percent);
bool mode01CommandedEquivalenceRatio(const uint8_t*, uint8_t, float& ratio);
bool mode01RelativeThrottlePosition(const uint8_t*, uint8_t, float& percent);
bool mode01CommandedThrottleActuator(const uint8_t*, uint8_t, float& percent);
bool mode01RunTimeWithMILOn(const uint8_t*, uint8_t, uint16_t& minutes);
bool mode01TimeSinceCodesCleared(const uint8_t*, uint8_t, uint16_t& minutes);
bool mode01ControlModuleVoltage(const uint8_t*, uint8_t, float&);
bool mode01AmbientTemperature(const uint8_t*, uint8_t, int16_t&);
bool mode01RunTimeSinceEngineStart(const uint8_t*, uint8_t, uint16_t&);
bool mode01DistanceWithMILOn(const uint8_t*, uint8_t, uint16_t&);
bool mode01DistanceSinceCodesCleared(const uint8_t*, uint8_t, uint16_t&);
bool decodeDTC(uint8_t, uint8_t, char output[6]);
} }
#endif
