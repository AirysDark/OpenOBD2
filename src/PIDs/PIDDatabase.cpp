#include "PIDDatabase.h"
namespace openobd2 { namespace {
const PIDDescriptor pids[] = {
  {1,0x03,2,"Fuel system status","status"},
  {1,0x04,1,"Calculated engine load","%"},
  {1,0x05,1,"Engine coolant temperature","degC"},
  {1,0x06,1,"Short-term fuel trim bank 1","%"},
  {1,0x07,1,"Long-term fuel trim bank 1","%"},
  {1,0x08,1,"Short-term fuel trim bank 2","%"},
  {1,0x09,1,"Long-term fuel trim bank 2","%"},
  {1,0x0A,1,"Fuel pressure","kPa"},
  {1,0x0B,1,"Intake manifold absolute pressure","kPa"},
  {1,0x0C,2,"Engine speed","rpm"},
  {1,0x0D,1,"Vehicle speed","km/h"},
  {1,0x0E,1,"Timing advance","deg"},
  {1,0x0F,1,"Intake air temperature","degC"},
  {1,0x10,2,"Mass air flow","g/s"},
  {1,0x11,1,"Throttle position","%"},
  {1,0x14,2,"Oxygen sensor 1 voltage and short-term fuel trim","V, %"},
  {1,0x15,2,"Oxygen sensor 2 voltage and short-term fuel trim","V, %"},
  {1,0x16,2,"Oxygen sensor 3 voltage and short-term fuel trim","V, %"},
  {1,0x17,2,"Oxygen sensor 4 voltage and short-term fuel trim","V, %"},
  {1,0x18,2,"Oxygen sensor 5 voltage and short-term fuel trim","V, %"},
  {1,0x19,2,"Oxygen sensor 6 voltage and short-term fuel trim","V, %"},
  {1,0x1A,2,"Oxygen sensor 7 voltage and short-term fuel trim","V, %"},
  {1,0x1B,2,"Oxygen sensor 8 voltage and short-term fuel trim","V, %"},
  {1,0x1F,2,"Run time since engine start","s"},
  {1,0x21,2,"Distance travelled with MIL on","km"},
  {1,0x2C,1,"Commanded EGR","%"},
  {1,0x2D,1,"EGR error","%"},
  {1,0x2E,1,"Commanded evaporative purge","%"},
  {1,0x2F,1,"Fuel tank level","%"},
  {1,0x31,2,"Distance since diagnostic trouble codes cleared","km"},
  {1,0x32,2,"Evaporative system vapor pressure","Pa"},
  {1,0x33,1,"Barometric pressure","kPa"},
  {1,0x42,2,"Control module voltage","V"},
  {1,0x43,2,"Absolute load value","%"},
  {1,0x44,2,"Commanded equivalence ratio","ratio"},
  {1,0x45,1,"Relative throttle position","%"},
  {1,0x46,1,"Ambient air temperature","degC"},
  {1,0x4D,2,"Time run with MIL on","min"},
  {1,0x4C,1,"Commanded throttle actuator","%"},
  {1,0x4D,2,"Time run with MIL on","min"},
  {1,0x4E,2,"Time since diagnostic trouble codes cleared","min"}
};
const uint8_t count=static_cast<uint8_t>(sizeof(pids)/sizeof(pids[0]));
}
const PIDDescriptor* findPID(uint8_t mode,uint8_t pid){for(uint8_t i=0;i<count;++i)if(pids[i].mode==mode&&pids[i].pid==pid)return &pids[i];return 0;}
const PIDDescriptor* pidAt(uint8_t index){return index<count?&pids[index]:0;}
uint8_t pidCount(){return count;}
}
