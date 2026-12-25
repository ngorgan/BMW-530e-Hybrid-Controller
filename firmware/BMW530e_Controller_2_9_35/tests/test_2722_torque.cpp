#include <cassert>
#include <cmath>
#include <cstdio>
#include "../BMW_DailyStats.h"
#include "../BMW_TorqueObserver.h"
static bool eq(double a,double b,double eps=1e-7){return std::fabs(a-b)<eps;}
int main(){
  // Zero-centered candidate has raw 2047/2048 ~ 0 Nm; verify bit slicing.
  assert(eq(bmwGearboxTorqueNm(0xF0,0x7F), -0.0)); // raw 0x7FF => 0 Nm
  assert(eq(bmwGearboxTorqueNm(0x00,0x80), 0.5)); // raw 0x800 => 0.5 Nm
  assert(bmwHvSourceWithTorque(true,0,true,120,true,false)==BMW_HV_RECOVERY);
  assert(bmwHvSourceWithTorque(true,1600,true,-90,true,false)==BMW_HV_RECOVERY);
  assert(bmwHvSourceWithTorque(true,1600,true,140,true,true)==BMW_HV_ICE_GENERATED);
  assert(bmwHvSourceWithTorque(true,1600,true,0,true,true)==BMW_HV_RECOVERY);
  assert(bmwHvSourceWithTorque(true,1600,false,NAN,true,true)==BMW_HV_RECOVERY);
  assert(bmwHvSourceWithTorque(true,1600,false,NAN,true,false)==BMW_HV_ICE_GENERATED);
  BmwDailyStats s;s.start(20782,0,false);
  s.observeEnergy(1000,true,true,-7.2f,true,25,true,1800,true,-90);
  s.observeEnergy(2000,true,true,-7.2f,true,25,true,1800,true,-90);
  s.observeEnergy(3000,true,true,-7.2f,true,25,true,1800,true,130);
  s.observeEnergy(4000,true,true,-7.2f,true,25,true,1800,true,0);
  assert(eq(s.hvChargeDriveKwh,0.006));
  assert(eq(s.hvRecoveryKwh,0.002));
  assert(eq(s.hvIceChargeKwh,0.004));
  assert(eq(s.hvUnknownKwh,0.0));
  assert(eq(s.hvChargeDriveKwh,s.hvRecoveryKwh+s.hvIceChargeKwh+s.hvUnknownKwh));
  puts("PASS 2.7.22 torque candidate decoder + split accounting");
}
