#include <cassert>
#include <cmath>
#include <cstdio>
#include "../BMW_DailyStats.h"
static bool near(double a,double b,double eps=1e-8){return std::fabs(a-b)<=eps;}
int main(){
  int8_t side=0;
  bmwRememberTorqueSide(side,true,1450,true,-50.0f);
  assert(side==-1);
  bmwRememberTorqueSide(side,true,1450,true,-7.0f);
  assert(side==-1);
  bmwRememberTorqueSide(side,true,1450,true,-0.5f);
  assert(bmwHvSourceWithTorque(true,1450,true,-0.5f,false,false,side)==BMW_HV_RECOVERY);
  bmwRememberTorqueSide(side,true,1450,true,0.0f);
  assert(bmwHvSourceWithTorque(true,1450,true,0.0f,false,false,side)==BMW_HV_RECOVERY);
  bmwRememberTorqueSide(side,true,1450,true,0.5f);
  assert(side==1);
  assert(bmwHvSourceWithTorque(true,1450,true,0.5f,false,false,side)==BMW_HV_ICE_GENERATED);
  bmwRememberTorqueSide(side,true,1450,true,0.0f);
  assert(bmwHvSourceWithTorque(true,1450,true,0.0f,false,false,side)==BMW_HV_ICE_GENERATED);
  bmwRememberTorqueSide(side,true,0,true,-40.f);
  assert(side==0); // Reset when ICE goes OFF
  assert(bmwHvSourceWithTorque(true,0,true,-40.f,false,false,side)==BMW_HV_RECOVERY);
  assert(bmwHvSourceWithTorque(true,1450,false,NAN,true,true,side)==BMW_HV_RECOVERY);
  assert(bmwHvSourceWithTorque(true,1450,false,NAN,true,false,side)==BMW_HV_ICE_GENERATED);
  assert(bmwHvSourceWithTorque(false,1450,true,25.f,true,false,side)==BMW_HV_UNKNOWN);
  assert(bmwHvSourceWithTorque(true,1450,true,0,false,false,side)==BMW_HV_UNKNOWN);

  BmwDailyStats d;d.start(20261125,0,false);
  // Integrate 1s at -3.6 kW: each accepted interval is 1 Wh. Only the
  // preceding 0 Nm state decides the bucket, NOT a +/-8 Nm dead band.
  d.observeEnergy(1000,true,true,3.0f,true,20,true,1400,true,-4.f);
  d.observeEnergy(2000,true,true,-3.6f,true,20,true,1400,true,-1.f);
  d.observeEnergy(3000,true,true,-3.6f,true,20,true,1400,true,0.f);
  d.observeEnergy(4000,true,true,-3.6f,true,20,true,1400,true,+1.f);
  d.observeEnergy(5000,true,true,-3.6f,true,20,true,1400,true,0.f);
  assert(near(d.hvRecoveryKwh,0.002));
  assert(near(d.hvIceChargeKwh,0.002));
  assert(near(d.hvUnknownKwh,0.0));
  assert(near(d.hvChargeDriveKwh,d.hvRecoveryKwh+d.hvIceChargeKwh+d.hvUnknownKwh));
  // Start a new service day => no stale side crosses day boundary.
  d.start(20261126,0,false);
  assert(d.lastTorqueSide==0);
  puts("PASS 2.7.23 signed torque to exact zero, ICE transition, energy conservation");
}
