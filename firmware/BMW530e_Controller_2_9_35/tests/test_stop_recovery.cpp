#include <cassert>
#include <cmath>
#include <iostream>
#include "../BMW_StopRecovery.h"

static void testLongStopFluid() {
  BmwStopRecovery s;
  s.capture(0,-4.3f,0.12f); // actual pre-stop FLUID
  s.beginAfterLongStop();
  assert(s.shouldKeepPrevious(0));   // 120 s stopped means ZERO movement
  assert(s.shouldKeepPrevious(5));   // acceleration 0->25 km/h is not SLOW
  assert(s.shouldKeepPrevious(14));
  assert(!s.shouldKeepPrevious(15));  // now independent traffic data
  assert(!s.recovering);
}
static void testJamAndWake() {
  BmwStopRecovery s;
  s.capture(2,14.0f,0.75f);  // real congestion before a red light
  s.beginAfterLongStop();
  assert(s.shouldKeepPrevious(10));
  assert(s.state == 2 && s.cTraffic == 14.0f);
  s.reset(); // vehicle session end: old traffic MUST NOT survive
  s.beginAfterLongStop();
  assert(!s.shouldKeepPrevious(0));
}
static void testPowerNoStandstillBias() {
  const int cap=160;
  float p[cap]{};
  uint32_t t[cap]{};
  bool m[cap]{};
  // 8.0 s stopped at 0 kW; then 3.6 s EV acceleration at 9 kW.
  for(int i=0;i<80;++i){t[i]=1000+i*100;p[i]=0;m[i]=false;}
  for(int i=80;i<116;++i){t[i]=9000+(i-80)*100;p[i]=9;m[i]=true;}
  BmwMovingHvResult w;
  assert(bmwMovingHvWindow(12500,p,t,m,cap,116,116,8900,10000,3,w));
  assert(w.movingSpanMs == 3500 && w.count == 36);
  assert(std::fabs(w.averageDischargeKw - 9.0f) < 0.001);
  assert(w.highDrawSeconds < 5.f); // short draw still NOT "free" <7 s
}
static void testPowerNotEnough() {
  float p[40]{};uint32_t t[40]{};bool m[40]{};
  for(int i=0;i<20;++i){ t[i]=10000+i*100;p[i]=0;m[i]=false; }
  for(int i=20;i<35;++i){ t[i]=12000+(i-20)*100;p[i]=8;m[i]=true; }
  BmwMovingHvResult w;
  assert(!bmwMovingHvWindow(13400,p,t,m,40,35,35,11900,10000,3,w));
  // 1.4 s movement is insufficient: demand fallback is 1.0, not 0.
}
static void testShortStopDiscardsOldMovement() {
  float p[100]{};uint32_t t[100]{};bool m[100]{};
  for(int i=0;i<30;++i){t[i]=1000+i*100;p[i]=1;m[i]=true;}
  for(int i=30;i<45;++i){t[i]=4000+(i-30)*100;p[i]=0;m[i]=false;}
  for(int i=45;i<85;++i){t[i]=5500+(i-45)*100;p[i]=9;m[i]=true;}
  BmwMovingHvResult w;
  assert(bmwMovingHvWindow(9400,p,t,m,100,85,85,5400,10000,3,w));
  assert(std::fabs(w.averageDischargeKw-9.0f)<0.001f);
}
static void testFluidThenNewSlow() {
  BmwStopRecovery s;
  s.capture(0,-5.0f,0.f);
  s.beginAfterLongStop();
  // A stop 5 s into a possible jam does not falsely add 90 stopped seconds.
  assert(s.shouldKeepPrevious(5));
  // Fifteen actual moving 1-Hz samples do release the old context.
  assert(!s.shouldKeepPrevious(15));
  s.capture(1,6.0f,0.3f);
  s.beginAfterLongStop();
  assert(s.shouldKeepPrevious(7));
  assert(s.state==1);
}
int main(){
 testLongStopFluid(); testJamAndWake(); testPowerNoStandstillBias();
 testPowerNotEnough(); testShortStopDiscardsOldMovement();testFluidThenNewSlow();
 std::cout<<"PASS 6 stop/restart/HV power cases\n";
}
