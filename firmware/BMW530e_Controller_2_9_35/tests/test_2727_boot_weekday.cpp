#include <cassert>
#include <cmath>
#include <cstdio>
#include "../BMW_BootSync.h"
#include "../BMW_EnergyPlan.h"
static bool closeEnough(float a,float b){return fabsf(a-b)<0.02f;}
int main(){
  BmwBootSync a; RequestedMode r=REQUEST_SPORT;
  assert(a.pending && a.suppressOutput(REQUEST_EV));
  assert(!a.observeFreshRpm(false,0,r));
  assert(a.pending && a.suppressOutput(REQUEST_SPORT));
  assert(a.observeFreshRpm(true,0,r) && r==REQUEST_EV);
  // 2.9.10: after fresh RPM, no extra hold until a mode transition.
  assert(!a.suppressOutput(REQUEST_EV));
  assert(!a.suppressOutput(REQUEST_SPORT));
  a.reset();
  assert(a.observeFreshRpm(true,1700,r) && r==REQUEST_SPORT);
  assert(!a.suppressOutput(REQUEST_SPORT));
  assert(!a.suppressOutput(REQUEST_EV));
  a.reset();a.observeFreshRpm(true,100,r);assert(r==REQUEST_EV);
  a.manualTx();assert(!a.suppressOutput(REQUEST_EV));

  const auto wk=BmwWeekdaySocTarget::referenceKm;
  // 2026-11-26 Thu, 27 Fri, 28 Sat, 29 Sun, 30 Mon.
  const uint32_t base=1795651200UL; // UTC-equivalent midnight 2026-11-26 for synthetic local epoch
  assert(BmwWeekdaySocTarget::isoWeekday(base)==4);
  assert(BmwWeekdaySocTarget::isoWeekday(base+86400)==5);
  assert(BmwWeekdaySocTarget::isoWeekday(base+2*86400)==6);
  assert(BmwWeekdaySocTarget::isoWeekday(base+3*86400)==7);
  assert(BmwWeekdaySocTarget::isoWeekday(base+4*86400)==1);
  assert(closeEnough(wk(true,4,0,0),112));
  assert(closeEnough(wk(true,4,15,59),112));
  assert(closeEnough(wk(true,4,16,0),112));
  assert(closeEnough(wk(true,4,16,9),112));
  assert(closeEnough(wk(true,4,16,10),111));
  assert(closeEnough(wk(true,4,17,0),106));
  assert(closeEnough(wk(true,4,17,50),101));
  assert(closeEnough(wk(true,4,18,0),100));
  assert(closeEnough(wk(true,4,19,0),100));
  for(int h=0;h<24;++h){assert(wk(true,6,h,20)==100);assert(wk(true,7,h,30)==100);}
  assert(closeEnough(wk(false,4,14,0),100));
  assert(closeEnough(wk(true,0,14,0),100));
  assert(closeEnough(wk(true,5,14,0),112));
  assert(closeEnough(wk(true,1,14,0),112));
  assert(closeEnough(wk(true,4,16,30),109));
  assert(closeEnough(BmwEnergyPlan::socTarget(40.0f,112.0f),67.85714f));
  assert(closeEnough(BmwEnergyPlan::socTarget(40.0f),64.0f));
  assert(closeEnough(BmwEnergyPlan::socTarget(100.0f,112.0f),19.64285f));
  assert(closeEnough(BmwEnergyPlan::socTarget(112.0f,112.0f),10.0f));
  assert(closeEnough(BmwEnergyPlan::socTarget(120.0f,100.0f),10.0f));
  puts("PASS 2.7.27 startup observed RPM + weekday effective SOC reference");
}
