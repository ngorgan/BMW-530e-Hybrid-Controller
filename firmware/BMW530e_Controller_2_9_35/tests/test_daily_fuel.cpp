#include <cassert>
#include <cmath>
#include <cstdio>
#include "../BMW_DailyFuel.h"
#include "../BMW_CanObservers.h"

static void fuel(BmwCanObservers &o,BmwDailyFuelMeter &m,uint16_t raw,uint32_t ms){
  uint8_t b[2]={(uint8_t)raw,(uint8_t)(raw>>8)};
  uint64_t before=o.fuelTotalUl;
  o.onFrame(0x2C4,b,2,ms);
  bool startedNow=false;
  if(o.fuelSeen && !m.active){m.beginAfterFirstFuelFrame(20261123);startedNow=true;}
  if(!startedNow)m.addFuel((uint32_t)(o.fuelTotalUl-before));
}
int main(){
  BmwCanObservers obs;
  BmwDailyFuelMeter d;
  // Fuel and cycle must cover the same day. The odometer may recover lost 0x2BB deltas.
  fuel(obs,d,30000,1000);
  assert(d.active && d.fuelUl==0 && d.distanceUnits==0);
  assert(std::isnan(d.lPer100km(0.0f)));
  // 0.2 km EV + 0.3 km ICE measured from exactly the same baseline.
  d.addDistance(20000);
  fuel(obs,d,30150,1100);
  d.addDistance(30000);
  fuel(obs,d,30250,1200);
  assert(d.fuelUl==250 && d.distanceUnits==50000);
  assert(std::abs(d.km()-0.5f)<1e-6f);
  assert(std::abs(d.lPer100km(0.5f)-0.05f)<1e-6f);
  // Odometer recovers 0.1 km of previously missed 0x2BB distance.
  assert(std::abs(d.lPer100km(0.6f)-(0.00025f*100.0f/0.6f))<1e-6f);
  // Battery-only travel lowers average, fuel numerator unchanged.
  d.addDistance(50000);
  assert(std::abs(d.km()-1.0f)<1e-6f);
  assert(std::abs(d.lPer100km(1.0f)-0.025f)<1e-6f);
  // Day boundary resets both fuel and distance, same moment as D_cycle.
  d.reset(20261124);
  assert(!d.active && d.fuelUl==0 && d.distanceUnits==0);
  assert(std::isnan(d.lPer100km(1.0f)));
  // First frame next day is new baseline. No leaked prior-day fuel.
  fuel(obs,d,30350,1300);
  assert(d.active);
  // Same-boot first frame is a baseline: no prior-day fuel gets attributed.
  assert(d.fuelUl==0);
  // Persist state on ESP via NVS checkpoints; restored first-frame baseline.
  BmwDailyFuelMeter restored=d;
  BmwCanObservers obsReboot;
  fuel(obsReboot,restored,40000,1000);
  assert(restored.fuelUl==d.fuelUl);
  fuel(obsReboot,restored,40100,1100);
  assert(restored.fuelUl==d.fuelUl+100);
  puts("PASS 2.7.14 fuel/day D_cycle denominator, diagnostic 0x2BB, reset, reboot");
}
