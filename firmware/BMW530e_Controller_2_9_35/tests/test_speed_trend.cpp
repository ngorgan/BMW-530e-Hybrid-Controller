#include <cassert>
#include <iostream>
#include <cstdint>
#include "../BMW_SpeedTrend.h"
int main(){
  BmwSpeedTrend t;
  // Deceleration is recorded before the speed reaches its EV threshold.
  for (int i=0;i<=10;i++) {
    t.observe(1000U+500U*i, 35.0f - 2.5f*i, true);
    if (i<10) assert(!t.decliningFor5s(1000U+500U*i));
  }
  assert(t.decliningFor5s(6000U));
  // Small fluctuations may occur from CAN quantization.
  t.reset();
  const float b[]={25,24,23.5,24.3,22,21.5,20,19,18,15.5,12};
  for(int i=0;i<11;i++) t.observe(1000+i*500,b[i],true);
  assert(t.decliningFor5s(6000));
  // A genuine renewed acceleration cancels the falling-speed preconfirmation.
  t.reset();
  const float rebound[]={30,28,26,24,22,24,25,21,19,17,15};
  for(int i=0;i<11;i++) t.observe(1000+i*500,rebound[i],true);
  assert(!t.decliningFor5s(6000));
  // Near-constant speed cannot trigger an immediate return to EV.
  t.reset();
  for(int i=0;i<11;i++) t.observe(1000+i*500,20.0f-0.09f*i,true);
  assert(!t.decliningFor5s(6000));
  // A long sampling gap, or stale CAN, invalidates trend.
  t.reset();
  for(int i=0;i<7;i++) t.observe(i*500,30-i,true);
  t.observe(9000,12,true);
  assert(!t.decliningFor5s(9000));
  t.observe(9500,11,false);
  assert(!t.decliningFor5s(9500));
  // Wrap around millis (same chronology).
  t.reset();
  uint32_t base=UINT32_MAX-2999U;
  for(int i=0;i<11;i++) t.observe(base+500U*i,30.0f-1.5f*i,true);
  assert(t.decliningFor5s(base+5000U));
  std::cout<<"PASS speed downtrend 5s, rebounds/noise/gaps/wrap\n";
}
