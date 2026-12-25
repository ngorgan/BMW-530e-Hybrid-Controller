#include <cassert>
#include <cstdint>
#include <cmath>
#include <iostream>
#include "../BMW_AdaptiveEv.h"
static void step(BmwAdaptiveEv& x,uint32_t t,bool rpm,bool sport=false,float v=8){
    x.observe(t,true,rpm,v,sport);
}
int main(){
  BmwAdaptiveEv x;
  // At no errors, old 5-second below threshold or preconfirmed descent stays.
  assert(x.requiredMs(5000,false,false,true)==5000);
  assert(x.requiredMs(5000,true,false,true)==0);
  x.onAutoComfort(1000,false,true); // not from SPORT -> no learning
  assert(!x.evaluating);
  x.onAutoComfort(2000,true,true);
  for(uint32_t t=2500;t<=4500;t+=500)step(x,t,true);
  step(x,5000,true,true); // premature return, no actual ICE off
  assert(x.caution==1 && x.earlyReversals==1);
  assert(x.requiredMs(5000,false,false,true)==7000);
  assert(x.requiredMs(5000,true,false,true)==2000);
  assert(x.requiredMs(5000,false,true,true)==5000); // stop exception
  assert(x.requiredMs(5000,true,true,true)==0);
  assert(x.requiredMs(5000,false,false,false)==5000); // ICE actually off
  // A second premature COMFORT that *did* stop ICE is costlier.
  x.onAutoComfort(10000,true,true);
  step(x,10500,true);
  step(x,11000,false);
  for(uint32_t t=11500;t<=13500;t+=500)step(x,t,false);
  step(x,14000,true,true);
  assert(x.caution==3 && x.earlyReversals==2);
  assert(x.requiredMs(5000,false,false,true)==11000);
  assert(x.requiredMs(5000,true,false,true)==6000);
  // Saturated caution does not grow beyond 3, no 30s latch or timeout.
  x.onAutoComfort(20000,true,true);
  for(uint32_t t=20500;t<=24500;t+=500)step(x,t,true);
  step(x,25000,true,true);
  assert(x.caution==3);
  // Valid actual EV time reduces caution gradually.
  x.onAutoComfort(30000,true,true);
  for(uint32_t t=30500;t<=49000;t+=500)step(x,t,false,false,18);
  assert(!x.evaluating && x.caution==2 && x.usefulEv==1);
  // Each success reduces a level, no forced mode switching at any time.
  x.onAutoComfort(60000,true,true);
  for(uint32_t t=60500;t<=79000;t+=500)step(x,t,false,false,20);
  assert(x.caution==1 && x.usefulEv==2);
  // No evidence = no penalty, except the normal gradual 180-second decay.
  x.onAutoComfort(80000,true,true);
  step(x,80500,true);
  step(x,81000,true);
  step(x,81500,true);
  x.observe(84000,false,true,8,false); // lost CAN, CANCEL
  assert(!x.evaluating && x.caution==1);
  step(x,80000+180001,true);
  assert(x.caution==0);
  // The observation must NOT turn arbitrary code paths into physical commands.
  x.onAutoComfort(300000,true,false);assert(!x.evaluating);
  // BMW autonomously restarts ICE before a good EV interval is complete:
  // no unjustified success or penalty.
  x.onAutoComfort(301000,true,true);
  for(uint32_t t=301500;t<=307500;t+=500)step(x,t,false,false,8);
  step(x,308000,true,false,8);
  assert(!x.evaluating && x.usefulEv==2 && x.caution==0);
  x.onAutoComfort(310000,true,true);
  x.cancel();step(x,312000,true,true);assert(x.caution==0);
  // Rollover arithmetic is monotonic in uint32_t time differences.
  x.reset();
  uint32_t nearWrap=UINT32_MAX-5000;
  x.onAutoComfort(nearWrap,true,true);
  for(uint32_t dt=500;dt<5000;dt+=500)step(x,nearWrap+dt,true);
  step(x,nearWrap+5000,true,true);
  assert(x.caution==1);
  std::cout << "PASS 2.7.24 adaptive ICE->EV learning, early reversals, useful EV, stop, CAN gaps, overflow\n";
}
