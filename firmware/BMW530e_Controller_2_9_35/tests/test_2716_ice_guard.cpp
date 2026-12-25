#include <cassert>
#include <cstdint>
#include <iostream>
#include "../BMW_IceLinGuard.h"

int main(){
  BmwIceLinGuard g;
  const uint32_t t0 = 100000;
  g.observe(true,true,500,t0); // ICE was already ON; baseline is not a transition
  assert(!g.waitForIce(t0));
  g.sentAuto(false,t0); // Shadow transmitted COMFORT (BMW may keep ICE running)
  g.observe(true,true,500,t0+4000);
  assert(!g.waitForIce(t0+4000));
  g.observe(true,true,500,t0+4999);
  g.observe(true,true,0,t0+5000); // BMW finally stopped ICE 5 s later
  assert(g.waitForIce(t0+7000));   // SPORT at t0+7 would be premature
  assert(!g.waitForOppositeAuto(true,t0+7000)); // previous LIN gap already elapsed
  assert(g.waitForIce(t0+9999));
  assert(!g.waitForIce(t0+10000)); // first safe time: 5 s since actual RPM fell
  g.sentAuto(true,t0+10000);
  assert(g.waitForOppositeAuto(false,t0+12000));
  assert(!g.waitForOppositeAuto(true,t0+12000)); // same automatic mode is not reversed
  assert(!g.waitForOppositeAuto(false,t0+15000));
  // The reverse scenario: ICE starts after SPORT and quickly EV becomes desired.
  g.observe(true,true,550,t0+15500);
  assert(g.waitForIce(t0+17000));
  assert(!g.waitForIce(t0+20500));
  // A dropped CAN sample does not invent an ICE change.
  g.observe(true,false,0,t0+21000);
  assert(!g.waitForIce(t0+21000));
  // Waking from sleep must build a fresh baseline, not infer a transition.
  g.observe(false,false,0,t0+22000);
  g.observe(true,true,0,t0+23000);
  assert(!g.waitForIce(t0+23000));
  // Optional real state change during LOW_SOC still observed by this class.
  g.observe(true,true,500,t0+24000);
  assert(g.waitForIce(t0+24000));
  assert(!g.waitForIce(t0+29000));
  // 32-bit millis rollover.
  g.reset();
  g.observe(true,true,0,0xFFFFFF00U);
  g.observe(true,true,500,0xFFFFFF50U);
  assert(g.waitForIce(0x00000020U));
  assert(!g.waitForIce(uint32_t(0xFFFFFF50U+5000U)));
  std::cout << "PASS ICE RPM 5s gate, LIN opposite 5s, no false baseline, sleep, rollover\n";
}
