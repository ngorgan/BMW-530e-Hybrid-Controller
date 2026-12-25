#include "../BMW_DriverAcceleration.h"
#include "../BMW_LaunchManeuver.h"
#include <cassert>
#include <cstdio>
#include <cmath>

static void accel(BmwDriverAcceleration &a, unsigned start, unsigned count,
                  float pedal=23.0f, unsigned raw=32900) {
  for (unsigned i=0;i<count;++i) a.observe(start+i*200, pedal,raw,true);
}
static void profile(BmwLaunchManeuver &g,unsigned start,unsigned n,
                    float pedal0,float pedal1,unsigned raw0,unsigned raw1,
                    float kmh,float threshold) {
  for(unsigned i=0;i<n;++i){
    const float k=n==1?1.0f:(float)i/(float)(n-1);
    g.observe(start+i*200,kmh,threshold,pedal0+(pedal1-pedal0)*k,
              (uint16_t)lroundf(raw0+((float)raw1-(float)raw0)*k),true);
  }
}
int main(){
  // 1. Sustained real acceleration before the threshold: instant SPORT at it
  // without another 5-second delay. Independent of SOC, e.g. +3.5pp.
  {
    BmwDriverAcceleration a;
    accel(a,1000,26);
    assert(a.confirmed(6000));
    assert(!a.confirmed(6610)); // stale after CAN silence
  }
  // 2. A new acceleration only 3 s old at threshold: NOT falsely certified.
  {
    BmwDriverAcceleration a;
    accel(a,1000,16);
    assert(!a.confirmed(4000));
    accel(a,4200,11);
    assert(a.confirmed(6200));
  }
  // 3. Lift the pedal and longitudinal acceleration decays DURING the ordinary
  // 5 s confirmation above the speed threshold (old 2.7.32 blind spot).
  {
    BmwLaunchManeuver g;
    profile(g,1000,8,32,32,32900,32900,25.0f,17.0f);
    profile(g,2600,7,32,7,32900,32500,25.0f,17.0f);
    assert(g.readyToHold(3900,7));
    assert(g.evaluate(3900,7,32500,true)==BmwLaunchManeuver::SUSPEND);
    assert(g.holdCount==1);
    assert(g.evaluate(7000,3,32500,true)==BmwLaunchManeuver::SUSPEND);
    assert(g.gate==BmwLaunchManeuver::WAIT);
    assert(g.evaluate(7100,3,32500,true)==BmwLaunchManeuver::SUSPEND);
    // Reapplication is a NEW acceleration. Caller resets old preconfirmation.
    assert(g.evaluate(7200,19,32900,true)==BmwLaunchManeuver::RESUMED);
  }
  // 4. Release followed by negative longitudinal acceleration, even with no
  // suitable prior history: do not force SPORT after timeout.
  {
    BmwLaunchManeuver g;
    profile(g,1000,7,3,3,32400,32400,24.0f,18.0f);
    assert(g.readyToHold(2400,3));
    assert(g.evaluate(2400,3,32400,true)==BmwLaunchManeuver::SUSPEND);
  }
  // 5. Genuine new release cancels early driver intent (not the same 5 s).
  {
    BmwDriverAcceleration a;
    accel(a,1000,26);
    assert(a.confirmed(6000));
    a.observe(6200,4,32400,true);
    assert(!a.confirmed(6200));
    accel(a,6400,16);
    assert(!a.confirmed(9400));
    accel(a,9600,11);
    assert(a.confirmed(11600));
  }
  // 6. Raw sensors absent: no synthetic positive intent, legacy 5 s speed
  // confirmation remains the caller's fallback, not a sensor-induced deadlock.
  {
    BmwDriverAcceleration a;
    accel(a,1000,20);
    a.observe(5000,NAN,0,false);
    assert(!a.confirmed(6000));
    BmwLaunchManeuver g;
    assert(g.evaluate(6000,NAN,0,false)==BmwLaunchManeuver::PROCEED);
  }
  std::puts("2.7.34 driver-intent preread + normal/launch easing: PASS");
}
