#include "../BMW_LaunchManeuver.h"
#include <cassert>
#include <cstdio>
#include <cmath>

// CAN sampling approx 100ms; gate samples at 150ms.
void feed(BmwLaunchManeuver& g,unsigned start,unsigned n,float startPedal,float endPedal,
          unsigned startRaw,unsigned endRaw,float speed) {
  for(unsigned i=0;i<n;++i){
    const float k=(n==1?1.0f:(float)i/(float)(n-1));
    const float pedal=startPedal+(endPedal-startPedal)*k;
    const unsigned raw=(unsigned)lroundf((float)startRaw+((float)endRaw-(float)startRaw)*k);
    g.observe(start+i*200,speed,20.0f,pedal,(uint16_t)raw,true);
  }
}
int main(){
  // Sustained positive acceleration -> original instantaneous SPORT after
  // the existing SOC preconfirmation; no new unconditional delay.
  {
    BmwLaunchManeuver g;
    feed(g,1000,7,30,36,32700,32900,18.0f);
    assert(!g.readyToHold(2400,36));
    assert(g.evaluate(2400,36,32900,true)==BmwLaunchManeuver::PROCEED);
    assert(g.holdCount==0);
  }
  // Release the pedal and soften acceleration while BOTH remain positive.
  {
    BmwLaunchManeuver g;
    feed(g,1000,6,32,32,32900,32900,17.0f);
    feed(g,2200,6,32,9,32890,32580,19.5f);
    assert(g.readyToHold(3250,9));
    assert(g.evaluate(3250,9,32580,true)==BmwLaunchManeuver::SUSPEND);
    assert(g.gate==BmwLaunchManeuver::HOLD && g.holdCount==1);
    // Even after the clarification timeout, no forced ICE when no
    // positive acceleration is observed.
    assert(g.evaluate(6550,6,32510,true)==BmwLaunchManeuver::SUSPEND);
    assert(g.gate==BmwLaunchManeuver::WAIT);
    // New pedal pressure + positive longitudinal acceleration -> SPORT now.
    assert(g.evaluate(6850,18,32720,true)==BmwLaunchManeuver::RESUMED);
    assert(g.resumeCount==1);
  }
  // If speed falls below threshold, the prospective command is CANCELLED.
  {
    BmwLaunchManeuver g;
    feed(g,1000,6,28,28,32850,32850,17.0f);
    feed(g,2200,6,28,7,32850,32560,19.7f);
    assert(g.evaluate(3250,7,32560,true)==BmwLaunchManeuver::SUSPEND);
    g.lostThreshold();
    assert(g.gate==BmwLaunchManeuver::CLEAR && g.cancelCount==1);
    assert(g.evaluate(4700,21,32800,true)==BmwLaunchManeuver::PROCEED);
  }
  // A genuinely positive and sustained small acceleration can finish the
  // bounded hold without requiring a second large pedal pulse.
  {
    BmwLaunchManeuver g;
    feed(g,1000,6,28,28,32850,32850,17.0f);
    feed(g,2200,6,28,19,32850,32600,19.6f);
    assert(g.evaluate(3250,19,32600,true)==BmwLaunchManeuver::SUSPEND);
    assert(g.evaluate(4250,19,32730,true)==BmwLaunchManeuver::SUSPEND); // 2 s hold
    assert(g.evaluate(5350,19,32730,true)==BmwLaunchManeuver::RESUMED);
  }
  // Signals missing: fail open to the old EV START logic rather than trapping
  // the module in COMFORT or inheriting a stale pedal signal.
  {
    BmwLaunchManeuver g;
    feed(g,1000,6,30,30,32900,32900,17.0f);
    feed(g,2200,6,30,8,32900,32560,19.0f);
    assert(g.evaluate(3250,8,32560,true)==BmwLaunchManeuver::SUSPEND);
    assert(g.evaluate(3380,NAN,32560,false)==BmwLaunchManeuver::RESUMED);
    assert(g.resumeCount==1);
  }
  // Driver has already reapplied the pedal BEFORE the threshold: old easing
  // evidence must NOT trigger a hold at the new crossing.
  {
    BmwLaunchManeuver g;
    feed(g,1000,6,30,30,32900,32900,17.0f);
    feed(g,2200,6,30,8,32900,32560,19.0f);
    assert(!g.readyToHold(3250,18));
    assert(g.evaluate(3250,18,32800,true)==BmwLaunchManeuver::PROCEED);
  }
  std::puts("2.7.32 EV START maneuver gate: PASS");
}
