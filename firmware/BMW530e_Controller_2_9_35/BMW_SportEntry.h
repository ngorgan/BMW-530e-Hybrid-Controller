#pragma once
#include <stdint.h>
#include <math.h>

// Ordinary EV -> SPORT: speed evidence is independent of pedal intent.
// A pedal HOLD can defer early entry, never the continuous-speed deadline.
struct BmwSportEntry {
  bool active=false;
  uint32_t started=0,last=0;
  void reset(){active=false;started=last=0;}
  bool observe(uint32_t now,float speed,float threshold,bool valid,uint32_t maxGap){
    if(!valid || !isfinite(speed) || !isfinite(threshold) || speed<=threshold){reset();return false;}
    if(!active || (uint32_t)(now-last)>maxGap){active=true;started=now;}
    last=now;return true;
  }
  uint32_t elapsed(uint32_t now) const {return active?(uint32_t)(now-started):0;}
  bool due(uint32_t now,uint32_t confirmMs) const {return active && elapsed(now)>=confirmMs;}
  bool ready(uint32_t now,uint32_t confirmMs,bool preconfirmed,bool easingBlocked) const {
    return active && (due(now,confirmMs) || (preconfirmed && !easingBlocked));
  }
};
