#pragma once
#include <stdint.h>
#include <math.h>

// 2.9.35: preserve thermal hysteresis, select launch threshold by traffic.
// The threshold is refreshed at standstill and frozen through the launch.
// A request to AUTO-LIN, never direct control of engine or transmission.
struct BmwWarmup {
  static constexpr float ENTER_C=85.0f, EXIT_C=90.0f;
  static constexpr float START_SPEED_KMH=15.0f, STOP_SPEED_KMH=0.5f;
  enum Result:uint8_t { NORMAL, SPORT, EV_LAUNCH, HOLD_STOP };
  bool armed=false, holding=false, launch=false, initialized=false, active=false;
  bool holdStop=false;
  float sportKmh=START_SPEED_KMH;
  void reset(){*this=BmwWarmup();}
  void invalidate(){holding=false;launch=false;active=false;holdStop=false;sportKmh=START_SPEED_KMH;}
  static bool plausible(float coolant){return isfinite(coolant) && coolant>=-40.0f && coolant<=130.0f;}
  // No unrelated EV economy exception or invalid value may authorize a
  // thermal launch. SLOW/JAM retain the original fixed threshold.
  static float trafficSportKmh(bool slowOrJam,float normalKmh){
    if(slowOrJam || !isfinite(normalKmh))return START_SPEED_KMH;
    return fmaxf(START_SPEED_KMH,normalKmh);
  }
  Result observe(uint32_t now,bool valid,float coolant,float speed,bool iceOn,
                 float candidateSportKmh=START_SPEED_KMH){
    (void)now;
    if(!valid || !isfinite(speed) || speed<0 || !plausible(coolant)){
      invalidate();return NORMAL;
    }
    if(!initialized){initialized=true;armed=coolant<EXIT_C;}
    if(coolant>=EXIT_C){armed=false;invalidate();return NORMAL;}
    if(coolant<ENTER_C)armed=true;
    if(!armed){invalidate();return NORMAL;}
    // A real stop starts a new launch. Keep its threshold stable even if
    // traffic is reclassified after the first 15 moving observations.
    // Recompute after a new stop or after invalid/sleep data.
    if(!active || speed<=STOP_SPEED_KMH)
      sportKmh=trafficSportKmh(false,candidateSportKmh);
    active=true;holdStop=false;
    if(speed<=STOP_SPEED_KMH){
      launch=!iceOn;holding=iceOn;holdStop=iceOn;
      return iceOn?HOLD_STOP:EV_LAUNCH;
    }
    if(iceOn || speed>=sportKmh)launch=false;
    holding=!launch;
    return launch?EV_LAUNCH:SPORT;
  }
};
