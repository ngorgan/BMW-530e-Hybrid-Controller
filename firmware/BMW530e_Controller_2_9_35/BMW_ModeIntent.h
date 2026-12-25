#pragma once
#include <stdint.h>
#include <math.h>

// One qualified decision per control cycle. A requested mode is not evidence
// that BMW has selected it. Output may only use this cycle's authorization.
struct BmwModeIntent {
  enum Kind : uint8_t {
    HOLD, NORMAL_EV, NORMAL_SPORT, LAUNCH_SPORT, EARLY_SPORT,
    STOP_EV, LAUNCH_EV, JAM_EV, COLD_SPORT, GLIDE_EV, WARMUP_EV, WARMUP_SPORT, ECO_COMFORT
  };
  Kind kind=HOLD;
  bool qualified=false;
  void beginCycle(){qualified=false;}
  void clear(){kind=HOLD;qualified=false;}
  void select(Kind k){kind=k;qualified=k!=HOLD;}
  bool normal() const {return kind==NORMAL_EV || kind==NORMAL_SPORT || kind==LAUNCH_SPORT;}
  bool normalStillNeeded(float speed,float vEv,float vSport,bool rising) const {
    if(!isfinite(speed) || !isfinite(vEv) || !isfinite(vSport) || speed<0 || vEv>=vSport)return false;
    switch(kind){
      case NORMAL_EV:return speed<=vEv && !rising;
      case NORMAL_SPORT:return speed>vSport;
      case LAUNCH_SPORT:return speed>=vSport;
      default:return false;
    }
  }
  static const char* name(Kind k){
    switch(k){
      case NORMAL_EV:return "NORMAL_EV";case NORMAL_SPORT:return "NORMAL_SPORT";
      case LAUNCH_SPORT:return "LAUNCH_SPORT";case EARLY_SPORT:return "EARLY_SPORT";
      case STOP_EV:return "STOP_EV";case LAUNCH_EV:return "LAUNCH_EV";
      case JAM_EV:return "JAM_EV";case COLD_SPORT:return "COLD_SPORT";
      case GLIDE_EV:return "GLIDE_EV";case WARMUP_EV:return "WARMUP_EV";
      case WARMUP_SPORT:return "WARMUP_SPORT";case ECO_COMFORT:return "ECO_COMFORT";default:return "HOLD";
    }
  }
};
