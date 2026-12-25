#pragma once
// Shadow 2.7.33: sample-and-hold for the ORDINARY SPORT/EV speed pair.
// A recalculation alone is never permission to switch propulsion mid-manoeuvre.
// A confirmed stop or a FRESH CAN RPM ON/OFF edge permits refreshing the pair.
// EV START, active launch-threshold pair, JAM, SOC/LIN safety and the verified
// EV-downhill economy exception are evaluated separately by the existing engine.
// Pure C++: no Arduino, I/O, CAN TX, LIN, NVS, timers or heap allocations.
#include <math.h>
#include <stdint.h>

struct BmwThresholdLatch {
  enum Cause : uint8_t { NONE=0, INITIAL=1, STOP=2, ICE_EDGE=3 };
  bool valid=false;
  bool rpmKnown=false;
  bool previousIceOn=false;
  float sportKmh=NAN;
  float evKmh=NAN;
  float plannedKmh=NAN;
  Cause lastCause=NONE;
  uint32_t refreshCount=0;

  void reset() { *this=BmwThresholdLatch(); }

  // Return true ONLY when a fresh threshold pair has just been adopted.
  // The caller supplies the existing coherent return-EV threshold calculation;
  // no new hysteresis, SOC limit or timeouts are introduced in this helper.
  bool observe(float candidateSport, float candidateEv,
               bool speedValid, float speedKmh, bool stoppedConfirmed,
               bool rpmFresh, bool iceOn) {
    if(!isfinite(candidateSport) || !isfinite(candidateEv)) return false;
    plannedKmh=candidateSport;
    if(!speedValid || !isfinite(speedKmh)) { rpmKnown=false; return false; }
    // Never call a transition real if RPM disappeared and later returned.
    if(!rpmFresh) rpmKnown=false;
    bool edge=false;
    if(rpmFresh) {
      if(rpmKnown && previousIceOn!=iceOn) edge=true;
      previousIceOn=iceOn;
      rpmKnown=true;
    }
    Cause cause=NONE;
    if(!valid) cause=INITIAL;
    else if(stoppedConfirmed && speedKmh<=0.5f) cause=STOP;
    else if(edge) cause=ICE_EDGE;
    if(cause==NONE)return false;
    // While fully stopped, follow the latest plan continuously so a charge,
    // weekday target change or SOC correction is ready for the NEXT launch.
    const bool changed=!valid || fabsf(sportKmh-candidateSport)>0.01f ||
                        fabsf(evKmh-candidateEv)>0.01f;
    sportKmh=candidateSport;
    evKmh=candidateEv;
    lastCause=cause;
    if(changed)++refreshCount;
    valid=true;
    return changed;
  }
  bool pending() const {
    return valid && isfinite(plannedKmh) &&
           fabsf(plannedKmh-sportKmh)>0.05f;
  }
  static const char* causeName(Cause c) {
    switch(c){
      case INITIAL:return "INIT";
      case STOP:return "STOP";
      case ICE_EDGE:return "ICE_EDGE";
      default:return "NONE";
    }
  }
};
