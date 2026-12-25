#pragma once
// 2.9.4: qualify the observed 0x3AD B5 stream before publishing usable SOC.
// B5 is in half-percent units. No smoothing, interpolation or invented SOC.
#include <stdint.h>

struct BmwSocStability {
  static constexpr uint32_t FRESH_MS=5000U; // same freshness limit as acquisition
  static constexpr uint32_t STABLE_MS=4000U;
  static constexpr uint8_t MIN_SAMPLES=3;
  static constexpr uint8_t MAX_NORMAL_STEP=2; // 1 percentage point
  bool valid=false, pending=false, seenRaw=false, seenUsableRaw=false;
  uint8_t raw=255, accepted=255, candidateMin=255, candidateMax=255, samples=0;
  uint32_t lastRawMs=0,lastUsableRawMs=0,acceptedMs=0,candidateSince=0;
  uint32_t qualified=0, rejectedWindows=0, rejectedZeroWindows=0, invalidRaw=0, gaps=0;

  static uint8_t delta(uint8_t a,uint8_t b){return a>b?a-b:b-a;}
  // Do not qualify a window spanning a LOW_SOC boundary or zero/nonzero.
  static uint8_t band(uint8_t v){return v==0?0:v<=10?1:v<16?2:3;}
  void discardCandidate(){
    if(pending){++rejectedWindows;if(candidateMin==0)++rejectedZeroWindows;}
    pending=false;samples=0;
  }
  void invalidate(){discardCandidate();valid=false;}
  void expire(uint32_t now){
    if(seenRaw && (uint32_t)(now-lastRawMs)>FRESH_MS){
      if(valid || pending)++gaps;
      invalidate();
    }
  }
  void startCandidate(uint8_t v,uint32_t now){
    discardCandidate();valid=false;pending=true;
    candidateMin=candidateMax=v;samples=1;candidateSince=now;
  }
  bool accept(uint8_t v,uint32_t now){
    accepted=v;acceptedMs=now;valid=true;pending=false;samples=0;
    return true;
  }
  // Call ONLY for a newly received CAN frame, not once per main-loop tick.
  // During qualification the old accepted value is retained for display only;
  // the acquisition validity flag is false, so no AUTO command may use it.
  bool observe(uint8_t v,uint32_t now){
    expire(now);seenRaw=true;lastRawMs=now;raw=v;
    if(v>200){++invalidRaw;invalidate();return false;}
    seenUsableRaw=true;lastUsableRawMs=now;
    if(valid && delta(v,accepted)<=MAX_NORMAL_STEP &&
       ((v==0)==(accepted==0)))return accept(v,now);
    if(!pending){startCandidate(v,now);return false;}
    const uint8_t lo=v<candidateMin?v:candidateMin;
    const uint8_t hi=v>candidateMax?v:candidateMax;
    if(band(lo)!=band(hi) || delta(lo,hi)>MAX_NORMAL_STEP){
      startCandidate(v,now);return false;
    }
    candidateMin=lo;candidateMax=hi;
    if(samples<255)++samples;
    if(samples>=MIN_SAMPLES && (uint32_t)(now-candidateSince)>=STABLE_MS){
      ++qualified;return accept(v,now);
    }
    return false;
  }
};
