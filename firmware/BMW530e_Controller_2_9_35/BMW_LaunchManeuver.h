#pragma once
// Shadow 2.7.34 - EV START + ordinary SPORT confirmation.
// Detect easing BOTH before and AFTER the active speed threshold. All quantities are raw/passive:
// 0x0D9 pedal percentage candidate and 0x199 longitudinal acceleration RAW.
// Absolute acceleration units have not been independently calibrated, so
// thresholds are in measured raw counts, not invented m/s^2.
// Pure C++: deterministic bench tests, no CAN TX or LIN calls.
#include <stdint.h>
#include <math.h>

struct BmwLaunchManeuver {
  static constexpr uint16_t ACCEL_ZERO_RAW = 0x7F00U;
  static constexpr uint16_t ACCEL_POSITIVE_MARGIN = 55U;
  static constexpr uint32_t SAMPLE_MS = 150U;
  static constexpr uint32_t SENSOR_GAP_MS = 600U;
  static constexpr uint32_t EASING_FRESH_MS = 1200U;

  enum Gate : uint8_t { CLEAR=0, HOLD=1, WAIT=2 };
  struct Sample { uint32_t ms; float pedal; uint16_t accel; };
  Sample samples[16]{};
  uint8_t head=0,count=0;
  uint32_t lastSampleMs=0;
  uint32_t easingMs=0;
  float easingPedalDrop=0.0f;
  float easingPedalPct=0.0f;
  uint32_t holdSinceMs=0,holdLengthMs=0;
  float holdPedal=0.0f;
  Gate gate=CLEAR;
  uint32_t holdCount=0,cancelCount=0,resumeCount=0;

  void resetSamples() {head=count=0;lastSampleMs=easingMs=0;easingPedalDrop=easingPedalPct=0.0f;}
  void clearPending() {gate=CLEAR;holdSinceMs=holdLengthMs=0;holdPedal=0.0f;easingMs=0;}
  void reset() {resetSamples();clearPending();}
  void beginLaunch() {reset();}

  void observe(uint32_t now,float kmh,float thresholdKmh,float pedal,
               uint16_t accelRaw,bool fresh) {
    if (!fresh || !isfinite(kmh) || !isfinite(pedal) || pedal<0.0f ||
        pedal>100.0f || accelRaw<30000U || accelRaw>35000U) {
      resetSamples();
      return;
    }
    if(count && (uint32_t)(now-lastSampleMs)<SAMPLE_MS)return;
    if(count && (uint32_t)(now-lastSampleMs)>SENSOR_GAP_MS)resetSamples();
    samples[head]={now,pedal,accelRaw};
    head=(uint8_t)((head+1U)%16U);
    if(count<16)++count;
    lastSampleMs=now;
    // Evidence from the approach AND the entire confirmation above the
    // threshold. The 2.7.32 before-threshold-only restriction was incorrect.
    if(gate!=CLEAR || kmh<6.0f ||
       kmh<thresholdKmh-8.0f || count<6) return;
    float pNew=0.0f,aNew=0.0f;
    unsigned nNew=0,nOld=0;
    float oldPedalPeak=0.0f,oldAccelPeak=0.0f;
    for(uint8_t i=0;i<count;++i){
      const Sample &s=samples[(uint8_t)((head+16U-count+i)%16U)];
      const uint32_t age=(uint32_t)(now-s.ms);
      if(age<=350U){pNew+=s.pedal;aNew+=(float)s.accel;++nNew;}
      if(age>=550U && age<=1350U){
        if(nOld==0 || s.pedal>oldPedalPeak)oldPedalPeak=s.pedal;
        if(nOld==0 || s.accel>oldAccelPeak)oldAccelPeak=(float)s.accel;
        ++nOld;
      }
    }
    if(nNew<2) return;
    if(nOld<2) {
      // When the pedal is almost released and CAN 0x199 already shows
      // longitudinal deceleration, don't wait for an old peak sample.
      if(pedal<=6.0f && accelRaw<ACCEL_ZERO_RAW-ACCEL_POSITIVE_MARGIN) {
        easingMs=now?now:1U;
        easingPedalDrop=8.0f;
        easingPedalPct=pedal;
      }
      return;
    }
    pNew/=(float)nNew;
    aNew/=(float)nNew;
    const float pedalDrop=oldPedalPeak-pNew;
    const float accelDrop=oldAccelPeak-aNew;
    // Both independent signals must agree. A positive but decreasing
    // acceleration is sufficient; pedal zero is NOT required.
    if((oldPedalPeak>=10.0f && pedalDrop>=5.0f &&
        pNew<=oldPedalPeak*0.85f && accelDrop>=70.0f) ||
       (pNew<=6.0f && aNew<ACCEL_ZERO_RAW-ACCEL_POSITIVE_MARGIN)) {
      easingMs=now?now:1U;
      easingPedalDrop=fmaxf(pedalDrop,8.0f);
      easingPedalPct=pNew;
    }
  }
  bool readyToHold(uint32_t now,float pedal) const {
    return gate==CLEAR && isfinite(pedal) && pedal<=easingPedalPct+2.0f && easingMs!=0 &&
           (uint32_t)(now-easingMs)<=EASING_FRESH_MS;
  }
  void beginHold(uint32_t now,float pedal) {
    gate=HOLD;holdSinceMs=now?now:1U;
    holdPedal=pedal;
    // Stronger release warrants a longer, but bounded, clarification window.
    holdLengthMs=easingPedalDrop>=15.0f?3000U:
                 easingPedalDrop>=8.0f?2000U:1000U;
    ++holdCount;
  }
  bool positiveAndApplied(float pedal,uint16_t raw,bool fresh) const {
    return fresh && isfinite(pedal) && pedal>5.0f &&
           raw>ACCEL_ZERO_RAW+ACCEL_POSITIVE_MARGIN;
  }
  bool renewed(float pedal,uint16_t raw,bool fresh) const {
    return positiveAndApplied(pedal,raw,fresh) &&
           pedal>=holdPedal+3.0f;
  }
  enum Result : uint8_t { PROCEED, SUSPEND, RESUMED, CANCELLED };
  // Called at/above the launch ICE threshold, after the 5 s SOC preconfirmation.
  Result evaluate(uint32_t now,float pedal,uint16_t raw,bool fresh) {
    if(gate==CLEAR){
      if(!fresh || !readyToHold(now,pedal))return PROCEED; // old logic fallback
      beginHold(now,pedal);
    }
    if(!fresh){ // never trap EV START on stale optional sensors
      gate=CLEAR;
      ++resumeCount;
      return RESUMED;
    }
    if(renewed(pedal,raw,true)){
      gate=CLEAR;
      ++resumeCount;
      return RESUMED;
    }
    if((uint32_t)(now-holdSinceMs)<holdLengthMs){
      return SUSPEND;
    }
    if(positiveAndApplied(pedal,raw,true)){
      gate=CLEAR;
      ++resumeCount;
      return RESUMED;
    }
    gate=WAIT; // no forced ICE after 1-3 s if driver keeps coasting
    return SUSPEND;
  }
  void lostThreshold(){
    if(gate!=CLEAR){++cancelCount;clearPending();}
  }
};
