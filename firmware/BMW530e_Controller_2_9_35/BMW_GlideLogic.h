#pragma once
// Shadow 2.9.34 - passive, allocation-free 1 Hz economy/speed windows.
// Intentionally independent of Arduino APIs so the same code runs in host tests.
#include <stdint.h>
#include <math.h>

static constexpr float BMW_GLIDE_MIN_MOVING_KMH = 20.0f;
// ONLY continuation of a previously verified valley trial may use this
// lower bound, for one brief bend. Entry and ordinary EV retain 20 km/h.
static constexpr float BMW_GLIDE_CONTINUE_MIN_KMH = 15.0f;
static constexpr uint32_t BMW_GLIDE_SLOW_MAX_MS = 8000UL;

struct BmwGlideWindow {
  float distanceKm=0.0f;
  float fuelL100=NAN;
  float evKwh100=NAN; // gross discharge, retained for the ordinary EV economy rule
  float regenKwh100=NAN;
  float netKwh100=NAN; // signed net battery draw; negative means net recovery
  bool allComfortEv=false;
  float speedFirst=0.0f, speedLast=0.0f, speedMin=0.0f;
  float reboundFromMinimum=0.0f;
  bool allIceOff=false;
  // True only if every sample had fresh, stable actual SPORT feedback
  // and ICE physically running; not conditional on past AUTO TX ownership.
  bool allSportIce=false;
};

struct BmwGlideSample {
  uint32_t ms=0;
  float speedKmh=0.0f;
  float hvKw=0.0f;
  uint64_t fuelUl=0;
  uint32_t fuelGaps=0;
  bool iceOn=false;
  bool sportModeConfirmed=false;
  bool comfortModeConfirmed=false;
};

struct BmwGlideHistory {
  static constexpr uint8_t CAPACITY=32;
  BmwGlideSample samples[CAPACITY]={};
  uint8_t head=0,count=0;
  uint32_t sportIceSinceMs=0;
  bool sportIceContinuous=false;
  uint32_t comfortEvSinceMs=0;
  bool comfortEvContinuous=false;
  // Separate continuity: a sub-second dip below 20 still invalidates
  // the STRICT entry/verification window, even if not yet sampled.
  bool valleyComfortContinuous=false;
  uint32_t valleyComfortSinceMs=0;
  bool slowComfort=false;
  uint32_t slowComfortSinceMs=0;
  void observeSlowComfort(uint32_t ms,float speed,bool iceOn,bool comfortConfirmed){
    const bool slow=!iceOn && comfortConfirmed &&
                    speed>=BMW_GLIDE_CONTINUE_MIN_KMH && speed<BMW_GLIDE_MIN_MOVING_KMH;
    if(slow && !slowComfort)slowComfortSinceMs=ms;
    slowComfort=slow;
    if(!slow)slowComfortSinceMs=0;
  }
  bool slowComfortAllowed(uint32_t now) const {
    return slowComfort && valleyComfortContinuous &&
           (uint32_t)(now-slowComfortSinceMs)<BMW_GLIDE_SLOW_MAX_MS;
  }
  void reset(){
    head=0;count=0;
    sportIceSinceMs=0;sportIceContinuous=false;
    comfortEvSinceMs=0;comfortEvContinuous=false;
    valleyComfortSinceMs=0;valleyComfortContinuous=false;
    slowComfortSinceMs=0;slowComfort=false;
  }
  // Strict 15 s confirmation of continuous valid SPORT + ICE observations.
  // The economy window tolerates a 1 Hz sampling phase difference, so its
  // coverage alone must NOT be treated as an exact 15-second duration.
  bool sportIceObservedFor(uint32_t now,uint32_t durationMs) const {
    if(!sportIceContinuous || count==0)return false;
    const BmwGlideSample& last=samples[(head+CAPACITY-1)%CAPACITY];
    return (uint32_t)(now-last.ms)<=1700UL &&
           (uint32_t)(now-sportIceSinceMs)>=durationMs;
  }
  void push(uint32_t ms,float speed,float hvKw,uint64_t fuelUl,
            uint32_t fuelGaps,bool iceOn,bool sportModeConfirmed=false,
            bool comfortModeConfirmed=false){
    if(!isfinite(speed)||!isfinite(hvKw)||speed<0.0f){reset();return;}
    if(count){
      const BmwGlideSample& prev=samples[(head+CAPACITY-1)%CAPACITY];
      const uint32_t gap=(uint32_t)(ms-prev.ms);
      if(gap<950UL){
        // A brief loss of qualified SPORT may not bridge the 15 s gate.
        if(!iceOn || !sportModeConfirmed || speed<BMW_GLIDE_MIN_MOVING_KMH)
          sportIceContinuous=false;
        if(iceOn || !comfortModeConfirmed || speed<BMW_GLIDE_MIN_MOVING_KMH)
          comfortEvContinuous=false;
        if(iceOn || !comfortModeConfirmed || speed<BMW_GLIDE_CONTINUE_MIN_KMH)
          valleyComfortContinuous=false;
        observeSlowComfort(ms,speed,iceOn,comfortModeConfirmed);
        return;
      }
      // Never join disjoint CAN observations or infer economy during a gap.
      if(gap>2100UL || fuelUl<prev.fuelUl || fuelGaps!=prev.fuelGaps)reset();
    }
    observeSlowComfort(ms,speed,iceOn,comfortModeConfirmed);
    const bool sportIceValid=iceOn && sportModeConfirmed &&
                             speed>=BMW_GLIDE_MIN_MOVING_KMH;
    if(sportIceValid){
      if(!sportIceContinuous)sportIceSinceMs=ms;
      sportIceContinuous=true;
    }else{
      sportIceContinuous=false;
    }
    if(!iceOn && comfortModeConfirmed && speed>=BMW_GLIDE_MIN_MOVING_KMH) {
      if(!comfortEvContinuous)comfortEvSinceMs=ms;
      comfortEvContinuous=true;
    }else{
      comfortEvContinuous=false;
    }
    if(!iceOn && comfortModeConfirmed && speed>=BMW_GLIDE_CONTINUE_MIN_KMH) {
      if(!valleyComfortContinuous)valleyComfortSinceMs=ms;
      valleyComfortContinuous=true;
    }else{
      valleyComfortContinuous=false;
    }
    samples[head]={ms,speed,hvKw,fuelUl,fuelGaps,iceOn,sportModeConfirmed,comfortModeConfirmed};
    head=(head+1)%CAPACITY;
    if(count<CAPACITY)++count;
  }
  bool window(uint32_t now,uint32_t windowMs,BmwGlideWindow& out,
              float minMovingKmh=BMW_GLIDE_MIN_MOVING_KMH) const {
    out=BmwGlideWindow();
    if(count<3)return false;
    const uint8_t oldest=(head+CAPACITY-count)%CAPACITY;
    int first=-1,last=-1;
    for(int i=0;i<count;++i){
      const BmwGlideSample& s=samples[(oldest+i)%CAPACITY];
      if((uint32_t)(now-s.ms)>windowMs)continue;
      if(first<0)first=i;
      last=i;
    }
    if(first<0 || last-first<3)return false;
    const BmwGlideSample &start=samples[(oldest+first)%CAPACITY];
    const BmwGlideSample &finish=samples[(oldest+last)%CAPACITY];
    if((uint32_t)(now-finish.ms)>1700UL ||
       (uint32_t)(finish.ms-start.ms)+1700UL<windowMs ||
       finish.fuelUl<start.fuelUl ||
       finish.fuelGaps!=start.fuelGaps)return false;
    out.speedFirst=start.speedKmh;
    out.speedLast=finish.speedKmh;
    out.speedMin=start.speedKmh;
    out.allIceOff=true;
    out.allSportIce=true;
    // A sub-second unqualified mode/ICE observation also invalidates net
    // credit until a complete new confirmed-COMFORT EV window exists.
    const bool continuation=minMovingKmh<BMW_GLIDE_MIN_MOVING_KMH;
    const bool continuous=continuation?valleyComfortContinuous:comfortEvContinuous;
    const uint32_t since=continuation?valleyComfortSinceMs:comfortEvSinceMs;
    out.allComfortEv=continuous &&
                    (uint32_t)(finish.ms-since)>=(uint32_t)(finish.ms-start.ms);
    double distance=0.0,drawKwh=0.0,regenKwh=0.0;
    float minSpeedSoFar=start.speedKmh;
    float largestRebound=0.0f;
    for(int i=first;i<=last;++i){
      const BmwGlideSample &curr=samples[(oldest+i)%CAPACITY];
      if(curr.speedKmh<minMovingKmh)return false;
      if(curr.iceOn)out.allIceOff=false;
      if(!curr.iceOn || !curr.sportModeConfirmed)out.allSportIce=false;
      if(curr.iceOn || !curr.comfortModeConfirmed)out.allComfortEv=false;
      if(curr.speedKmh<minSpeedSoFar)minSpeedSoFar=curr.speedKmh;
      if(curr.speedKmh-minSpeedSoFar>largestRebound)
        largestRebound=curr.speedKmh-minSpeedSoFar;
      if(i==first)continue;
      const BmwGlideSample &prev=samples[(oldest+i-1)%CAPACITY];
      const uint32_t dt=(uint32_t)(curr.ms-prev.ms);
      if(dt==0 || dt>2100UL || curr.fuelGaps!=prev.fuelGaps)return false;
      const double hours=(double)dt/3600000.0;
      distance += (prev.speedKmh+curr.speedKmh)*0.5*hours;
      drawKwh += (fmaxf(0.0f,prev.hvKw)+fmaxf(0.0f,curr.hvKw))*0.5*hours;
      regenKwh += (fmaxf(0.0f,-prev.hvKw)+fmaxf(0.0f,-curr.hvKw))*0.5*hours;
    }
    if(distance<0.02)return false;
    out.speedMin=minSpeedSoFar;
    out.reboundFromMinimum=largestRebound;
    out.distanceKm=(float)distance;
    out.fuelL100=(float)(((double)(finish.fuelUl-start.fuelUl)/1000000.0)
                            *100.0/distance);
    out.evKwh100=(float)(drawKwh*100.0/distance);
    out.regenKwh100=(float)(regenKwh*100.0/distance);
    out.netKwh100=(float)((drawKwh-regenKwh)*100.0/distance);
    return isfinite(out.fuelL100)&&isfinite(out.evKwh100)&&
           isfinite(out.regenKwh100)&&isfinite(out.netKwh100);
  }
  // Net credit is confined to the downhill trial and its proven continuation.
  // Never offset ICE-generated charge, mixed propulsion, or substantial draw
  // with an earlier descent. Gross 15 kWh/100 km is an explicit conservative
  // ceiling for the NET alternative, not a change to the original 3/5 thresholds.
  static constexpr float NET_GROSS_MAX_KWH100 = 15.0f;
  static bool evEconomical(const BmwGlideWindow& w,float limit,bool allowNet) {
    if(!w.allIceOff || !isfinite(w.evKwh100))return false;
    if(w.evKwh100<=limit)return true; // original gross path
    return allowNet && w.allComfortEv && isfinite(w.netKwh100) &&
           w.evKwh100<=NET_GROSS_MAX_KWH100 && w.netKwh100<=limit;
  }
  static bool speedCompatibleWithDescent(const BmwGlideWindow& w) {
    // A red-light approach has a sustained net loss of speed with no recovery.
    // At constant speed it passes. A true serpentine can dip to 20 km/h and
    // recover: allow up to 15 km/h net loss if the rebound is at least 10 km/h.
    if(w.speedLast<25.0f)return false;
    if(w.speedLast>=w.speedFirst-6.0f)return true;
    return w.reboundFromMinimum>=10.0f &&
           w.speedLast>=w.speedFirst-15.0f;
  }
};
