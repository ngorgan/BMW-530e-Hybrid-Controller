#pragma once
// Shadow 2.7.26: energy-wallet *upper-bound* EV-distance planner.
// Pure C++; no Arduino, networking, CAN TX, LIN, NVS or heap allocation.
// The 7 kWh model applies ONLY to displayed SOC 100..10% and is an
// empirical estimate (not an HV capacity or SOH measurement).
// No future regeneration, ICE charging, stopped HVAC or route knowledge is
// invented. The model deliberately does NOT override EV START/JAM/VALE.
#include <stdint.h>
#include <math.h>

struct BmwEnergyWallet {
  static constexpr float REFERENCE_KM = 100.0f;
  static constexpr float LOWER_SOC = 10.0f;
  static constexpr float USABLE_KWH = 7.0f;
  static constexpr float BUCKET_KM = 0.20f;
  static constexpr uint8_t BUCKETS = 32; // last ~6.4 km of observed EV travel
  static constexpr float MIN_CALIBRATION_KM = 1.5f;
  static constexpr float SPORT_FLOOR_KMH = 15.0f; // existing EV START minimum
  static constexpr uint32_t WINDOW_MS = 180000UL;
  static constexpr uint16_t SPEED_BINS = 121;

  uint32_t lastObserveMs = 0;
  float bucketKm[BUCKETS] = {};
  float bucketKwh[BUCKETS] = {};
  uint8_t nextBucket = 0, bucketCount = 0;
  float partialKm = 0.0f, partialKwh = 0.0f;

  struct Plan {
    bool valid = false;
    bool undersuppliedAtFloor = false;
    float availableKwh = NAN;
    float evKwhPerKm = NAN;
    float observedEvKm = 0.0f;
    float remainingKm = 0.0f;
    float evKmUpperBound = NAN;
    float requestedDistanceFraction = NAN;
    float trafficDistanceAtFloor = NAN;
    float trafficQuantileKmh = NAN;
    float ordinarySportCapKmh = NAN;
  };

  void reset() { *this = BmwEnergyWallet(); }
  // After CAN sleep, reset the time integrator, but retain EV calibration
  // until the next service day. Never integrate a parked/sleep gap.
  void resetTime() {lastObserveMs=0;}
  float observedKm() const {
    float km=partialKm;
    for(uint8_t i=0;i<bucketCount;++i)km+=bucketKm[i];
    return km;
  }
  float observedKwh() const {
    float e=partialKwh;
    for(uint8_t i=0;i<bucketCount;++i)e+=bucketKwh[i];
    return e;
  }
  float observedKwhPerKm() const {
    const float km=observedKm();
    if(km<MIN_CALIBRATION_KM)return NAN;
    const float c=observedKwh()/km;
    // Quality filter only: regenerative downhill segments are not a stable
    // baseline for extrapolating electric range; do not invent a rate.
    return isfinite(c) && c>=0.10f && c<=1.50f ? c : NAN;
  }
  static float availableKwh(float displayedSoc) {
    if(!isfinite(displayedSoc) || displayedSoc<0.0f || displayedSoc>100.0f)return NAN;
    return USABLE_KWH * fmaxf(0.0f, displayedSoc-LOWER_SOC) /
           (100.0f-LOWER_SOC);
  }
  void observe(uint32_t now, bool awake, bool speedValid, float speedKmh,
               bool rpmValid, float rpm, bool hvValid, float hvKw) {
    if(!awake){lastObserveMs=0;return;}
    if(lastObserveMs==0){lastObserveMs=now;return;}
    const uint32_t dt=(uint32_t)(now-lastObserveMs);
    if(dt<850UL)return; // no repeated integration in a fast main loop
    lastObserveMs=now;
    if(dt>1800UL || !speedValid || !rpmValid || !hvValid ||
       !isfinite(speedKmh) || !isfinite(rpm) || !isfinite(hvKw) ||
       speedKmh<=0.5f || speedKmh>200.0f || rpm>=100.0f ||
       fabsf(hvKw)>120.0f) return;
    const float hours=(float)dt/3600000.0f;
    partialKm+=speedKmh*hours;
    partialKwh+=hvKw*hours; // signed, net energy incl. EV regeneration
    if(partialKm>=BUCKET_KM){
      bucketKm[nextBucket]=partialKm;
      bucketKwh[nextBucket]=partialKwh;
      nextBucket=(uint8_t)((nextBucket+1U)%BUCKETS);
      if(bucketCount<BUCKETS)++bucketCount;
      partialKm=0.0f;partialKwh=0.0f;
    }
  }

  // The original speed ring is sampled at 1 Hz. A moving sample v km/h
  // represents v/3600 km, so the histogram uses speed (distance) as weight,
  // not seconds/time. Stationary samples contribute zero distance.
  template <uint16_t N>
  Plan estimate(uint32_t now, float soc, float cycleKm,
                const float (&speeds)[N], const uint32_t (&times)[N],
                const bool (&valid)[N], uint16_t head, uint16_t count,
                float referenceKm=REFERENCE_KM) const {
    Plan out;
    out.observedEvKm=observedKm();
    out.availableKwh=availableKwh(soc);
    out.evKwhPerKm=observedKwhPerKm();
    if(!isfinite(cycleKm) || cycleKm<0 || !isfinite(referenceKm) || referenceKm<=0 || cycleKm>=referenceKm ||
       !isfinite(out.availableKwh) || !isfinite(out.evKwhPerKm))return out;
    out.remainingKm=referenceKm-cycleKm;
    out.evKmUpperBound=out.availableKwh/out.evKwhPerKm;
    out.requestedDistanceFraction=fminf(1.0f,fmaxf(0.0f,
        out.evKmUpperBound/out.remainingKm));

    float hist[SPEED_BINS]={};
    float total=0.0f, belowFloor=0.0f;
    uint16_t moving=0;
    uint32_t oldestAge=0;
    if(count>N)count=N;
    const uint16_t start=(uint16_t)((head+N-count)%N);
    for(uint16_t i=0;i<count;++i){
      const uint16_t idx=(uint16_t)((start+i)%N);
      if(!valid[idx])continue;
      const uint32_t age=(uint32_t)(now-times[idx]);
      if(age>WINDOW_MS)continue;
      const float v=speeds[idx];
      if(!isfinite(v) || v<=0.5f || v>200.0f)continue;
      if(age>oldestAge)oldestAge=age;
      uint16_t bin=(uint16_t)fminf(120.0f,floorf(v+0.5f));
      hist[bin]+=v; // km/h times the same sample interval
      total+=v;
      if(v<=SPORT_FLOOR_KMH)belowFloor+=v;
      ++moving;
    }
    // Do not extrapolate a speed distribution from the first few metres
    // after a parking/charging boundary or from an isolated start.
    if(moving<20 || oldestAge<60000UL || total/3600.0f<0.12f)return out;
    out.trafficDistanceAtFloor=belowFloor/total;
    const float wanted=total*out.requestedDistanceFraction;
    float accum=0.0f;
    uint16_t chosen=120;
    for(uint16_t bin=0;bin<SPEED_BINS;++bin){
      accum+=hist[bin];
      if(accum>=wanted){chosen=bin;break;}
    }
    out.trafficQuantileKmh=(float)chosen;
    out.ordinarySportCapKmh=fmaxf(SPORT_FLOOR_KMH,out.trafficQuantileKmh);
    out.undersuppliedAtFloor=
      out.trafficDistanceAtFloor>out.requestedDistanceFraction;
    out.valid=true;
    return out;
  }
};
