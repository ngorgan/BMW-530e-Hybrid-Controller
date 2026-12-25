#pragma once
// Shadow 2.7.29: observational ONLY. No LIN requests, thresholds or automatic
// control are changed here. All CAN decoders are candidates pending on-car
// validation of absolute units; freshness is handled by the caller.
#include <stdint.h>
#include <math.h>

static inline float bmwPedalCandidatePct(uint8_t b2, uint8_t b3) {
  const uint16_t raw12 = (uint16_t)b2 | ((uint16_t)(b3 & 0x0FU) << 8);
  return (float)raw12 / 40.0f;
}

static inline float bmwEngineTorqueCandidateNm(uint8_t b2, uint8_t b3) {
  const uint16_t raw12 = (uint16_t)b2 | ((uint16_t)(b3 & 0x0FU) << 8);
  return (float)raw12 * 0.5f - 1023.5f;
}

struct BmwShadowSample {
  uint32_t ms=0;
  float speedKmh=0.0f;
  float hvKw=0.0f;
  float pedalPct=NAN;
  float torque1Nm=NAN;
  float torque2Nm=NAN;
  bool iceOn=false;
  bool requestEv=false;
  bool requestSport=false;
};

struct BmwShadowWindow {
  bool valid=false;
  bool allIceOff=false;
  bool allSportIce=false;
  float distanceKm=NAN;
  float hvDrawKwh=NAN;
  float hvRegenKwh=NAN;
  float hvNetKwh=NAN;
  float grossKwh100=NAN;
  float regenKwh100=NAN;
  float netKwh100=NAN;
  float pedalMeanPct=NAN;
  float pedalMaxPct=NAN;
  float torque1MeanNm=NAN;
  float torque2MeanNm=NAN;
  uint8_t pedalN=0,torqueN=0;
};

struct BmwShadowMonitor {
  static constexpr uint8_t CAPACITY=32; // covers 7/15/20 s windows at 1 Hz
  BmwShadowSample samples[CAPACITY]={};
  uint8_t head=0,count=0;
  uint32_t lastMs=0;

  void reset() { head=count=0;lastMs=0; }

  void observe(uint32_t now, float speedKmh, float hvKw,
               bool iceOn, bool requestEv, bool requestSport,
               float pedalPct, float torque1Nm, float torque2Nm) {
    if (!isfinite(speedKmh) || !isfinite(hvKw) || speedKmh<0.0f || speedKmh>350.0f) {
      reset(); return;
    }
    if(count) {
      const uint32_t gap=(uint32_t)(now-lastMs);
      if(gap<950UL)return;
      if(gap>2100UL)reset(); // no estimates across CAN/loop outages
    }
    BmwShadowSample &s=samples[head];
    s={now,speedKmh,hvKw,pedalPct,torque1Nm,torque2Nm,
       iceOn,requestEv,requestSport};
    head=(uint8_t)((head+1)%CAPACITY);
    if(count<CAPACITY)++count;
    lastMs=now;
  }

  bool window(uint32_t now,uint32_t durationMs,BmwShadowWindow& w) const {
    w=BmwShadowWindow();
    if(count<3)return false;
    const uint8_t oldest=(uint8_t)((head+CAPACITY-count)%CAPACITY);
    int first=-1,last=-1;
    for(int i=0;i<count;++i){
      const BmwShadowSample& s=samples[(oldest+i)%CAPACITY];
      if((uint32_t)(now-s.ms)>durationMs)continue;
      if(first<0)first=i;
      last=i;
    }
    if(first<0 || last-first<3)return false;
    const BmwShadowSample& begin=samples[(oldest+first)%CAPACITY];
    const BmwShadowSample& finish=samples[(oldest+last)%CAPACITY];
    if((uint32_t)(now-finish.ms)>1700UL ||
       (uint32_t)(finish.ms-begin.ms)+1700UL<durationMs)return false;
    double distKm=0.0,drawKwh=0.0,regenKwh=0.0;
    double pedalSum=0.0,torque1Sum=0.0,torque2Sum=0.0;
    float pedalMax=0.0f;
    w.allIceOff=true;
    w.allSportIce=true;
    for(int i=first;i<=last;++i){
      const BmwShadowSample& s=samples[(oldest+i)%CAPACITY];
      // Same minimum speed as the existing EV economy test. Creep and
      // standstill must not be reported as meaningful kWh/100km.
      if(s.speedKmh<20.0f)return false;
      if(s.iceOn || !s.requestEv)w.allIceOff=false;
      if(!s.iceOn || !s.requestSport)w.allSportIce=false;
      if(isfinite(s.pedalPct)){
        pedalSum+=s.pedalPct;
        if(w.pedalN==0 || s.pedalPct>pedalMax)pedalMax=s.pedalPct;
        ++w.pedalN;
      }
      if(isfinite(s.torque1Nm) && isfinite(s.torque2Nm)){
        torque1Sum+=s.torque1Nm;
        torque2Sum+=s.torque2Nm;
        ++w.torqueN;
      }
      if(i==first)continue;
      const BmwShadowSample& prev=samples[(oldest+i-1)%CAPACITY];
      const uint32_t dt=(uint32_t)(s.ms-prev.ms);
      if(dt==0 || dt>2100UL)return false;
      const double hours=(double)dt/3600000.0;
      distKm+=((double)prev.speedKmh+s.speedKmh)*0.5*hours;
      drawKwh+=(fmaxf(0.0f,prev.hvKw)+fmaxf(0.0f,s.hvKw))*0.5*hours;
      regenKwh+=(fmaxf(0.0f,-prev.hvKw)+fmaxf(0.0f,-s.hvKw))*0.5*hours;
    }
    if(distKm<0.02)return false;
    w.distanceKm=(float)distKm;
    w.hvDrawKwh=(float)drawKwh;
    w.hvRegenKwh=(float)regenKwh;
    w.hvNetKwh=(float)(drawKwh-regenKwh);
    w.grossKwh100=(float)(100.0*drawKwh/distKm);
    w.regenKwh100=(float)(100.0*regenKwh/distKm);
    w.netKwh100=(float)(100.0*(drawKwh-regenKwh)/distKm);
    if(w.pedalN){w.pedalMeanPct=(float)(pedalSum/w.pedalN);w.pedalMaxPct=pedalMax;}
    if(w.torqueN){w.torque1MeanNm=(float)(torque1Sum/w.torqueN);
                  w.torque2MeanNm=(float)(torque2Sum/w.torqueN);}
    w.valid=true;
    return true;
  }
};
