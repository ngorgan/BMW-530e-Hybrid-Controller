#pragma once
// Passive experimental K-CAN4 measurements; no diagnostic requests / CAN TX.
// 2.9.11 uses fresh plausible ambient/coolant candidates in WARMUP.
// Fuel counter 0x2C4 was validated
// practically on 23.11.2026 and is consumed by the downhill decision engine.
// Raw bytes are always retained. Values expire after 10 seconds without frames.
#include <stdint.h>
#include <stdio.h>
#include <math.h>

struct BmwObsTemp {
  int raw = -1;
  float c = NAN;
  uint32_t lastMs = 0;
  uint32_t frames = 0;
  bool fresh(uint32_t now) const {return lastMs && (uint32_t)(now-lastMs)<=10000UL;}
};

struct BmwFuelSegment {uint32_t atMs=0;uint32_t deltaUl=0;};

struct BmwCanObservers {
  BmwObsTemp ambient,coolant,oil;
  bool fuelSeen=false;
  uint16_t fuelRaw=0;        // B0|B1<<8 in frame 0x2C4
  uint32_t fuelLastMs=0;
  uint64_t fuelTotalUl=0;   // accumulated since boot; first raw is only a baseline
  uint32_t fuelAnomalies=0,fuelGaps=0,fuelFrames=0;
  static constexpr unsigned FUEL_BUF=128;
  BmwFuelSegment fuelParts[FUEL_BUF] = {};
  unsigned fuelHead=0, fuelCount=0;

  static void setTemp(BmwObsTemp &x,uint8_t b,float c,uint32_t ms){
    x.raw=b;x.c=c;x.lastMs=ms?ms:1U;++x.frames;
  }
  void onFrame(uint32_t id,const uint8_t* d,uint8_t len,uint32_t now){
    if(id==0x2CA && len>=1){
      // G30 candidate: 0x5D -> 6.5 C (confirmed BMW display at 17:51).
      setTemp(ambient,d[0],d[0]*0.5f-40.0f,now);
    }else if(id==0x3F9 && len>=6){
      // Candidate F/G-series formula: B4/B5 minus 48 C.
      setTemp(coolant,d[4],(float)d[4]-48.0f,now);
      setTemp(oil,d[5],(float)d[5]-48.0f,now);
    }else if(id==0x2C4 && len>=2){
      ++fuelFrames;
      uint16_t raw=(uint16_t)d[0] | ((uint16_t)d[1]<<8);
      uint32_t stamp=now?now:1U;
      if(!fuelSeen){fuelSeen=true;fuelRaw=raw;fuelLastMs=stamp;return;}
      uint32_t dt=(uint32_t)(stamp-fuelLastMs);
      uint32_t delta=(uint16_t)(raw-fuelRaw); // 16-bit wrap
      fuelRaw=raw;fuelLastMs=stamp;
      // Missing CAN interval: do not attribute unknown fuel to this window.
      if(dt==0 || dt>3000U){++fuelGaps;resetWindow();return;}
      // Drop impossible jumps / counter resets. Observed real frames have an
      // occasional 6119-uL batch update; allow it, flag for later validation.
      if(delta>10000U){++fuelAnomalies;resetWindow();return;}
      if(delta>2000U && dt<500U)++fuelAnomalies; // plausible batching but suspicious
      fuelTotalUl += delta;
      fuelParts[fuelHead]={stamp,delta};
      fuelHead=(fuelHead+1U)%FUEL_BUF;
      if(fuelCount<FUEL_BUF)++fuelCount;
      pruneWindow(stamp);
    }
  }
  void resetWindow(){fuelHead=0;fuelCount=0;}
  void pruneWindow(uint32_t now){
    while(fuelCount){
      unsigned oldest=(fuelHead+FUEL_BUF-fuelCount)%FUEL_BUF;
      if((uint32_t)(now-fuelParts[oldest].atMs)<=10000UL)break;
      --fuelCount;
    }
  }
  bool fuelFresh(uint32_t now) const {return fuelSeen && (uint32_t)(now-fuelLastMs)<=3000UL;}
  // Conservative rolling estimate: only after >2 sec of data, with at
  // least 10 segments. No l/100km at standstill or in very short windows.
  float fuelLph10s(uint32_t now) const {
    if(!fuelFresh(now) || fuelCount<10)return NAN;
    uint64_t sum=0;
    uint32_t firstMs=0,lastMs=0;
    unsigned n=0;
    for(unsigned i=0;i<fuelCount;++i){
      const unsigned idx=(fuelHead+FUEL_BUF-fuelCount+i)%FUEL_BUF;
      const auto &x=fuelParts[idx];
      if((uint32_t)(now-x.atMs)>10000UL)continue;
      if(n==0)firstMs=x.atMs;
      lastMs=x.atMs;sum+=x.deltaUl;++n;
    }
    const uint32_t duration=lastMs-firstMs;
    if(n<10 || duration<2000UL)return NAN;
    return (float)((double)sum*3.6/(double)duration); // uL/ms -> L/h
  }
};
static BmwCanObservers bmwObs;


#ifdef ARDUINO
// API-only presentation helpers. Never used by the decision engine.
static String bmwObsJsonTemp(const BmwObsTemp& x,uint32_t now){
  if(!x.fresh(now))return "null";
  return String(x.c,2);
}
static String bmwObsJsonRaw(const BmwObsTemp& x,uint32_t now){
  return x.fresh(now)?String(x.raw):String("null");
}
static String bmwObsJsonFuelRaw(uint32_t now){
  return bmwObs.fuelFresh(now)?String(bmwObs.fuelRaw):String("null");
}
static String bmwObsJsonFuelRate(uint32_t now){
  const float rate=bmwObs.fuelLph10s(now);
  return isfinite(rate)?String(rate,3):String("null");
}

#endif // ARDUINO
