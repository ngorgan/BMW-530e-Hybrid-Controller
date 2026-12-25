#pragma once
// 2.7.14 - Litrii estimati zilnic din 0x2C4, separati de distanta ciclului.
// Ziua incepe la primul 0x2C4 valid, respectiv la prima observatie dupa
// resetarea zilnica efectuata deja de controler. Consumul afisat include
// si kilometrii EV folosind D_cycle (0x2BB + corectie odometru 0x330).
// distanceUnits ramane separat, doar ca diagnostic pentru pierderile 0x2BB.
// 0x2C4 in microlitri: validat practic pe parcursul urban din 23.11.2026.
#include <stdint.h>
#include <math.h>
#include <limits.h>

struct BmwDailyFuelMeter {
  bool active=false;
  int32_t dayKey=INT32_MIN;
  uint32_t fuelUl=0;            // >=4,000 litri pana la saturare, suficient/zi
  uint32_t distanceUnits=0;     // 0x2BB: 100000 unitati = 1 km
  uint32_t saturations=0;

  void reset(int32_t newKey) {
    active=false; dayKey=newKey;
    fuelUl=0;distanceUnits=0;saturations=0;
  }
  void beginAfterFirstFuelFrame(int32_t key){
    if (!active){active=true;dayKey=key;}
  }
  void addFuel(uint32_t deltaUl){
    if(!active || deltaUl==0)return;
    if(deltaUl>UINT32_MAX-fuelUl){fuelUl=UINT32_MAX;++saturations;}
    else fuelUl+=deltaUl;
  }
  void addDistance(uint16_t deltaRaw){
    if(!active || deltaRaw==0)return;
    if(deltaRaw>UINT32_MAX-distanceUnits){distanceUnits=UINT32_MAX;++saturations;}
    else distanceUnits+=deltaRaw;
  }
  float liters() const {return (float)((double)fuelUl/1000000.0);}
  float km() const {return (float)((double)distanceUnits/100000.0);}
  // D_cycle includes recovered odometer distance, which raw 0x2BB cannot.
  // The numerator and denominator still need to belong to the same day.
  float lPer100km(float dCycleKm) const {
    return active && isfinite(dCycleKm) && dCycleKm>0.0f
        ? (float)(((double)fuelUl / 1000000.0) * 100.0 / (double)dCycleKm)
        : NAN;
  }
};
