#pragma once
// Shadow 2.7.28: passive EV-distance accounting from validated CAN 0x2BB deltas.
// This does not command the car, interfere with LIN, or alter the driving logic.
#include <stdint.h>
#include <math.h>

struct BmwEvDistance {
  // 0x2BB has exactly 100000 units/km. Accumulate integers to avoid rounding.
  uint64_t evUnits = 0;
  uint64_t classifiedUnits = 0;
  uint64_t unknownUnits = 0;
  int32_t dayKey = INT32_MIN;
  bool partial = false;
  // -1 = no previous valid fresh RPM, 0 = ICE off, 1 = ICE on
  int8_t previousIce = -1;

  void reset(int32_t key) {
    dayKey=key; evUnits=classifiedUnits=unknownUnits=0;
    partial=false; previousIce=-1;
  }
  void restore(int32_t key, uint64_t ev, uint64_t classified, uint64_t unknown,
               bool wasPartial) {
    dayKey=key;evUnits=ev;classifiedUnits=classified;unknownUnits=unknown;
    partial=wasPartial;previousIce=-1;
  }
  void observe(uint16_t deltaRaw, bool freshRpm, uint16_t rpmRaw) {
    if(dayKey==INT32_MIN)return;
    const int8_t ice = freshRpm ? (rpmRaw>100 ? 1 : 0) : -1;
    if(deltaRaw>0) {
      // A switching boundary is not wholly EV or ICE; keep its distance unknown.
      if(ice>=0 && ice==previousIce) {
        classifiedUnits+=deltaRaw;
        if(ice==0)evUnits+=deltaRaw;
      } else {
        unknownUnits+=deltaRaw;
      }
    }
    previousIce=ice;
  }
  void gap() {partial=true;previousIce=-1;}
  float km() const {return (float)((double)evUnits/100000.0);}
  float classifiedKm() const {return (float)((double)classifiedUnits/100000.0);}
  float unknownKm() const {return (float)((double)unknownUnits/100000.0);}
  bool incomplete(float dayKm) const {
    // Coarse odometer correction and missed CAN frames are never assigned EV.
    return partial || unknownKm()>0.15f || (isfinite(dayKm) && dayKm > 0.15f &&
      (double)(classifiedUnits+unknownUnits)/100000.0 + 0.15 < dayKm);
  }
};
