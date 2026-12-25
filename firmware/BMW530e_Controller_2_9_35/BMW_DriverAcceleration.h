#pragma once
// Shadow 2.7.34: preconfirm REAL driver demand independent of SOC trajectory.
// Both independent passive candidates must indicate positive acceleration:
// accelerator 0x0D9 and longitudinal acceleration RAW 0x199.
// Raw sensor scale is not physically calibrated; no invented m/s^2 value.
// The same existing 5000 ms confirmation is observed BEFORE the speed threshold.
// Any easing, neutral acceleration or stale CAN breaks this positive run.
// Pure C++: no Arduino, no LIN/CAN TX, no heap allocations.
#include <math.h>
#include <stdint.h>

struct BmwDriverAcceleration {
  static constexpr uint16_t ZERO_RAW=0x7F00U;
  static constexpr uint16_t POSITIVE_MARGIN=55U; // same validated candidate margin as LaunchManeuver
  static constexpr float APPLIED_PEDAL_PCT=10.0f;
  static constexpr uint32_t MAX_SAMPLE_GAP_MS=600U;
  bool active=false;
  uint32_t beganMs=0,lastMs=0;
  uint32_t confirmCount=0,brokenCount=0;

  void reset(){ active=false;beganMs=lastMs=0; }
  void observe(uint32_t now,float pedal,uint16_t accelRaw,bool fresh) {
    const bool positive=fresh && isfinite(pedal) &&
      pedal>=APPLIED_PEDAL_PCT && pedal<=100.0f &&
      accelRaw>=30000U && accelRaw<=35000U &&
      accelRaw>ZERO_RAW+POSITIVE_MARGIN;
    if(!positive) {if(active)++brokenCount; reset();return;}
    if(!active || (uint32_t)(now-lastMs)>MAX_SAMPLE_GAP_MS) {
      active=true;beganMs=now;lastMs=now;return;
    }
    lastMs=now;
  }
  bool confirmed(uint32_t now,uint32_t confirmMs=5000U) const {
    return active && (uint32_t)(now-lastMs)<=MAX_SAMPLE_GAP_MS &&
           (uint32_t)(now-beganMs)>=confirmMs;
  }
};
