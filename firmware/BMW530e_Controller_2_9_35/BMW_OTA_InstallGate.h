#pragma once
#include <stdint.h>
#include <math.h>
// OTA allowed after 5s without a positive speed observed in this boot.
// Once speed>0.5 was seen, stale/missing CAN is NEVER proof of parking.
// Require 5 seconds of verified fresh zero-speed before releasing that latch.
enum class BmwOtaGateMode : uint8_t { WAITING=0, SPEED_ZERO=1, NO_POSITIVE_SPEED=2 };
struct BmwOtaInstallGate {
  static constexpr uint32_t DWELL_MS=5000UL;
  BmwOtaGateMode mode=BmwOtaGateMode::WAITING;
  uint32_t startedAtMs=0;
  bool tracking=false;
  bool movingSinceVerifiedStop=false;
  uint32_t stopCandidateAtMs=0;
  void reset() { mode=BmwOtaGateMode::WAITING; startedAtMs=0;tracking=false; }
  bool update(uint32_t nowMs, bool /*canEverSeen*/,uint32_t /*lastAnyCanRx*/,
              bool speedFresh,bool lastSpeedSeen,float lastSpeedKmh,
              bool /*parkedHint*/=false) {
    const bool valid=speedFresh && lastSpeedSeen && isfinite(lastSpeedKmh);
    const bool moving=valid && lastSpeedKmh>0.5f;
    const bool zero=valid && lastSpeedKmh>=0.0f && lastSpeedKmh<=0.5f;
    if(moving){movingSinceVerifiedStop=true;stopCandidateAtMs=0;reset();return false;}
    if(movingSinceVerifiedStop){
      if(!zero){stopCandidateAtMs=0;reset();return false;}
      if(!stopCandidateAtMs)stopCandidateAtMs=nowMs?nowMs:1;
      if((uint32_t)(nowMs-stopCandidateAtMs)<DWELL_MS){reset();return false;}
      movingSinceVerifiedStop=false;
      mode=BmwOtaGateMode::SPEED_ZERO;
      startedAtMs=stopCandidateAtMs;
      tracking=true;
      stopCandidateAtMs=0;
      return true; // Five seconds of continuously fresh zero-speed evidence.
    }
    BmwOtaGateMode next=zero?BmwOtaGateMode::SPEED_ZERO:BmwOtaGateMode::NO_POSITIVE_SPEED;
    // Switching from fresh zero to missing CAN is not a new risk if no
    // positive speed has ever been observed. Keep the same 5s dwell.
    if(!tracking){mode=next;startedAtMs=nowMs;tracking=true;return false;}
    mode=next;
    return (uint32_t)(nowMs-startedAtMs)>=DWELL_MS;
  }
};
