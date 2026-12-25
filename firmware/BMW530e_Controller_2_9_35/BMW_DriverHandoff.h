#pragma once
#include <stdint.h>
#include "BMW_LinModeFeedback.h"
// Loop-only. Never generates a LIN press. Confirmation is of the mode family,
// not an acknowledgement of the exact SPORT/Individual submode or physical frame.
struct BmwDriverHandoff {
  static constexpr uint32_t PAUSE_MS=3000U, CONFIRM_TIMEOUT_MS=3000U;
  enum State:uint8_t {IDLE,WAIT_CONFIRM,STABILIZE};
  enum Outcome:uint8_t {NONE,VERIFIED,TIMEOUT};
  Outcome outcome=NONE;
  State state=IDLE;
  uint8_t target=0;
  bool released=false;
  uint32_t releaseSerial=0, releaseMs=0, confirmedMs=0, confirmedChanges=0;
  uint32_t lastPressMs=0, presses=0, completed=0;
  bool active() const {return state!=IDLE;}
  void clear(){state=IDLE;target=0;released=false;confirmedMs=0;outcome=NONE;}
  void press(uint8_t wanted,uint32_t now){
    ++presses;lastPressMs=now;target=wanted;released=false;
    state=WAIT_CONFIRM;confirmedMs=0;outcome=NONE;
  }
  void neutral(uint32_t now,const BmwLinModeFeedback& f){
    if(!active() || released)return;
    released=true;releaseSerial=f.serial;releaseMs=now;
  }
  void invalidate(){if(active()){state=WAIT_CONFIRM;released=false;confirmedMs=0;}}
  bool tick(uint32_t now,const BmwLinModeFeedback& f,bool healthy){
    if(!active())return false;
    if(!healthy){invalidate();return false;}
    if(!released)return false;
    const bool observed=f.fresh(now) &&
      (uint32_t)(f.serial-releaseSerial)>=2U && (uint32_t)(f.lastMs-releaseMs)<0x80000000U;
    const bool match=observed && target && f.mode==target;
    if(!match){
      state=WAIT_CONFIRM;confirmedMs=0;
      // A missed physical command cannot freeze AUTO indefinitely. Never
      // abandon a handoff while the actual BMW mode is stale or unknown.
      // Unhealthy LIN/CAN still requires a new neutral observation above.
      if(observed && (uint32_t)(now-releaseMs)>=CONFIRM_TIMEOUT_MS){
        outcome=TIMEOUT;state=IDLE;return true;
      }
      return false;
    }
    if(state!=STABILIZE || f.changes!=confirmedChanges){
      state=STABILIZE;confirmedMs=now;confirmedChanges=f.changes;return false;
    }
    if(now-confirmedMs<PAUSE_MS)return false;
    ++completed;outcome=VERIFIED;state=IDLE;return true;
  }
  uint32_t remaining(uint32_t now) const {
    if(!active())return 0U;
    if(state!=STABILIZE){
      if(!released)return CONFIRM_TIMEOUT_MS;
      const uint32_t age=now-releaseMs;
      return age>=CONFIRM_TIMEOUT_MS?0U:CONFIRM_TIMEOUT_MS-age;
    }
    const uint32_t age=now-confirmedMs;return age>=PAUSE_MS?0U:PAUSE_MS-age;
  }
};
