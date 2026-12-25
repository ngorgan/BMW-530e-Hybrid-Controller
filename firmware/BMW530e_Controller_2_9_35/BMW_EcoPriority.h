#pragma once
#include <stdint.h>
#include "BMW_LinModeFeedback.h"
#include "BMW_Lin08Protocol.h"
// Loop context only. Only a genuine physical ECO press latches priority.
// Legacy diagnostic enum values remain reserved for historical logs.
struct BmwEcoPriority {
  enum Source:uint8_t {NONE=0, PID49=1, PHYSICAL=2, MQTT=3};
  enum Release:uint8_t {NO_RELEASE=0, VERIFIED_DRIVER=1, STABLE_NON_ECO=2, SESSION_END=3};
  static constexpr uint32_t PAUSE_MS=3000U;
  Source source=NONE, lastSource=NONE;
  Release lastRelease=NO_RELEASE;
  uint32_t activations=0,releases=0,triggerMs=0,triggerSerial=0;
  uint8_t triggerD2=0,triggerMode=0;
  bool stabilizing=false;
  uint32_t stableMs=0,stableChanges=0,stableSerial=0;
  uint8_t stableMode=0;
  bool active() const {return source!=NONE;}
  void resetWindow(){stabilizing=false;}
  void activate(Source s,uint32_t now,uint8_t d2,const BmwLinModeFeedback& f){
    if(s!=PHYSICAL)return; // feedback and one-shot remote mode commands cannot latch
    if(source!=s){source=s;lastSource=s;++activations;triggerMs=now;
      triggerD2=d2;triggerMode=f.mode;triggerSerial=f.serial;}
    resetWindow();
  }
  void release(Release why){if(active()){source=NONE;lastRelease=why;++releases;}resetWindow();}
  uint32_t remaining(uint32_t now) const {
    if(!stabilizing)return 0;
    const uint32_t elapsed=now-stableMs;
    return elapsed>=PAUSE_MS?0U:PAUSE_MS-elapsed;
  }
  const char* note() const {
    return "ECO PRO fizic; AUTO suspendat pana la SPORT/COMFORT fizic confirmat sau sesiune noua";
  }
};

// 2.9.14: a valid PANEL neutral observation in the current healthy driving
// context is required before qualifying a new ECO press. Two adjacent decoded
// frames (A/A, A/B, B/A or B/B) qualify the physical intent. A lost frame or
// CAN/LIN health loss invalidates ONLY the candidate, never the existing latch.
// This helper cannot send LIN or infer a physical press from PID49.
struct BmwEcoPhysicalQualifier {
  static constexpr uint32_t MAX_GAP_MS=160U; // existing PID08 life-counter window
  bool neutralSeen=false;
  uint8_t frames=0;
  uint32_t lastSerial=0,lastMs=0;
  void reset(){neutralSeen=false;frames=0;lastSerial=lastMs=0;}
  bool observe(uint32_t serial,uint32_t ms,uint8_t d2){
    const bool adjacent=neutralSeen && (uint32_t)(serial-lastSerial)==1U &&
      (uint32_t)(ms-lastMs)<=MAX_GAP_MS;
    if(!d2){neutralSeen=true;frames=0;lastSerial=serial;lastMs=ms;return false;}
    const bool eco=d2==BMW_LIN08_ECO_A || d2==BMW_LIN08_ECO_B;
    if(!eco || !adjacent){reset();return false;}
    lastSerial=serial;lastMs=ms;
    if(frames<2)++frames;
    return frames>=2;
  }
};
