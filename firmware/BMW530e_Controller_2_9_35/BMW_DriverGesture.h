#pragma once
#include <stdint.h>
#include "BMW_Lin08Protocol.h"
// Loop-only observer of decoded, genuine PANEL PID08; never actuates LIN.
// A/B are one button family; require neutral and two consecutive coherent
// frames for each distinct press. No inferred intent from PID49 or virtual TX.
struct BmwDriverGesture {
  static constexpr uint32_t WINDOW_US=3000000U, GAP_US=160000U;
  enum Button:uint8_t {NEUTRAL=0,SPORT=1,COMFORT=2,ECO=3,OTHER=4};
  uint8_t stage=0, held=NEUTRAL, samples=0;
  bool seen=false, neutral=false, counted=false;
  uint32_t startUs=0, lastUs=0, firstUs=0, lastSerial=0, completed=0;
  static Button button(uint8_t d2){
    switch(d2){case 0:return NEUTRAL;
      case BMW_LIN08_SPORT_A:case BMW_LIN08_SPORT_B:return SPORT;
      case BMW_LIN08_COMFORT_A:case BMW_LIN08_COMFORT_B:return COMFORT;
      case BMW_LIN08_ECO_A:case BMW_LIN08_ECO_B:return ECO;
      default:return OTHER;}
  }
  void clear(){stage=0;held=NEUTRAL;samples=0;seen=false;neutral=false;counted=false;}
  bool ecoCandidateInWindow() const {
    return stage==2 && held==ECO && samples==1 && (uint32_t)(firstUs-startUs)<WINDOW_US;
  }
  void expire(uint32_t now){
    // Do not expire against loop time while a frame may still be decoding.
    // The next actual capture timestamp decides the strict 3 s boundary.
    if(seen && (uint32_t)(now-lastUs)>GAP_US)clear();
  }
  uint32_t remainingMs(uint32_t now) const {
    const uint32_t age=now-startUs;
    return stage && age<WINDOW_US ? (WINDOW_US-age+999U)/1000U : 0U;
  }
  uint8_t nextMode() const {return stage==1?0x43:stage==2?0x63:0;}
  bool observe(uint32_t serial,uint32_t us,uint8_t d2,bool coherent){
    if(seen && serial==lastSerial)return false;
    if(!coherent || !seen || (uint32_t)(serial-lastSerial)!=1U || (uint32_t)(us-lastUs)>GAP_US)clear();
    // Expiration uses physical capture timestamps, including timer wrap.
    if(stage && (uint32_t)(us-startUs)>=WINDOW_US && !ecoCandidateInWindow())stage=0;
    seen=true;lastUs=us;lastSerial=serial;
    const Button b=button(d2);
    if(b==NEUTRAL){
      if(held!=NEUTRAL && !counted)stage=0; // unqualified intervening press
      held=NEUTRAL;samples=0;counted=false;neutral=true;return false;
    }
    if(b==OTHER){stage=0;held=OTHER;neutral=false;samples=0;counted=false;return false;}
    if(b!=held){
      if(!neutral || held!=NEUTRAL){stage=0;held=b;samples=0;neutral=false;counted=false;return false;}
      held=b;neutral=false;counted=false;samples=1;firstUs=us;
      // Any distinct out-of-order press invalidates the previous prefix.
      if(b==SPORT)stage=0;
      else if((b==COMFORT && stage!=1)||(b==ECO && stage!=2))stage=0;
      return false;
    }
    if(counted || samples!=1)return false; // held button is one event, not repeated presses
    samples=2;counted=true;
    if(b==SPORT){stage=1;startUs=firstUs;return false;}
    if(b==COMFORT && stage==1){stage=2;return false;}
    if(b==ECO && stage==2 && (uint32_t)(firstUs-startUs)<WINDOW_US){stage=0;++completed;return true;}
    stage=0;return false;
  }
};
