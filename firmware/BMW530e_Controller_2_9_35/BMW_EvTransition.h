#pragma once
#include <stdint.h>
#include <math.h>
// Host-testable decision helpers only. No CAN/LIN access. Speed in km/h.
struct BmwEvMotion {
  static constexpr uint32_t SAMPLE_MS=300, MAX_GAP_MS=1000, RISE_CONFIRM_MS=600;
  bool valid=false, speedRise=false, falling=false, rising=false, riseRun=false;
  uint32_t sampleMs=0, riseMs=0;
  float sampleSpeed=0;
  void reset(){*this=BmwEvMotion();}
  void observe(uint32_t now,float speed,bool fresh,bool pedalAndAccel){
    if(!fresh || !isfinite(speed) || speed<0){reset();return;}
    if(!valid || now-sampleMs>MAX_GAP_MS){
      reset();valid=true;sampleMs=now;sampleSpeed=speed;
    }else if(now-sampleMs>=SAMPLE_MS){
      const float delta=speed-sampleSpeed;
      const float margin=0.25f*(float)(now-sampleMs)/SAMPLE_MS;
      speedRise=delta>=margin; falling=delta<=-margin;
      sampleSpeed=speed;sampleMs=now;
    }
    rising=speed>0.5f && (speedRise || (pedalAndAccel && !falling));
    if(!rising){riseRun=false;return;}
    if(!riseRun){riseRun=true;riseMs=now;}
  }
  bool confirmed(uint32_t now) const {return valid && rising && riseRun && now-riseMs>=RISE_CONFIRM_MS;}
};
struct BmwEvPreparation {
  bool active=false, paused=false, interrupted=false, previousEligible=false;
  uint32_t elapsed=0,lastMs=0;
  void reset(){*this=BmwEvPreparation();}
  // Count only continuous eligible intervals. Preserve elapsed in hysteresis band.
  bool observe(uint32_t now,float speed,float vEv,float vSport,bool valid,
               bool rising,bool falling,bool stopped){
    if(!valid || !isfinite(speed) || !isfinite(vEv) || !isfinite(vSport) || vEv>=vSport || speed>=vSport){reset();return false;}
    if(active && now-lastMs>1000U)reset();
    if(!active){if(speed>vEv || rising)return false;active=true;lastMs=now;}
    if(rising || speed>vEv){paused=true;interrupted=true;}
    else if(falling || stopped)paused=false;
    const bool eligible=speed<=vEv && !paused && !rising;
    if(eligible && previousEligible){const uint32_t dt=now-lastMs;elapsed=(elapsed>60000U-dt)?60000U:elapsed+dt;}
    previousEligible=eligible;lastMs=now;
    return eligible;
  }
};
struct BmwEvConfirmation {
  enum State:uint8_t {IDLE,WAIT_EV,RETURN_SPORT};
  State state=IDLE;
  uint32_t sinceMs=0;
  void reset(){state=IDLE;sinceMs=0;}
  void confirmedComfort(uint32_t now,bool fromSport,bool running){reset();if(fromSport && running){state=WAIT_EV;sinceMs=now;}}
  // A return request is revocable until transmission. Zero RPM always wins.
  void observe(bool valid,bool running,bool accelerating,bool sportInFlight){
    if(!valid || !running){reset();return;}
    if(state==IDLE)return;
    if(!sportInFlight)state=accelerating?RETURN_SPORT:WAIT_EV;
  }
};

// After a confirmed anticipatory SPORT, require a new deceleration episode.
// This gate never substitutes for the full adaptive preparation timer.
struct BmwEvAfterReturn {
  bool active=false, decel=false;
  void reset(){*this=BmwEvAfterReturn();}
  void arm(){active=true;decel=false;}
  bool observe(bool valid,bool rising,bool falling,bool prepActive){
    if(!active)return true;
    if(!valid){decel=false;return false;}
    if(rising && !prepActive)decel=false;
    if(falling && !rising)decel=true;
    return decel;
  }
};
