#pragma once
// Shadow 2.7.24: asymmetric, feedback-based COMFORT timing.
// Pure C++ model (no Arduino, CAN, LIN or NVS dependencies).
// Only a confirmed *automatic* SPORT -> COMFORT LIN TX may start an
// observation. No learning from mere requests, OTA, manual buttons, or
// missing RPM. 2.9.28 adds independent SPORT/EV speed offsets to future
// threshold pairs; the existing ICE->EV confirmation-time learning remains.
#include <stdint.h>
#include <math.h>

struct BmwAdaptiveEv {
  static constexpr uint32_t QUICK_REVERSAL_MS=12000UL;
  static constexpr uint32_t GOOD_EV_MS=18000UL;
  static constexpr uint32_t GOOD_MOVING_MS=6000UL;
  static constexpr uint32_t EVALUATION_MS=30000UL;
  static constexpr uint32_t CALM_DECAY_MS=180000UL;
  static constexpr uint32_t STEP_MS=2000UL;
  static constexpr uint8_t MAX_CAUTION=3;

  uint8_t caution=0, sportCaution=0;
  bool sportEvaluating=false, seenIceOn=false;
  uint32_t sportTxMs=0, sportLastMs=0, sportMovingMs=0, sportFeedbackMs=0;
  uint16_t earlySport=0, usefulSport=0;
  static constexpr float SPEED_STEP_KMH=1.0f;
  float sportOffsetKmh() const {return sportCaution*SPEED_STEP_KMH;}
  float evOffsetKmh() const {return caution*SPEED_STEP_KMH;}
  float adjustedSport(float base,float cap,bool permitted) const {
    return permitted?fmaxf(base,fminf(cap,base+sportOffsetKmh())):base;
  }
  float adjustedEv(float base) const {return fmaxf(0.0f,base-evOffsetKmh());}
  void cancelSport(){sportEvaluating=false;seenIceOn=false;sportMovingMs=0;}
  void onAutoSport(uint32_t now,bool eligible,bool iceRunning){
    cancelSport();if(!eligible)return;
    sportEvaluating=true;seenIceOn=iceRunning;sportTxMs=sportLastMs=sportFeedbackMs=now;
  }
  void observeSport(uint32_t now,bool valid,bool iceRunning,float speed,
                    bool sportRequested,bool normalEvReturn){
    if(!valid || !isfinite(speed) || speed<0){cancelSport();return;}
    if(!sportEvaluating){
      if(sportCaution && now-sportFeedbackMs>=CALM_DECAY_MS){--sportCaution;sportFeedbackMs=now;}
      return;
    }
    const uint32_t age=now-sportTxMs, gap=now-sportLastMs;
    if(age>EVALUATION_MS || gap>1600UL){cancelSport();return;}
    sportLastMs=now;
    if(!sportRequested){
      if(normalEvReturn && age<=QUICK_REVERSAL_MS){
        if(sportCaution<MAX_CAUTION)++sportCaution;
        ++earlySport;sportFeedbackMs=now;
      }
      cancelSport();return;
    }
    if(iceRunning){seenIceOn=true;if(speed>0.5f)sportMovingMs+=gap;}
    else if(seenIceOn){cancelSport();return;} // autonomous ICE stop
    if(age>=GOOD_EV_MS && sportMovingMs>=GOOD_MOVING_MS){
      if(sportCaution)--sportCaution;
      ++usefulSport;sportFeedbackMs=now;cancelSport();
    }
  }
  bool evaluating=false, seenIceOff=false;
  uint32_t comfortTxMs=0, offSinceMs=0;
  uint32_t lastRpmMs=0, movingOffMs=0, lastFeedbackMs=0;
  uint16_t earlyReversals=0, usefulEv=0;

  void reset(){*this=BmwAdaptiveEv();}
  void cancelEv(){evaluating=false;seenIceOff=false;movingOffMs=0;lastRpmMs=0;}
  void cancel(){cancelEv();cancelSport();}

  // Only completed automatic COMFORT, from previously selected SPORT and
  // with the physical ICE still running, is eligible for an evaluation.
  void onAutoComfort(uint32_t now,bool wasSport,bool iceRunning){
    cancelEv();
    if(!wasSport || !iceRunning)return;
    evaluating=true;
    comfortTxMs=now;
    lastRpmMs=now;
    lastFeedbackMs=now;
  }

  uint32_t extraConfirmMs()const{return (uint32_t)caution*STEP_MS;}
  uint32_t requiredMs(uint32_t baseConfirmMs,bool decliningPreconfirmed,bool stopped,bool realIceRunning)const{
    const uint32_t base=decliningPreconfirmed?0UL:baseConfirmMs;
    if(stopped || !realIceRunning)return base; // do not hold ICE idling at a stop
    return base+extraConfirmMs();
  }

  void feedbackBad(uint32_t now,bool iceHadStopped){
    const uint8_t increment=iceHadStopped?2:1;
    caution=(uint8_t)((caution+increment>MAX_CAUTION)?MAX_CAUTION:caution+increment);
    ++earlyReversals;lastFeedbackMs=now;cancelEv();
  }
  void feedbackGood(uint32_t now){
    if(caution>0)--caution;
    ++usefulEv;lastFeedbackMs=now;cancelEv();
  }

  // Reversed decision is observed *before* the new automatic SPORT LIN press.
  // Thus the existing real-RPM 5 s safety gate cannot hide a quick mistake.
  void observe(uint32_t now,bool valid,bool iceRunning,float speedKmh,
               bool sportRequested){
    if(!valid || !isfinite(speedKmh) || speedKmh<0.0f){cancelEv();return;}
    // The adaptation belongs to current traffic: old caution fades without
    // forcing any opposite-mode command or expiring automatic operation.
    if(caution>0 && !evaluating && lastFeedbackMs &&
       (uint32_t)(now-lastFeedbackMs)>=CALM_DECAY_MS){
      --caution;lastFeedbackMs=now;
    }
    if(!evaluating)return;
    const uint32_t age=(uint32_t)(now-comfortTxMs);
    if(age>EVALUATION_MS){cancelEv();return;}
    const uint32_t gap=(uint32_t)(now-lastRpmMs);
    if(gap>1600UL){cancelEv();return;} // discontinuous CAN is NOT evidence
    if(!iceRunning){
      if(!seenIceOff){seenIceOff=true;offSinceMs=now;}
      if(speedKmh>0.5f && gap>0)movingOffMs+=gap;
    }
    lastRpmMs=now;
    // BMW may independently restart ICE while COMFORT remains requested.
    // This is neither proof of a useful EV episode nor evidence that our
    // automatic algorithm reversed too early: discard without feedback.
    if(iceRunning && seenIceOff && !sportRequested){cancelEv();return;}
    if(sportRequested){
      if(age<=QUICK_REVERSAL_MS)feedbackBad(now,seenIceOff);
      else cancelEv();
      return;
    }
    if(seenIceOff && (uint32_t)(now-offSinceMs)>=GOOD_MOVING_MS &&
       age>=GOOD_EV_MS && movingOffMs>=GOOD_MOVING_MS){
      feedbackGood(now);
    }
  }
};
