#pragma once
// Task-context PID49 feedback and verification; no ISR, no RPM inference.
#include <stdint.h>

struct BmwLinModeFeedback {
  static constexpr uint32_t FRESH_MS=1200U;
  uint32_t serial=0, lastMs=0, sinceMs=0, run=0, changes=0;
  uint32_t lastSport=0,lastComfort=0,lastEco=0,lastUnknown=0;
  uint8_t mode=0;
  static bool selectable(uint8_t m){return m==0x23 || m==0x43 || m==0x63;}
  bool fresh(uint32_t now) const {return run>=2 && selectable(mode) && (uint32_t)(lastMs-sinceMs)>=100U && (uint32_t)(now-lastMs)<=FRESH_MS;}
  void invalidate(){mode=0;run=0;++changes;}
  void observe(uint8_t m,uint32_t now){
    ++serial;
    if(m!=mode || !run || (uint32_t)(now-lastMs)>FRESH_MS){
      ++changes;mode=m;run=1;sinceMs=now;
    } else if(run<UINT32_MAX) ++run;
    lastMs=now;
    switch(m){case 0x23:lastSport=serial;break;case 0x43:lastComfort=serial;break;
      case 0x63:lastEco=serial;break;default:lastUnknown=serial;break;}
  }
  uint32_t seen(uint8_t m) const {return m==0x23?lastSport:m==0x43?lastComfort:m==0x63?lastEco:lastUnknown;}
};

struct BmwLinModeVerify {
  enum Result:uint8_t {IDLE,TX,WAIT,CONFIRMED,UNCHANGED,CONFLICT};
  // Wait for repeated fresh master reports after the entire button sequence.
  // Negative acknowledgement is inferred from persistent old mode, not a LIN ACK.
  static constexpr uint32_t NEGATIVE_MS=3000U;
  Result result=IDLE;
  uint8_t target=0, before=0;
  uint32_t startSerial=0, doneSerial=0, doneMs=0, frames=0, beforeChanges=0;
  uint32_t targetSeenAtStart=0;
  // Terminal negative observation: new physical and master reports are required
  // before another transaction, independently of target/owner changes.
  uint32_t failureMs=0, failureRxSerial=0, failureModeSerial=0;
  static constexpr uint32_t RETRY_MS=1000U;
  bool failed() const {return result==UNCHANGED || result==CONFLICT;}
  void failure(Result r,uint32_t now,const BmwLinModeFeedback& f,uint32_t rx){
    result=r;failureMs=now;failureRxSerial=rx;failureModeSerial=f.serial;
  }
  const char* retryBlock(uint32_t now,const BmwLinModeFeedback& f,
                         uint32_t rx,uint8_t neutralRun) const {
    if(pending())return "WAIT_BMW_FEEDBACK";
    if(!failed())return nullptr;
    if((uint32_t)(now-failureMs)<RETRY_MS)return "RETRY_DELAY";
    if(!f.fresh(now) || f.run<3U || (uint32_t)(f.serial-failureModeSerial)<2U)
      return "RETRY_PID49";
    if(neutralRun<3U || (uint32_t)(rx-failureRxSerial)<3U)
      return "RETRY_PID08";
    return nullptr;
  }
  bool pending() const {return result==TX || result==WAIT;}
  void begin(uint8_t desired,const BmwLinModeFeedback& f){
    target=desired;before=f.mode;startSerial=f.serial;beforeChanges=f.changes;
    targetSeenAtStart=f.seen(target);doneSerial=0;doneMs=0;frames=0;result=TX;
  }
  void completed(uint32_t now,const BmwLinModeFeedback& f,uint32_t n){
    if(result!=TX)return;
    frames=n;doneSerial=f.serial;doneMs=now;result=WAIT;
  }
  void poll(uint32_t now,const BmwLinModeFeedback& f,uint32_t rx){
    if(result!=WAIT || !f.fresh(now) || (uint32_t)(f.serial-doneSerial)<2U || (uint32_t)(now-doneMs)<100U)return;
    if(f.mode==target){result=CONFIRMED;return;}
    // Never re-send if BMW reported the target even once during this attempt,
    // or if a different mode / discontinuity occurred. Require a fresh, stable
    // old mode across the entire observation period (no gaps / lost UART data).
    if((uint32_t)(now-doneMs)<NEGATIVE_MS || (uint32_t)(f.serial-doneSerial)<3U || f.run<3U)return;
    if(f.mode==before && f.changes==beforeChanges && f.seen(target)==targetSeenAtStart)
      failure(UNCHANGED,now,f,rx);
    else failure(CONFLICT,now,f,rx);
  }
  static const char* name(Result r){switch(r){case TX:return "TX";case WAIT:return "WAIT_PID49";
    case CONFIRMED:return "BMW_CONFIRMED";case UNCHANGED:return "BMW_UNCHANGED";
    case CONFLICT:return "BMW_UNCERTAIN";default:return "IDLE";}}
};

// Consecutive genuine neutral PID08 frames in task context; a discontinuity
// restarts the run and a decode error or physical press clears it.
struct BmwLinNeutralRun {
  uint8_t count=0;
  void clear(){count=0;}
  void observe(bool neutral,bool continuous){
    if(!neutral){clear();return;}
    if(!continuous){count=1;return;}
    if(count<3U)++count;
  }
};
