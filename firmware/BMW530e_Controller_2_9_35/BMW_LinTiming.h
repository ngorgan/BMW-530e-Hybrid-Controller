#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
// Passive main-loop instrumentation. No ISR changes, heap, I/O or control feedback.
// Time differences are unsigned, safe across a single 32-bit microsecond wrap.
struct BmwLinTiming {
  enum { GROUP_NORMAL, GROUP_TRANSIENT, GROUP_GPS, GROUP_NVS, GROUP_MIXED, GROUPS };
  enum { OP_GPS, OP_NVS, OP_ARCHIVE, OPS };
  enum { BOOT=1, NOT_AWAKE=2, CAN_STALE=4, CORE_INVALID=8, WAKE_PENDING=16, RECENT_WAKE=32 };
  struct Bucket { uint32_t good=0,bad=0,overwritten=0,bins[6]={}; };
  struct Op { uint32_t count=0,lastStart=0,lastDuration=0,maxDuration=0,lastLost=0,totalLost=0,lastContext=0; };
  struct Token { uint32_t start,overwritten,context; };
  Bucket buckets[GROUPS]={};
  Op ops[OPS]={};
  uint32_t previousTick=0,previousContext=0,previousOverwritten=0;
  bool haveTick=false;
  uint32_t pendingOps=0,intervalOps=0,context=0,group=GROUP_TRANSIENT;
  uint32_t tickGap=0,tickMax=0,tickCount=0,tickBins[6]={};
  uint32_t lastAge=0,lastExtra=0,lastHeader=0,lastDecodeUs=0,lastCaptureGroup=0;
  uint32_t lastCaptureContext=0,lastCaptureOps=0;
  bool inDecode=false;
  uint32_t peak[6]={}; // largest capture age since last queued snapshot
  uint32_t end[12]={}; // end serial, reason, timestamp, same capture, age, extra, gap, context, ops, last decode timestamp
  uint32_t revision=0;
  static unsigned bin(uint32_t us) {
    return us<5000?0:us<10000?1:us<20000?2:us<50000?3:us<100000?4:5;
  }
  static unsigned classify(uint32_t c,uint32_t mask) {
    const bool gps=(mask&1U)!=0, nvs=(mask&6U)!=0;
    return gps&&nvs?GROUP_MIXED:gps?GROUP_GPS:nvs?GROUP_NVS:c?GROUP_TRANSIENT:GROUP_NORMAL;
  }
  Token begin(uint32_t now,uint32_t overwritten,uint32_t c) const {return {now,overwritten,c};}
  void finish(unsigned kind,Token t,uint32_t now,uint32_t overwritten) {
    Op &o=ops[kind]; ++o.count; o.lastStart=t.start; o.lastDuration=now-t.start;
    if(o.lastDuration>o.maxDuration)o.maxDuration=o.lastDuration;
    o.lastLost=overwritten-t.overwritten; o.totalLost+=o.lastLost; o.lastContext=t.context;
    pendingOps|=1U<<kind; ++revision;
  }
  void tick(uint32_t now,uint32_t c,uint32_t overwritten) {
    inDecode=false; intervalOps=pendingOps; pendingOps=0;
    context=c|(haveTick?previousContext:0U); group=classify(context,intervalOps);
    if(haveTick){tickGap=now-previousTick;++tickCount;++tickBins[bin(tickGap)];
      if(tickGap>tickMax)tickMax=tickGap;}
    buckets[group].overwritten+=overwritten-previousOverwritten;
    previousOverwritten=overwritten;previousTick=now;previousContext=c;haveTick=true;
  }
  void capture(uint32_t age,uint32_t window,uint32_t header,uint32_t now) {
    lastAge=age;lastExtra=age>window?age-window:0;lastHeader=header;lastDecodeUs=now;
    lastCaptureGroup=group;lastCaptureContext=context;lastCaptureOps=intervalOps;
    ++buckets[group].bins[bin(lastExtra)];inDecode=true;
    if(age>peak[0]){peak[0]=age;peak[1]=header;peak[2]=now;peak[3]=group;peak[4]=context;peak[5]=intervalOps;}
  }
  void decoded(bool valid) {if(valid)++buckets[group].good;else ++buckets[group].bad;}
  void endDecode(){inDecode=false;}
  void cancel(uint32_t serial,uint32_t reason,uint32_t now,uint32_t currentContext) {
    end[0]=serial;end[1]=reason;end[2]=now;end[3]=inDecode?1U:0U;
    end[4]=lastAge;end[5]=lastExtra;end[6]=tickGap;end[7]=context;
    end[8]=intervalOps|pendingOps;end[9]=lastDecodeUs;
    end[10]=haveTick?now-previousTick:0;end[11]=currentContext;++revision;
  }
  // Stable numeric schema, append-only. No concurrent readers of this state.
  static constexpr unsigned WORDS=16+GROUPS*9+OPS*7+12+6;
  void clearPeak(){for(auto &v:peak)v=0;}
  void snapshot(uint32_t (&out)[WORDS]) const {
    unsigned i=0;
    out[i++]=lastAge;out[i++]=lastExtra;out[i++]=lastHeader;out[i++]=lastDecodeUs;
    out[i++]=lastCaptureGroup;out[i++]=lastCaptureContext;out[i++]=lastCaptureOps;
    out[i++]=tickGap;out[i++]=tickMax;out[i++]=tickCount;
    for(auto v:tickBins)out[i++]=v;
    for(const auto &b:buckets){out[i++]=b.good;out[i++]=b.bad;out[i++]=b.overwritten;for(auto v:b.bins)out[i++]=v;}
    for(const auto &o:ops){out[i++]=o.count;out[i++]=o.lastStart;out[i++]=o.lastDuration;out[i++]=o.maxDuration;out[i++]=o.lastLost;out[i++]=o.totalLost;out[i++]=o.lastContext;}
    for(auto v:end)out[i++]=v;
    for(auto v:peak)out[i++]=v;
  }
  // Append to an already complete JSON object. Preserve the old object on
  // insufficient capacity. No heap, format-string calls, or extra large buffer.
  static bool appendJson(char *p,size_t cap,size_t len,const uint32_t (&a)[WORDS]) {
    static constexpr char key[] = ",\"lin_timing_v1\":[";
    if(!len || len>=cap || p[len-1]!='}')return false;
    size_t pos=len-1;
    size_t need=sizeof(key)-1+3; // closing ]}, NUL
    for(unsigned i=0;i<WORDS;++i){
      uint32_t v=a[i];++need;while(v>=10){v/=10;++need;}if(i)++need;
    }
    if(need>cap-pos)return false;
    memcpy(p+pos,key,sizeof(key)-1);pos+=sizeof(key)-1;
    for(unsigned i=0;i<WORDS;++i){
      if(i)p[pos++]=',';
      uint32_t v=a[i];char digits[10];unsigned n=0;
      do{digits[n++]=char('0'+v%10);v/=10;}while(v);
      while(n)p[pos++]=digits[--n];
    }
    p[pos++]=']';p[pos++]='}';p[pos]=0;return true;
  }
};
