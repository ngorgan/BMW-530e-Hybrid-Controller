#pragma once
// 2.9.3 passive diagnostics. All except the overwrite counter are task-only.
#include <stdint.h>
#include "BMW_Lin08Protocol.h"
struct BmwLin08Diagnostics {
  uint32_t badEdges=0,badDecode=0,badCrc8=0,badChecksum=0,badBoth=0;
  uint32_t badCounter=0,badInterval=0,firstBaseline=0;
  uint32_t processMaxUs=0,responseDelayMaxUs=0,responseDelaySamples=0;
  bool validate(const BmwLin08Frame& f) {
    const bool crc=f.data[0]==bmwLin08Crc8(&f.data[1]);
    const bool cs=f.lin_checksum==bmwLinEnhancedChecksum(0x08u,f.data,8);
    if(!crc)++badCrc8;
    if(!cs)++badChecksum;
    if(!crc && !cs)++badBoth;
    return crc && cs;
  }
  void sequence(bool baseline,bool interval,bool counter) {
    if(!baseline){++firstBaseline;return;}
    if(!interval)++badInterval;
    if(!counter)++badCounter;
  }
};
// Gate mask: bridge, ready, hardware, baud, master, stable, no valid frame, stale.
struct BmwLinWaitDiagnostics {
  uint64_t totalMs=0;
  uint32_t sinceMs=0,episodes=0,mask=0,gateChecks[8]={},armErrors=0;
  bool active=false;
  void set(uint32_t now,bool waiting) {
    if(waiting && !active){sinceMs=now;++episodes;}
    if(!waiting && active)totalMs+=(uint32_t)(now-sinceMs);
    active=waiting;
    if(!waiting)mask=0;
  }
  void gate(uint32_t bits) {
    mask=bits;
    for(unsigned i=0;i<8;i++)if(bits&(1U<<i))++gateChecks[i];
  }
  void armError(){mask=0;++armErrors;}
  uint64_t elapsed(uint32_t now) const {return totalMs+(active?(uint32_t)(now-sinceMs):0U);}
};
static BmwLin08Diagnostics lin08Diag;
static BmwLinWaitDiagnostics linWaitDiag;
