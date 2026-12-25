#pragma once
// Diagnostic only. One producer (LIN task), one consumer (MQTT task).
// Never called from an ISR, never controls a LIN pin or a command.
#include <stdint.h>
#include <string.h>
struct BmwLin08RawRow {
  uint32_t seq=0,header=0,response=0,age=0,ms=0,context=0;
  uint32_t overwritten=0,overruns=0,attempts=0,injected=0;
  uint32_t seen[4]={},saved[4]={},dropped[4]={};
  uint16_t edges[160]={}; // (us after PID stop edge << 1) | GPIO level
  uint8_t bytes[9]={};
  uint8_t uartBytes[12]={},uartResult=0,uartCount=0;
  uint32_t uartFlags=0,uartSnapshotAge=0;
  uint8_t uartSnapshotSource=0;
  uint8_t n=0,error=0,category=0,command=0,phase=0,txCounter=0;
  bool bytesValid=false,commandActive=false,slot=false,txOutcome=false;
};
struct BmwLin08RawQueue {
  static constexpr uint32_t CAP=8,QUOTA=30;
  BmwLin08RawRow rows[CAP]={};
  uint32_t head=0,tail=0; // accessed atomically
  uint32_t seen[4]={},saved[4]={},dropped[4]={},lastGoodMs[4]={},seq=0;
  // 0 passive OK, 1 passive bad, 2 isolated/injection slot OK, 3 slot bad.
  // A command armed but not actually masking this slot is still physically
  // passive; commandActive distinguishes it in the exported record.
  bool wanted(uint8_t cat,uint32_t ms) {
    if(cat>=4)return false;
    __atomic_add_fetch(&seen[cat],1U,__ATOMIC_RELAXED);
    if(saved[cat]>=QUOTA)return false;
    if(!(cat&1) && saved[cat] && ms-lastGoodMs[cat]<500U)return false;
    if(head-__atomic_load_n(&tail,__ATOMIC_ACQUIRE)>=CAP){++dropped[cat];return false;}
    return true;
  }
  BmwLin08RawRow& reserve(){return rows[head%CAP];}
  void commit(uint8_t cat,uint32_t ms) {
    BmwLin08RawRow& r=reserve();r.seq=++seq;++saved[cat];lastGoodMs[cat]=ms;
    memcpy(r.seen,seen,sizeof(seen));memcpy(r.saved,saved,sizeof(saved));
    memcpy(r.dropped,dropped,sizeof(dropped));
    __atomic_store_n(&head,head+1,__ATOMIC_RELEASE);
  }
  const BmwLin08RawRow* peek(){
    if(tail==__atomic_load_n(&head,__ATOMIC_ACQUIRE))return nullptr;
    return &rows[tail%CAP];
  }
  void pop(){__atomic_store_n(&tail,tail+1,__ATOMIC_RELEASE);}
};
