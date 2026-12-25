#pragma once
// Shadow LIN TRACE1: passive, bounded, dual-bus GPIO edge log.
// NEVER changes GPIO TX levels or the physical LIN2 forwarding policy.
// Dual ISR handlers run on the single-core ESP32-C6 GPIO interrupt service.
// Producer owns head; the MQTT task owns tail; release/acquire prevents a
// partially written event from being transmitted.
#include <Arduino.h>
#include <PubSubClient.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

struct LinTraceEvent { uint32_t relUs; uint8_t edge; uint8_t reserved[3]; };
static constexpr uint32_t LIN_TRACE_CAP=2048; // 16 KiB; reserve RAM for HTTPS alongside MQTT
static DRAM_ATTR LinTraceEvent linTraceRing[LIN_TRACE_CAP];
static volatile uint32_t linTraceHead=0;
static volatile uint32_t linTraceTail=0;
static volatile uint32_t linTraceLost=0;
static volatile uint32_t linTraceStartUs=0;
static volatile uint32_t linTraceStartMs=0;
static volatile uint32_t linTraceRun=0;
static volatile bool linTraceActive=false;
static volatile uint32_t linTraceIsrCount=0;
static constexpr uint32_t LIN_TRACE_LIMIT_MS=90000;
struct LinTraceMark { uint32_t run, relUs; uint8_t label; };
static QueueHandle_t linTraceMarkQueue=nullptr;

static void linTraceSetup() {
  linTraceMarkQueue=xQueueCreate(12,sizeof(LinTraceMark));
}
static uint32_t linTraceBuffered() {
  const uint32_t h=__atomic_load_n(&linTraceHead,__ATOMIC_ACQUIRE);
  const uint32_t t=__atomic_load_n(&linTraceTail,__ATOMIC_RELAXED);
  return h-t;
}
static void IRAM_ATTR linTraceEdgeIsr(uint8_t side, int level) {
  if (!linTraceActive) return;
  const uint32_t head=__atomic_load_n(&linTraceHead,__ATOMIC_RELAXED);
  const uint32_t tail=__atomic_load_n(&linTraceTail,__ATOMIC_ACQUIRE);
  if(head-tail>=LIN_TRACE_CAP) {++linTraceLost;return;}
  LinTraceEvent &e=linTraceRing[head&(LIN_TRACE_CAP-1U)];
  e.relUs=(uint32_t)esp_timer_get_time()-linTraceStartUs;
  e.edge=(uint8_t)((side<<1) | (level?1:0));
  ++linTraceIsrCount;
  __atomic_store_n(&linTraceHead,head+1U,__ATOMIC_RELEASE);
}
// 0=CAR dominant,1=CAR recessive,2=PANEL dominant,3=PANEL recessive.
static bool linTraceBegin() {
  if(linTraceActive || linTraceBuffered()!=0U) return false;
  linTraceActive=false;
  linTraceStartUs=(uint32_t)esp_timer_get_time();
  linTraceStartMs=millis();
  linTraceRun=esp_random();if(linTraceRun==0)linTraceRun=1;
  linTraceLost=0;linTraceIsrCount=0;
  __atomic_store_n(&linTraceHead,0U,__ATOMIC_RELEASE);
  __atomic_store_n(&linTraceTail,0U,__ATOMIC_RELEASE);
  if(linTraceMarkQueue)xQueueReset(linTraceMarkQueue);
  linTraceActive=true;
  return true;
}
static void linTraceStop() {linTraceActive=false;}
static void linTraceAutoStop() {
  if(linTraceActive && (uint32_t)(millis()-linTraceStartMs)>=LIN_TRACE_LIMIT_MS)
    linTraceStop();
}
static bool linTraceMark(uint8_t label) {
  if(!linTraceActive || !linTraceMarkQueue) return false;
  LinTraceMark mark={linTraceRun,(uint32_t)esp_timer_get_time()-linTraceStartUs,label};
  return xQueueSend(linTraceMarkQueue,&mark,0)==pdTRUE;
}
// MQTT transport reuses bmw/esp/lin/status (already authorized by ACL).
// The special trace packets do NOT replace the periodic LIN status JSON.
// QoS 0: receiver detects missing packet sequence, and MCU counts ring drops.
static void linTraceNetworkTick(PubSubClient& mqtt) {
  if(!mqtt.connected())return;
  LinTraceMark mark={};
  if(linTraceMarkQueue && xQueuePeek(linTraceMarkQueue,&mark,0)==pdTRUE){
    char body[144];
    int n=snprintf(body,sizeof(body),"{\"trace\":2,\"run\":%lu,\"us\":%lu,\"mark\":%u}",
         (unsigned long)mark.run,(unsigned long)mark.relUs,mark.label);
    if(n>0 && n<(int)sizeof(body) && mqtt.publish("bmw/esp/lin/status",body,false))
      xQueueReceive(linTraceMarkQueue,&mark,0);
  }
  // Two bounded batches per network iteration; no blocking in ISR/main loop.
  for(unsigned batch=0;batch<2;batch++){
    uint32_t tail=__atomic_load_n(&linTraceTail,__ATOMIC_RELAXED);
    const uint32_t head=__atomic_load_n(&linTraceHead,__ATOMIC_ACQUIRE);
    if(tail==head)break;
    uint32_t nEvents=head-tail;if(nEvents>52)nEvents=52;
    char body[1370];
    int at=snprintf(body,sizeof(body),
      "{\"trace\":1,\"run\":%lu,\"seq\":%lu,\"lost\":%lu,\"events\":[",
      (unsigned long)linTraceRun,(unsigned long)(tail+1U),(unsigned long)linTraceLost);
    if(at<1 || at>=(int)sizeof(body))break;
    for(uint32_t i=0;i<nEvents;i++){
      const LinTraceEvent& e=linTraceRing[(tail+i)&(LIN_TRACE_CAP-1U)];
      int written=snprintf(body+at,sizeof(body)-(size_t)at,
       "%s[%lu,%u]",i?",":"",(unsigned long)e.relUs,(unsigned)e.edge);
      if(written<1 || written>=(int)(sizeof(body)-(size_t)at))return;
      at+=written;
    }
    if(at+3>=(int)sizeof(body))break;
    body[at++]=']';body[at++]='}';body[at]='\0';
    if(!mqtt.publish("bmw/esp/lin/status",body,false))break;
    __atomic_store_n(&linTraceTail,tail+nEvents,__ATOMIC_RELEASE);
  }
}
