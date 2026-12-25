#pragma once
// CAN60: 60 seconds of ALL K-CAN4 frames, passive LISTEN_ONLY.
// No dynamic allocation, flash or network operations in the CAN reception loop.
// Drops and gaps are reported; a CSV is COMPLETE only if checked at server.
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <PubSubClient.h>
#include <driver/twai.h>
static constexpr uint32_t CAN10_CAPTURE_MS=60000UL;
static constexpr const char* CAN10_CMD_TOPIC="bmw/esp/can/cmd";
static constexpr const char* CAN10_FRAMES_TOPIC="bmw/esp/can/frames";
static constexpr const char* CAN10_STATUS_TOPIC="bmw/esp/can/status";
struct Can10Frame { uint32_t seq,us,id; uint8_t dlc,flags,data[8]; };
static QueueHandle_t can10Frames=nullptr;
static QueueHandle_t can10Commands=nullptr;
static volatile uint32_t can10Run=0,can10StartMs=0,can10StartUs=0;
static volatile uint32_t can10Seen=0,can10Lost=0,can10Packets=0;
static volatile uint32_t can10TwaiMissed=0,can10TwaiOverrun=0;
static volatile bool can10Active=false,can10Stopped=true,can10StatusDirty=false,can10PendingTx=false;
static uint32_t can10BaselineMissed=0,can10BaselineOverrun=0;
static void can10Setup(){
  can10Frames=xQueueCreate(1024,sizeof(Can10Frame));
  can10Commands=xQueueCreate(1,sizeof(uint32_t));
}
static void can10OnMqtt(const char* topic,const byte* payload,unsigned int n){
  if(strcmp(topic,CAN10_CMD_TOPIC)!=0 || n!=16 ||
     memcmp(payload,"START60|",8)!=0 || !can10Commands || !can10Frames) return;
  uint32_t run=0;
  for(unsigned i=8;i<16;i++) {
    const char c=(char)payload[i];
    const int h=(c>='0'&&c<='9')?c-'0':
        (c>='A'&&c<='F')?c-'A'+10:
        (c>='a'&&c<='f')?c-'a'+10:-1;
    if(h<0)return;
    run=(run<<4)|((uint32_t)h);
  }
  if(run && can10Stopped && !can10Active && !can10PendingTx &&
     uxQueueMessagesWaiting(can10Frames)==0)
    xQueueSend(can10Commands,&run,0);
}
// Called from existing CAN loop, independent of vehicle speed.
static void can10MainTick(){
  const uint32_t now=millis();
  if(!can10Active && can10Stopped && can10Commands){
    uint32_t next=0;
    if(xQueueReceive(can10Commands,&next,0)==pdTRUE &&
       uxQueueMessagesWaiting(can10Frames)==0){
      twai_status_info_t info={};
      if(twai_get_status_info(&info)==ESP_OK){
        can10BaselineMissed=info.rx_missed_count;
        can10BaselineOverrun=info.rx_overrun_count;
      } else {can10BaselineMissed=0;can10BaselineOverrun=0;}
      can10Seen=0;can10Lost=0;can10Packets=0;
      can10TwaiMissed=0;can10TwaiOverrun=0;
      can10Run=next;can10StartMs=now;can10StartUs=micros();
      can10Stopped=false;can10Active=true;can10StatusDirty=true;
    }
  }
  if(can10Active && (uint32_t)(now-can10StartMs)>=CAN10_CAPTURE_MS){
    can10Active=false;can10Stopped=true;can10StatusDirty=true;
    twai_status_info_t info={};
    if(twai_get_status_info(&info)==ESP_OK){
      can10TwaiMissed=info.rx_missed_count-can10BaselineMissed;
      can10TwaiOverrun=info.rx_overrun_count-can10BaselineOverrun;
    }
  }
}
static inline void can10OnFrame(const twai_message_t& m){
  if(!can10Active || !can10Frames)return;
  Can10Frame f={};
  f.seq=++can10Seen;
  f.us=(uint32_t)(micros()-can10StartUs);
  f.id=m.identifier;
  f.dlc=m.data_length_code<=8?m.data_length_code:8;
  f.flags=(m.extd?1:0)|(m.rtr?2:0);
  for(unsigned i=0;i<f.dlc;i++)f.data[i]=m.data[i];
  if(xQueueSend(can10Frames,&f,0)!=pdTRUE)++can10Lost;
}
static bool can10Buffered(){return can10Frames && uxQueueMessagesWaiting(can10Frames)>0;}
// Only network task writes MQTT. The TX message is retained on transient error.
static void can10NetworkTick(PubSubClient& mqtt){
  if(!can10Frames)return;
  static char pending[1600];
  static bool hasPending=false;
  static uint32_t statusLast=0;
  for(int batch=0;batch<4;batch++){
    if(!hasPending && can10Buffered()){
      size_t off=(size_t)snprintf(pending,sizeof(pending),
        "{\"run\":%lu,\"frames\":[",(unsigned long)can10Run);
      Can10Frame f;
      int wrote=0;
      while(wrote<18 && xQueueReceive(can10Frames,&f,0)==pdTRUE){
        char row[105];
        int n=snprintf(row,sizeof(row),"%s[%lu,%lu,%lu,%u,%u,\"",
          wrote?",":"",(unsigned long)f.seq,(unsigned long)f.us,
          (unsigned long)f.id,(unsigned)f.dlc,(unsigned)f.flags);
        if(n<=0 || (size_t)n+18>=sizeof(row) || off+(size_t)n+20>=sizeof(pending)){
          // Unexpected overflow: explicitly mark the frame lost rather than corrupt JSON.
          ++can10Lost;continue;
        }
        memcpy(pending+off,row,(size_t)n);off+=(size_t)n;
        static const char *hex="0123456789ABCDEF";
        for(int j=0;j<f.dlc;j++){
          pending[off++]=hex[f.data[j]>>4];pending[off++]=hex[f.data[j]&15];
        }
        pending[off++]='"';pending[off++]=']';wrote++;
      }
      pending[off++]=']';pending[off++]='}';pending[off]=0;
      hasPending=wrote>0;can10PendingTx=hasPending;
    }
    if(!hasPending)break;
    if(!mqtt.publish(CAN10_FRAMES_TOPIC,pending,false))break;
    ++can10Packets;hasPending=false;can10PendingTx=false;
  }
  const uint32_t now=millis();
  if(can10Run && (can10StatusDirty || (uint32_t)(now-statusLast)>=1000UL)){
    const unsigned remaining=(unsigned)uxQueueMessagesWaiting(can10Frames);
    const bool done=can10Stopped && remaining==0 && !hasPending;
    char info[310];
    snprintf(info,sizeof(info),
      "{\"run\":%lu,\"active\":%s,\"done\":%s,\"seen\":%lu,"
      "\"dropped\":%lu,\"twai_missed\":%lu,\"twai_overrun\":%lu,"
      "\"packets\":%lu,\"buffer\":%u,\"elapsed_ms\":%lu}",
      (unsigned long)can10Run,can10Active?"true":"false",done?"true":"false",
      (unsigned long)can10Seen,(unsigned long)can10Lost,
      (unsigned long)can10TwaiMissed,(unsigned long)can10TwaiOverrun,
      (unsigned long)can10Packets,remaining,
      (unsigned long)(now-can10StartMs));
    if(mqtt.publish(CAN10_STATUS_TOPIC,info,false)){
      statusLast=now;can10StatusDirty=false;
    }
  }
}
