#pragma once
// Adaptive day budget: planning only; no CAN requests, LIN, OTA or mode authority.
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <string.h>
#include <limits.h>
#include "BMW_DayContext.h"
struct BmwPlanDay {
  int32_t key;
  uint16_t startMinute;
  uint16_t movingMinutes;
  float urbanKm, totalKm;
};
struct BmwDailyPlan {
  enum Zone : uint8_t { UNKNOWN=0, BUCHAREST=1, OUTSIDE=2 };
  static constexpr uint32_t MAGIC=0x29320001U;
  static constexpr uint8_t CAPACITY=21;
  static constexpr uint16_t UNKNOWN_MINUTE=UINT16_MAX;
  static constexpr uint16_t UNKNOWN_MOVING=UINT16_MAX;
  static constexpr float RESERVE=10.0f, MAX_KM=110.0f, FALLBACK_KM=100.0f;
  static constexpr float CITY_RADIUS_KM=25.0f, GPS_MAX_START_KM=3.0f;
  uint32_t magic;
  int32_t day;
  uint16_t startMinute;
  uint8_t zone, count;
  float startSoc, baseKm, budgetKm, baselineSoc;
  // Net charge credited above the 10% reserve, stored for diagnostics.
  float chargePoints;
  BmwPlanDay history[CAPACITY];
  uint32_t check;
  static bool socOk(float soc){return isfinite(soc)&&soc>=0&&soc<=100;}
  static float usable(float soc){return socOk(soc)?fmaxf(0,soc-RESERVE):0;}
  static float outsideFactor(uint16_t m){
    if(m==UNKNOWN_MINUTE)return 1.0f; // user supplied distance without start time
    return fmaxf(0.5f,fminf(1.2f,1.0f-0.05f*((float)m/60.0f-12.0f)));
  }
  static float bucharestFactor(uint16_t m){
    return fmaxf(0.4f,1.0f-0.1f*fmaxf(0,(float)m/60.0f-17.0f));
  }
  static Zone classify(double lat,double lon){
    if(!isfinite(lat)||!isfinite(lon)||fabs(lat)>90||fabs(lon)>180||
        (fabs(lat)<0.001&&fabs(lon)<0.001))return UNKNOWN;
    return bmwCityDistanceKm(lat,lon,44.4268,26.1025)<=CITY_RADIUS_KM?BUCHAREST:OUTSIDE;
  }
  static bool validRecord(const BmwPlanDay& r){
    return bmwContextForDayKey(r.key).weekday!=0 &&
      (r.startMinute<1440||r.startMinute==UNKNOWN_MINUTE) &&
      isfinite(r.urbanKm)&&r.urbanKm>=0&&r.urbanKm<=2000&&
      ((isfinite(r.totalKm)&&r.totalKm>=r.urbanKm&&r.totalKm<=2000)||
       (isnan(r.totalKm)&&r.startMinute==UNKNOWN_MINUTE));
  }
  uint32_t checksum()const{
    const uint8_t* p=(const uint8_t*)this; uint32_t h=2166136261U;
    for(size_t i=0;i<offsetof(BmwDailyPlan,check);++i){h^=p[i];h*=16777619U;}
    return h;
  }
  void seal(){check=checksum();}
  void reset(){
    memset(this,0,sizeof(*this));magic=MAGIC;day=INT32_MIN;
    baselineSoc=startSoc=NAN;baseKm=budgetKm=FALLBACK_KM;seal();
  }
  bool valid()const{
    if(magic!=MAGIC||count>CAPACITY||checksum()!=check||zone>OUTSIDE||
       !isfinite(baseKm)||baseKm<0||baseKm>MAX_KM||
       !isfinite(budgetKm)||budgetKm<0||budgetKm>MAX_KM||
       !isfinite(chargePoints)||chargePoints<0||
       !(isnan(baselineSoc)||socOk(baselineSoc)))return false;
    if(day!=INT32_MIN&&(!bmwContextForDayKey(day).weekday||!socOk(startSoc)||startMinute>=1440))return false;
    for(uint8_t i=0;i<count;++i)if(!validRecord(history[i])||(i&&history[i-1].key>=history[i].key))return false;
    return true;
  }
  bool active(int32_t key)const{return day==key&&day!=INT32_MIN&&socOk(startSoc);}
  bool addRecord(const BmwPlanDay& r){
    if(!validRecord(r))return false;
    for(uint8_t i=0;i<count;++i)if(history[i].key==r.key){history[i]=r;return true;}
    if(count==CAPACITY){
      if(r.key<history[0].key)return false;
      memmove(history,history+1,(CAPACITY-1)*sizeof(BmwPlanDay));--count;
    }
    uint8_t i=count;
    while(i&&history[i-1].key>r.key){history[i]=history[i-1];--i;}
    history[i]=r;++count;return true;
  }
  float predict(int32_t key,uint16_t minute,Zone z)const{
    if(z!=OUTSIDE)return FALLBACK_KM*bucharestFactor(minute);
    const auto ctx=bmwContextForDayKey(key);
    const bool off=ctx.holiday||ctx.weekend;
    float group=0,same=0,all=0;uint8_t ng=0,ns=0,na=0;
    for(uint8_t i=0;i<count;++i){
      const auto& r=history[i];if(r.key>=key)continue;
      const auto c=bmwContextForDayKey(r.key);
      const float normalized=r.urbanKm/outsideFactor(r.startMinute);
      all+=normalized;++na;
      if((c.holiday||c.weekend)!=off)continue;
      group+=normalized;++ng;
      if(!off&&c.weekday==ctx.weekday){same+=normalized;++ns;}
    }
    // Sparse category: use all eligible outside days; no history -> 100 km at noon.
    float p=ng?group/ng:na?all/na:FALLBACK_KM;
    if(ns)p=(p+same/ns)*0.5f;
    return fminf(MAX_KM,fmaxf(0,p*outsideFactor(minute)));
  }
  // Outside: 1 displayed SOC point per predicted km is enough. Never reduce
  // a covered forecast; only the 10% hard reserve makes initial budget zero.
  // Bucharest retains the original proportional usable-energy policy.
  static float initialBudget(Zone z,float base,float soc){
    if(!socOk(soc)||soc<=RESERVE||base<=0)return 0;
    return z==OUTSIDE?fminf(base,soc):base*usable(soc)/90.0f;
  }
  float kmPerChargePoint()const{return zone==OUTSIDE?1.0f:baseKm/90.0f;}
  void recomputeBudget(){
    budgetKm=fminf(MAX_KM,initialBudget((Zone)zone,baseKm,startSoc)+chargePoints*kmPerChargePoint());
  }
  void rebase(Zone z){
    zone=z;baseKm=predict(day,startMinute,z);
    recomputeBudget();
  }
  void begin(int32_t key,uint16_t minute,float soc){
    day=key;startMinute=minute;startSoc=soc;baselineSoc=soc;
    chargePoints=0;rebase(UNKNOWN);
  }
  void finish(int32_t key,float urban,float total,uint32_t movingMs){
    if(!isfinite(total)||total<=0.05f)return;
    const bool knownOutside=active(key)&&zone==OUTSIDE;
    // User explicitly confirmed the 23 Dec day began outside. It may have
    // begun under an earlier firmware, so do not fabricate the start time.
    const bool confirmedMigration=key==bmwDaysFromCivil(2026,12,23)&&
      (!active(key)||zone==UNKNOWN);
    if(!knownOutside&&!confirmedMigration)return;
    const uint16_t start=active(key)?startMinute:UNKNOWN_MINUTE;
    const BmwPlanDay r={key,start,(uint16_t)fminf(65534,movingMs/60000U),urban,total};
    addRecord(r);
  }
  float credit(float soc){
    if(!socOk(soc)||!socOk(baselineSoc))return 0;
    const float rise=soc-baselineSoc;
    if(rise<10.0f)return 0;
    const float gain=fmaxf(0,usable(soc)-usable(baselineSoc));
    chargePoints+=gain;
    const float old=budgetKm;
    budgetKm=fminf(MAX_KM,budgetKm+kmPerChargePoint()*gain);
    return budgetKm-old;
  }
  float reference(float factor)const{return budgetKm*factor;} // temporary timing reference, not the daily budget
  float targetSoc(float urban,float factor)const{
    if(!isfinite(urban)||urban<0||!isfinite(factor)||factor<=0)return 100;
    if(baseKm<=0||budgetKm<=0)return RESERVE;
    // Keep the reserve and begin at the budget's available SOC, not at 100%.
    // Existing weekday reserve factor postpones use until rush hour.
    const float ref=reference(factor);
    if(ref<=0||urban>=ref)return RESERVE;
    // An undiminished outside distance is NOT equivalent to 100% SOC.
    // Use real starting usable SOC + the same confirmed net charge points.
    const float energyPoints=zone==OUTSIDE ? usable(startSoc)+chargePoints
                                         : 90.0f*budgetKm/baseKm;
    return fminf(100,fmaxf(RESERVE,RESERVE+energyPoints*(1.0f-urban/ref)));
  }
};
// Runtime-only wake qualification. Persisted baseline must remain immutable
// until a confirmed comparison/new service day; repeated short wakes do not
// consume or overwrite it.
struct BmwPlanCanWake {
  bool online=false,pending=true,waiting=false;
  uint32_t since=0;
  bool update(bool present,uint32_t now){
    bool loss=online&&!present;
    if(loss){online=false;waiting=false;pending=true;}
    if(present&&!online){online=true;waiting=true;since=now;}
    return loss;
  }
  bool ready(uint32_t now)const{return online&&pending&&waiting&&uint32_t(now-since)>=60000UL;}
  void resolved(){pending=false;waiting=false;}
  void newDay(){online=true;resolved();}
};
