#pragma once
// BMW Shadow 2.8.2 — LIN measurement BASELINE only, NOT an IRAM bridge fix.
// This header is loaded before bridge + OTA/networking modules. No flash writes,
// no heap usage and no logging on GPIO interrupt paths. Diagnostic values live
// only in RAM and leave the device by an existing, authorized MQTT topic.
#include <Arduino.h>
#include <esp_timer.h>
#include <PubSubClient.h>
#include <time.h>
#include "BMW_LinIram.h"

// A 'free window' here is a period with NO OBSERVED RX edges on either LIN
// segment, measured between two timestamps. It is not a guaranteed master-free
// slot and cannot prove an undetected frame was lost while interrupts stalled.
struct LinMeterState {
  volatile uint32_t carEdges=0, panelEdges=0;
  volatile uint32_t carBreaks=0, panelBreaks=0;
  volatile uint32_t lastEdgeUs=0, lastCarBreakUs=0;
  volatile uint32_t edgeGapCount=0, gapMinUs=UINT32_MAX, gapMaxUs=0;
  volatile uint64_t edgeGapSumUs=0;
  volatile uint32_t gapBins[6]={}; // [0.5,1),[1,2),[2,3),[3,5),[5,10),[10,60000] ms
  volatile uint32_t carPeriodCount=0, carPeriodMinUs=UINT32_MAX, carPeriodMaxUs=0;
  volatile uint64_t carPeriodSumUs=0;
  volatile uint32_t longPeriods=0, suspectedAbsentPolls=0;
  volatile bool flashSinceCarBreak=false;
  volatile uint32_t flashPeriodCount=0, flashPeriodMaxUs=0, flashPeriodLong=0;
  volatile uint32_t normalPeriodCount=0, normalPeriodMaxUs=0, normalPeriodLong=0;
  // Count observed intervals, not inferred lost frames. Same thresholds in both groups.
  volatile uint32_t flashGt15=0,flashGt20=0,flashGt30=0;
  volatile uint32_t normalGt15=0,normalGt20=0,normalGt30=0;
  volatile uint32_t forwardingCount=0, forwardMaxUs=0;
  volatile uint64_t forwardSumUs=0;
  volatile uint32_t forwardAbove20Us=0, forwardAbove50Us=0;
  volatile uint8_t flashDepth=0, flashLastKind=0;
  volatile uint32_t flashStartUs=0, flashLastEndUs=0;
  volatile uint32_t flashBreakDuring=0, flashOverlaps=0;
  volatile uint32_t flashCount[6]={};    // NVS, archive, OTA begin, write, end, boot
  volatile uint32_t flashMaxUs[6]={};
  volatile uint64_t flashTotalUs[6]={};
  volatile uint32_t flashOver2ms[6]={}, flashOver10ms[6]={};
  volatile uint32_t mqttPublishFail=0;
};
static DRAM_ATTR LinMeterState linMeter;
static constexpr uint32_t LIN_METER_MIN_IDLE_US=500;
// Flash categories: 0=NVS,1=archive,2=OTA_begin,3=OTA_write,4=OTA_end,5=OTA_boot.
enum LinMeterFlashKind : uint8_t { LM_NVS=0, LM_ARCHIVE=1, LM_OTA_BEGIN=2,
                                  LM_OTA_WRITE=3, LM_OTA_END=4, LM_OTA_BOOT=5 };

// This minimal ISR tap is not the IRAM optimization itself. Interrupt
// In 2.9.2 GPIO service is configured IRAM-safe; counters are retained.
static inline void IRAM_ATTR linMeterOnEdge(bool car, uint32_t nowUs) {
  if(car) ++linMeter.carEdges; else ++linMeter.panelEdges;
  uint32_t prev=linMeter.lastEdgeUs;
  linMeter.lastEdgeUs=nowUs;
  if(!prev) return;
  const uint32_t gap=nowUs-prev;
  if(gap<LIN_METER_MIN_IDLE_US || gap>60000000UL) return;
  ++linMeter.edgeGapCount;
  if(gap<linMeter.gapMinUs) linMeter.gapMinUs=gap;
  if(gap>linMeter.gapMaxUs) linMeter.gapMaxUs=gap;
  linMeter.edgeGapSumUs+=gap;
  uint8_t bin=(gap<1000)?0:(gap<2000)?1:(gap<3000)?2:
              (gap<5000)?3:(gap<10000)?4:5;
  ++linMeter.gapBins[bin];
}
static inline void IRAM_ATTR linMeterOnCarBreak(uint32_t nowUs) {
  ++linMeter.carBreaks;
  if(linMeter.flashDepth) ++linMeter.flashBreakDuring;
  const uint32_t prev=linMeter.lastCarBreakUs;
  linMeter.lastCarBreakUs=nowUs;
  const bool flashRelated=linMeter.flashSinceCarBreak || linMeter.flashDepth;
  linMeter.flashSinceCarBreak=false;
  if(!prev) return;
  const uint32_t p=nowUs-prev;
  if(p>2000000U) return; // power-off/sleep; cannot infer lost frames
  if(flashRelated){
    ++linMeter.flashPeriodCount;
    if(p>15000U)++linMeter.flashGt15;
    if(p>20000U)++linMeter.flashGt20;
    if(p>30000U)++linMeter.flashGt30;
    if(p>linMeter.flashPeriodMaxUs)linMeter.flashPeriodMaxUs=p;
    if(p>175000U)++linMeter.flashPeriodLong;
  } else {
    ++linMeter.normalPeriodCount;
    if(p>15000U)++linMeter.normalGt15;
    if(p>20000U)++linMeter.normalGt20;
    if(p>30000U)++linMeter.normalGt30;
    if(p>linMeter.normalPeriodMaxUs)linMeter.normalPeriodMaxUs=p;
    if(p>175000U)++linMeter.normalPeriodLong;
  }
  ++linMeter.carPeriodCount;
  linMeter.carPeriodSumUs+=p;
  if(p<linMeter.carPeriodMinUs) linMeter.carPeriodMinUs=p;
  if(p>linMeter.carPeriodMaxUs) linMeter.carPeriodMaxUs=p;
  // Diagnostic flags ONLY, not proven lost frames. Poll cadence may vary.
  if(p>175000U){
    ++linMeter.longPeriods;
    if(p<1000000U) linMeter.suspectedAbsentPolls+=(p+47500U)/95000U-1U;
  }
}
static inline void IRAM_ATTR linMeterOnPanelBreak(uint32_t) {
  ++linMeter.panelBreaks;
}
static inline void IRAM_ATTR linMeterOnForward(uint32_t sampledUs) {
  const uint32_t d=(uint32_t)esp_timer_get_time()-sampledUs;
  ++linMeter.forwardingCount;
  linMeter.forwardSumUs+=d;
  if(d>linMeter.forwardMaxUs) linMeter.forwardMaxUs=d;
  if(d>20) ++linMeter.forwardAbove20Us;
  if(d>50) ++linMeter.forwardAbove50Us;
}
static inline uint32_t linMeterFlashStart() {
  if(linMeter.flashDepth) ++linMeter.flashOverlaps;
  ++linMeter.flashDepth;
  linMeter.flashSinceCarBreak=true;
  linMeter.flashStartUs=(uint32_t)esp_timer_get_time();
  return linMeter.flashStartUs;
}
static inline void linMeterFlashEnd(LinMeterFlashKind kind, uint32_t startUs) {
  const uint32_t nowUs=(uint32_t)esp_timer_get_time();
  const uint32_t duration=nowUs-startUs;
  const uint8_t k=(uint8_t)kind;
  if(linMeter.flashDepth) --linMeter.flashDepth;
  linMeter.flashLastEndUs=nowUs;
  linMeter.flashLastKind=k;
  ++linMeter.flashCount[k];
  linMeter.flashTotalUs[k]+=duration;
  if(duration>linMeter.flashMaxUs[k]) linMeter.flashMaxUs[k]=duration;
  if(duration>2000) ++linMeter.flashOver2ms[k];
  if(duration>10000) ++linMeter.flashOver10ms[k];
}

static esp_err_t linMeterOtaBegin(const esp_partition_t* part, size_t size, esp_ota_handle_t *h) {
  uint32_t t=linMeterFlashStart();
  esp_err_t r=esp_ota_begin(part,size,h);
  linMeterFlashEnd(LM_OTA_BEGIN,t);
  return r;
}
static esp_err_t linMeterOtaWrite(esp_ota_handle_t h,const void* data,size_t n) {
  uint32_t t=linMeterFlashStart();
  esp_err_t r=esp_ota_write(h,data,n);
  linMeterFlashEnd(LM_OTA_WRITE,t);
  return r;
}
static esp_err_t linMeterOtaEnd(esp_ota_handle_t h) {
  uint32_t t=linMeterFlashStart();
  esp_err_t r=esp_ota_end(h);
  linMeterFlashEnd(LM_OTA_END,t);
  return r;
}
static esp_err_t linMeterOtaBoot(const esp_partition_t* part) {
  uint32_t t=linMeterFlashStart();
  esp_err_t r=esp_ota_set_boot_partition(part);
  linMeterFlashEnd(LM_OTA_BOOT,t);
  return r;
}

// Used from the low-priority network task and the local HTTP API, NOT ISR.
// Values are cumulative since boot, so logs remain comparable across versions.
static String linMeterJson(uint32_t forcedReleases, uint32_t head08,
                           uint32_t good08, uint32_t bad08, uint32_t overruns08) {
  char buf[2400];
  const uint32_t idleMin=linMeter.edgeGapCount?linMeter.gapMinUs:0;
  const uint32_t perMin=linMeter.carPeriodCount?linMeter.carPeriodMinUs:0;
  int n=snprintf(buf,sizeof(buf),
    "{\"lin_measure\":1,\"schema\":1,\"fw\":\"2.9.5\",\"phase\":\"%s\",\"iram_service\":%u,"
    "\"uptime_ms\":%lu,\"car_edges\":%lu,\"panel_edges\":%lu,\"car_breaks\":%lu,\"panel_breaks\":%lu,"
    "\"car_period_count\":%lu,\"car_period_min_us\":%lu,\"car_period_max_us\":%lu,\"car_period_mean_us\":%lu,"
    "\"suspect_long_periods\":%lu,\"suspect_absent_polls\":%lu,"
    "\"gap_count\":%lu,\"gap_min_us\":%lu,\"gap_max_us\":%lu,\"gap_mean_us\":%lu,"
    "\"gap_b_500_1k\":%lu,\"gap_b_1k_2k\":%lu,\"gap_b_2k_3k\":%lu,\"gap_b_3k_5k\":%lu,"
    "\"gap_b_5k_10k\":%lu,\"gap_b_over_10k\":%lu,"
    "\"forward_count\":%lu,\"forward_mean_us\":%lu,\"forward_max_us\":%lu,"
    "\"forward_gt20\":%lu,\"forward_gt50\":%lu,\"forced_releases\":%lu,"
    "\"pid08_headers\":%lu,\"pid08_good\":%lu,\"pid08_bad\":%lu,\"pid08_overruns\":%lu,"
    "\"flash_period_count\":%lu,\"flash_period_max_us\":%lu,\"flash_period_long\":%lu,"
    "\"normal_period_count\":%lu,\"normal_period_max_us\":%lu,\"normal_period_long\":%lu,"
    "\"flash_gt15ms\":%lu,\"flash_gt20ms\":%lu,\"flash_gt30ms\":%lu,"
    "\"normal_gt15ms\":%lu,\"normal_gt20ms\":%lu,\"normal_gt30ms\":%lu,"
    "\"flash_active\":%u,\"flash_break_during\":%lu,\"flash_overlap\":%lu,"
    "\"flash_nvs_count\":%lu,\"flash_nvs_max_us\":%lu,\"flash_nvs_total_us\":%lu,"
    "\"flash_archive_count\":%lu,\"flash_archive_max_us\":%lu,"
    "\"flash_ota_begin_count\":%lu,\"flash_ota_begin_max_us\":%lu,"
    "\"flash_ota_write_count\":%lu,\"flash_ota_write_max_us\":%lu,\"flash_ota_write_total_us\":%lu,\"flash_ota_write_gt10ms\":%lu,"
    "\"flash_ota_end_count\":%lu,\"flash_ota_end_max_us\":%lu,"
    "\"flash_ota_boot_count\":%lu,\"flash_ota_boot_max_us\":%lu,"
    "\"flash_last_kind\":%u,\"mqtt_publish_fail\":%lu}",
    linIramServiceActive?"iram_service":"iram_not_active", (unsigned)linIramServiceActive,
    (unsigned long)millis(),
    (unsigned long)linMeter.carEdges,(unsigned long)linMeter.panelEdges,
    (unsigned long)linMeter.carBreaks,(unsigned long)linMeter.panelBreaks,
    (unsigned long)linMeter.carPeriodCount,(unsigned long)perMin,
    (unsigned long)linMeter.carPeriodMaxUs,
    (unsigned long)(linMeter.carPeriodCount?linMeter.carPeriodSumUs/linMeter.carPeriodCount:0),
    (unsigned long)linMeter.longPeriods,(unsigned long)linMeter.suspectedAbsentPolls,
    (unsigned long)linMeter.edgeGapCount,(unsigned long)idleMin,
    (unsigned long)linMeter.gapMaxUs,
    (unsigned long)(linMeter.edgeGapCount?linMeter.edgeGapSumUs/linMeter.edgeGapCount:0),
    (unsigned long)linMeter.gapBins[0],(unsigned long)linMeter.gapBins[1],
    (unsigned long)linMeter.gapBins[2],(unsigned long)linMeter.gapBins[3],
    (unsigned long)linMeter.gapBins[4],(unsigned long)linMeter.gapBins[5],
    (unsigned long)linMeter.forwardingCount,
    (unsigned long)(linMeter.forwardingCount?linMeter.forwardSumUs/linMeter.forwardingCount:0),
    (unsigned long)linMeter.forwardMaxUs,(unsigned long)linMeter.forwardAbove20Us,
    (unsigned long)linMeter.forwardAbove50Us,(unsigned long)forcedReleases,
    (unsigned long)head08,(unsigned long)good08,(unsigned long)bad08,(unsigned long)overruns08,
    (unsigned long)linMeter.flashPeriodCount,(unsigned long)linMeter.flashPeriodMaxUs,(unsigned long)linMeter.flashPeriodLong,
    (unsigned long)linMeter.normalPeriodCount,(unsigned long)linMeter.normalPeriodMaxUs,(unsigned long)linMeter.normalPeriodLong,
    (unsigned long)linMeter.flashGt15,(unsigned long)linMeter.flashGt20,(unsigned long)linMeter.flashGt30,
    (unsigned long)linMeter.normalGt15,(unsigned long)linMeter.normalGt20,(unsigned long)linMeter.normalGt30,
    (unsigned)linMeter.flashDepth,(unsigned long)linMeter.flashBreakDuring,
    (unsigned long)linMeter.flashOverlaps,
    (unsigned long)linMeter.flashCount[0],(unsigned long)linMeter.flashMaxUs[0],
    (unsigned long)linMeter.flashTotalUs[0],
    (unsigned long)linMeter.flashCount[1],(unsigned long)linMeter.flashMaxUs[1],
    (unsigned long)linMeter.flashCount[2],(unsigned long)linMeter.flashMaxUs[2],
    (unsigned long)linMeter.flashCount[3],(unsigned long)linMeter.flashMaxUs[3],
    (unsigned long)linMeter.flashTotalUs[3],(unsigned long)linMeter.flashOver10ms[3],
    (unsigned long)linMeter.flashCount[4],(unsigned long)linMeter.flashMaxUs[4],
    (unsigned long)linMeter.flashCount[5],(unsigned long)linMeter.flashMaxUs[5],
    (unsigned)linMeter.flashLastKind,(unsigned long)linMeter.mqttPublishFail);
  if(n<0 || n>=(int)sizeof(buf)) return "{\"lin_measure\":1,\"error\":\"overflow\"}";
  return String(buf);
}
static void linMeterNetworkTick(PubSubClient& mqtt,uint32_t forcedReleases,
                                uint32_t head08,uint32_t good08,uint32_t bad08,uint32_t over08) {
  static uint32_t last=0;
  if(!mqtt.connected()) return;
  const uint32_t now=millis();
  if(last && (uint32_t)(now-last)<15000UL)return;
  last=now;
  // Use same topic as existing LIN status/trace; already MQTT ACL-authorized.
  const String j=linMeterJson(forcedReleases,head08,good08,bad08,over08);
  if(!mqtt.publish("bmw/esp/lin/status",j.c_str(),false)) ++linMeter.mqttPublishFail;
}
