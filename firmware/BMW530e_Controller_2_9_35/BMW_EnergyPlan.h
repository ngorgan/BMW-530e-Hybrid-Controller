#pragma once
// Continuous service-day SOC target. Host-testable; no Arduino dependencies.
#include <math.h>
#include <stdint.h>
struct BmwEnergyPlan {
  static constexpr float REFERENCE_KM = 100.0f;
  static constexpr float RESERVE_SOC_PERCENT = 10.0f;
  // Conservative provisional planning ONLY while the daily key is unknown.
  // Use distance since the immutable wake checkpoint, not yesterday's budget.
  // Never mutate counters or guess the service day from this value.
  static float planningUrbanKm(bool pending,float total,double excluded,
                               float baseTotal,double baseExcluded) {
    if(!isfinite(total) || total<0 || !isfinite(excluded) || excluded<0)return 0.0f;
    if(!pending)return (float)fmax(0.0,(double)total-excluded);
    if(!isfinite(baseTotal) || baseTotal<0 || baseTotal>total ||
       !isfinite(baseExcluded) || baseExcluded<0 || baseExcluded>excluded)return 0.0f;
    return (float)fmax(0.0,fmin((double)total-excluded,
      (double)(total-baseTotal)-(excluded-baseExcluded)));
  }
  static float socTarget(float dCycleKm, float referenceKm) {
    if (!isfinite(dCycleKm) || dCycleKm < 0.0f) return 100.0f;
    if (!isfinite(referenceKm) || referenceKm < REFERENCE_KM)
      referenceKm = REFERENCE_KM;
    if (dCycleKm >= referenceKm) return RESERVE_SOC_PERCENT;
    return 100.0f - (100.0f - RESERVE_SOC_PERCENT) *
           (dCycleKm / referenceKm);
  }
  static float socTarget(float dCycleKm) {
    return socTarget(dCycleKm, REFERENCE_KM); // preserves legacy semantics
  }
};

// Shadow 2.7.27. Only the SOC REFERENCE changes, not actual distance,
// daily lifecycle, SOC reserve, energy wallet, or SPORT/COMFORT decisions.
struct BmwWeekdaySocTarget {
  static constexpr float EVENING_KM = 100.0f;
  static constexpr float MORNING_KM = 112.0f;
  // localEpoch is a *local-wall-clock synthetic epoch* constructed in
  // getDateTime(); 1970-01-01 was a Thursday. Monday=1, Sunday=7.
  static uint8_t isoWeekday(uint32_t localEpoch) {
    return (uint8_t)(((localEpoch / 86400UL + 3UL) % 7UL) + 1UL);
  }
  static float referenceKm(bool clockValid, uint8_t weekday,
                           uint8_t hour, uint8_t minute) {
    if (!clockValid || weekday < 1 || weekday > 5 || hour > 23 || minute > 59)
      return EVENING_KM;
    const uint16_t minutes = (uint16_t)hour * 60U + minute;
    if (minutes < 16U*60U) return MORNING_KM;
    if (minutes >= 18U*60U) return EVENING_KM;
    // At 16:00 -> 112; 16:10 -> 111; ...; 17:50 -> 101; 18:00 -> 100.
    return MORNING_KM - (float)((minutes - 16U*60U) / 10U);
  }
};
