#pragma once
// BMW530e Shadow 2.7.21: passive daily engineering and thermal totals.
// Positive HV power = battery energy OUT; negative power while driving = energy IN.
// HV source split is an estimate from RPM + experimental 0x0A5 torque, speed fallback.
// Wall charging is excluded from the 'in-motion energy in' counter.
// No CAN polling, no LIN commands and no OTA changes.
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <string.h>
#include <limits.h>
#include "BMW_HvChargeSplit.h"

static constexpr uint32_t BMW_STATS_MAGIC = 0x44535917UL;
static constexpr uint16_t BMW_STATS_VERSION = 4;
static constexpr uint16_t BMW_STATS_MAX_DAYS = 45;
static constexpr float BMW_STATS_MOVING_MIN_KMH = 0.5f;
static constexpr uint32_t BMW_STATS_MAX_TICK_MS = 2000UL;
static constexpr float BMW_STATS_MAX_HV_KW = 175.0f;

// flags: moving partial, speed CAN gaps, energy partial, HV CAN gaps.
enum BmwStatsFlags : uint8_t {
  BMW_STATS_PARTIAL = 1, BMW_STATS_CAN_GAPS = 2,
  BMW_STATS_ENERGY_PARTIAL = 4, BMW_STATS_HV_GAPS = 8,
  BMW_STATS_CLASS_PARTIAL = 16, BMW_STATS_DRAW_PARTIAL = 32,
  BMW_STATS_TEMP_PARTIAL = 64
};

struct BmwDailyRecord {
  int32_t dayKey;
  float distanceKm;          // odometer-corrected D_cycle
  float measuredMovingKm;    // distance observed with movement timer
  uint32_t movingMs;
  uint32_t fuelUl;
  uint8_t flags;
  uint8_t spare[3];
  float hvDrawKwh;          // positive HV power integrated while vehicle awake
  float hvChargeDriveKwh;   // measured total negative HV power in motion
  float hvRecoveryKwh;      // estimated recovery with ICE off or speed falling
  float hvIceChargeKwh;     // estimated ICE-generated while speed not falling
  float hvUnknownKwh;       // missing RPM/trend + unclassified historical energy
  float hvDrawMovingKwh;    // gross HV discharge with speed >0.5 km/h (includes auxiliaries)
  float hvDrawStoppedKwh;   // gross HV discharge with valid speed <=0.5 km/h
  float hvDrawUnknownKwh;   // no fresh valid speed OR earlier software
  float ambientMeanC;      // exterior CAN 0x2CA, awake time weighted; NAN if unavailable
  uint32_t ambientObservedMs;

  float movingAvgKmh() const {
    return movingMs >= 1000 && isfinite(measuredMovingKm) && measuredMovingKm >= 0.0f
      ? (float)((double)measuredMovingKm * 3600000.0 / (double)movingMs) : NAN;
  }
  float electricGrossKwh100() const {
    return isfinite(hvDrawKwh) && isfinite(distanceKm) && distanceKm > 0.02f
      ? (float)((double)hvDrawKwh * 100.0 / (double)distanceKm) : NAN;
  }
  float fuelL100() const {
    return isfinite(distanceKm) && distanceKm > 0.02f
      ? (float)((double)fuelUl / 10000.0 / (double)distanceKm) : NAN;
  }
};

struct BmwStatsArchive {
  uint32_t magic;
  uint16_t version;
  uint16_t count;
  uint32_t serial;
  BmwDailyRecord days[BMW_STATS_MAX_DAYS];
  uint32_t check;
};

// 2.7.19/2.7.20 v3 on-flash archive; migrate all recorded energy without
// fabricating the new motion/stationary breakdown or historical temperature.
struct BmwEnergy19DailyRecord {
  int32_t dayKey;
  float distanceKm, measuredMovingKm;
  uint32_t movingMs, fuelUl;
  uint8_t flags, spare[3];
  float hvDrawKwh, hvChargeDriveKwh;
  float hvRecoveryKwh, hvIceChargeKwh, hvUnknownKwh;
};
struct BmwEnergy19Archive {
  uint32_t magic;
  uint16_t version, count;
  uint32_t serial;
  BmwEnergy19DailyRecord days[BMW_STATS_MAX_DAYS];
  uint32_t check;
};
// 2.7.18 on-flash archive: preserve and migrate without fabricating split.
struct BmwEnergy18DailyRecord {
  int32_t dayKey;
  float distanceKm, measuredMovingKm;
  uint32_t movingMs, fuelUl;
  uint8_t flags, spare[3];
  float hvDrawKwh, hvChargeDriveKwh;
};
struct BmwEnergy18Archive {
  uint32_t magic;
  uint16_t version, count;
  uint32_t serial;
  BmwEnergy18DailyRecord days[BMW_STATS_MAX_DAYS];
  uint32_t check;
};

// The on-flash 2.7.17 archive format is kept here ONLY for non-destructive
// migration. It remains in ds_a/ds_b; 2.7.18 writes ds2_a/ds2_b.
struct BmwLegacyDailyRecord {
  int32_t dayKey;
  float distanceKm;
  float measuredMovingKm;
  uint32_t movingMs;
  uint32_t fuelUl;
  uint8_t flags;
  uint8_t spare[3];
};
struct BmwLegacyStatsArchive {
  uint32_t magic;
  uint16_t version;
  uint16_t count;
  uint32_t serial;
  BmwLegacyDailyRecord days[BMW_STATS_MAX_DAYS];
  uint32_t check;
};

template<class T> static inline uint32_t bmwStatsChecksum(const T& a) {
  const uint8_t *p = (const uint8_t*)&a;
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < offsetof(T,check); ++i) {
    h ^= p[i]; h *= 16777619UL;
  }
  return h;
}
static inline uint32_t bmwStatsCheck(const BmwStatsArchive& a) {
  return bmwStatsChecksum(a);
}
static inline bool bmwStatsArchiveValid(const BmwStatsArchive& a) {
  return a.magic == BMW_STATS_MAGIC && a.version == BMW_STATS_VERSION &&
    a.count <= BMW_STATS_MAX_DAYS && a.check == bmwStatsCheck(a);
}
static inline bool bmwEnergy19ArchiveValid(const BmwEnergy19Archive& a) {
  return a.magic == BMW_STATS_MAGIC && a.version == 3 &&
    a.count <= BMW_STATS_MAX_DAYS && a.check == bmwStatsChecksum(a);
}
static inline void bmwMigrateEnergy19Archive(const BmwEnergy19Archive &old,
                                             BmwStatsArchive &out) {
  memset(&out,0,sizeof(out));
  out.magic=BMW_STATS_MAGIC;out.version=BMW_STATS_VERSION;
  out.count=old.count;out.serial=old.serial;
  for(uint16_t i=0;i<old.count;++i) {
    const BmwEnergy19DailyRecord &s=old.days[i];
    BmwDailyRecord &r=out.days[i];
    r.dayKey=s.dayKey;r.distanceKm=s.distanceKm;
    r.measuredMovingKm=s.measuredMovingKm;r.movingMs=s.movingMs;
    r.fuelUl=s.fuelUl;r.flags=s.flags | BMW_STATS_DRAW_PARTIAL | BMW_STATS_TEMP_PARTIAL;
    r.hvDrawKwh=s.hvDrawKwh;r.hvChargeDriveKwh=s.hvChargeDriveKwh;
    r.hvRecoveryKwh=s.hvRecoveryKwh;r.hvIceChargeKwh=s.hvIceChargeKwh;
    r.hvUnknownKwh=s.hvUnknownKwh;
    r.hvDrawMovingKwh=NAN;r.hvDrawStoppedKwh=NAN;
    r.hvDrawUnknownKwh=isfinite(s.hvDrawKwh)?s.hvDrawKwh:NAN;
    r.ambientMeanC=NAN;r.ambientObservedMs=0;
  }
  out.check=bmwStatsCheck(out);
}

static inline bool bmwEnergy18ArchiveValid(const BmwEnergy18Archive& a) {
  return a.magic == BMW_STATS_MAGIC && a.version == 2 &&
    a.count <= BMW_STATS_MAX_DAYS && a.check == bmwStatsChecksum(a);
}
static inline void bmwMigrateEnergy18Archive(const BmwEnergy18Archive &old,
                                            BmwStatsArchive &out) {
  memset(&out,0,sizeof(out));
  out.magic=BMW_STATS_MAGIC;out.version=BMW_STATS_VERSION;
  out.count=old.count;out.serial=old.serial;
  for(uint16_t i=0;i<old.count;++i) {
    const BmwEnergy18DailyRecord &s=old.days[i];
    BmwDailyRecord &r=out.days[i];
    r.dayKey=s.dayKey;r.distanceKm=s.distanceKm;
    r.measuredMovingKm=s.measuredMovingKm;r.movingMs=s.movingMs;
    r.fuelUl=s.fuelUl;r.flags=s.flags | BMW_STATS_CLASS_PARTIAL | BMW_STATS_DRAW_PARTIAL | BMW_STATS_TEMP_PARTIAL;
    r.hvDrawKwh=s.hvDrawKwh;r.hvChargeDriveKwh=s.hvChargeDriveKwh;
    r.hvRecoveryKwh=NAN;r.hvIceChargeKwh=NAN;
    r.hvUnknownKwh=isfinite(s.hvChargeDriveKwh)?s.hvChargeDriveKwh:NAN;
    r.hvDrawMovingKwh=NAN;r.hvDrawStoppedKwh=NAN;
    r.hvDrawUnknownKwh=isfinite(s.hvDrawKwh)?s.hvDrawKwh:NAN;
    r.ambientMeanC=NAN;r.ambientObservedMs=0;
  }
  out.check=bmwStatsCheck(out);
}
static inline bool bmwLegacyArchiveValid(const BmwLegacyStatsArchive& a) {
  return a.magic == BMW_STATS_MAGIC && a.version == 1 &&
    a.count <= BMW_STATS_MAX_DAYS && a.check == bmwStatsChecksum(a);
}
static inline void bmwMigrateLegacyArchive(const BmwLegacyStatsArchive &old,
                                          BmwStatsArchive &out) {
  memset(&out, 0, sizeof(out));
  out.magic = BMW_STATS_MAGIC;
  out.version = BMW_STATS_VERSION;
  out.count = old.count;
  out.serial = old.serial;
  for(uint16_t i=0; i<old.count; ++i) {
    const BmwLegacyDailyRecord &s=old.days[i];
    BmwDailyRecord &r=out.days[i];
    r.dayKey=s.dayKey; r.distanceKm=s.distanceKm;
    r.measuredMovingKm=s.measuredMovingKm; r.movingMs=s.movingMs;
    r.fuelUl=s.fuelUl; r.flags=s.flags | BMW_STATS_ENERGY_PARTIAL | BMW_STATS_DRAW_PARTIAL | BMW_STATS_TEMP_PARTIAL;
    r.hvDrawKwh=NAN; r.hvChargeDriveKwh=NAN;
    r.hvRecoveryKwh=NAN;r.hvIceChargeKwh=NAN;r.hvUnknownKwh=NAN;
    r.flags |= BMW_STATS_CLASS_PARTIAL;
    r.hvDrawMovingKwh=NAN;r.hvDrawStoppedKwh=NAN;r.hvDrawUnknownKwh=NAN;
    r.ambientMeanC=NAN;r.ambientObservedMs=0;
  }
  out.check=bmwStatsCheck(out);
}

struct BmwDailyStats {
  BmwStatsArchive history;
  int32_t currentKey = INT32_MIN;
  uint32_t movingMs = 0;
  float baselineKm = 0.0f;
  uint8_t flags = 0;
  uint32_t lastTickMs = 0;
  // Double precision prevents loss of tiny ~2 ms integration increments
  // once the daily totals rise above tens of kWh. Archive remains float.
  double hvDrawKwh = 0.0;
  double hvChargeDriveKwh = 0.0;
  double hvRecoveryKwh = 0.0;
  double hvIceChargeKwh = 0.0;
  double hvUnknownKwh = 0.0;
  double hvDrawMovingKwh=0.0, hvDrawStoppedKwh=0.0, hvDrawUnknownKwh=0.0;
  double ambientWeightedCMs=0.0;
  uint32_t ambientObservedMs=0, lastAmbientTickMs=0, missingAmbientMs=0;
  BmwHvDecelObserver hvSpeedTrend;
  int8_t lastTorqueSide = 0;  // RAM-only previous sign for exact zero torque
  uint32_t lastEnergyTickMs = 0;

  BmwDailyStats() { resetArchive(); }
  void resetArchive() {
    memset(&history, 0, sizeof(history));
    history.magic = BMW_STATS_MAGIC;
    history.version = BMW_STATS_VERSION;
    history.check = bmwStatsCheck(history);
  }
  void start(int32_t key, float currentDistanceKm, bool partial) {
    currentKey = key;
    movingMs = 0;
    baselineKm = (isfinite(currentDistanceKm) && currentDistanceKm > 0.0f)
      ? currentDistanceKm : 0.0f;
    flags = partial ? (BMW_STATS_PARTIAL | BMW_STATS_ENERGY_PARTIAL) : 0;
    lastTickMs = 0;
    hvDrawKwh=hvChargeDriveKwh=hvRecoveryKwh=hvIceChargeKwh=hvUnknownKwh=0.0;
    hvDrawMovingKwh=hvDrawStoppedKwh=hvDrawUnknownKwh=0.0;
    ambientWeightedCMs=0.0;ambientObservedMs=0;lastAmbientTickMs=0;missingAmbientMs=0;
    hvSpeedTrend.reset();
    lastTorqueSide = 0;
    lastEnergyTickMs = 0;
  }
  void observe(uint32_t now, bool awake, bool freshSpeed, float speedKmh) {
    if (lastTickMs == 0) { lastTickMs = now ? now : 1U; return; }
    const uint32_t elapsed = now - lastTickMs;
    lastTickMs = now;
    if (currentKey == INT32_MIN || !awake || !freshSpeed ||
        !isfinite(speedKmh) || elapsed > BMW_STATS_MAX_TICK_MS) {
      if (currentKey != INT32_MIN && awake && (!freshSpeed || elapsed > BMW_STATS_MAX_TICK_MS))
        flags |= BMW_STATS_CAN_GAPS;
      return;
    }
    if (speedKmh > BMW_STATS_MOVING_MIN_KMH) {
      const uint64_t x = (uint64_t)movingMs + (uint64_t)elapsed;
      movingMs = x > UINT32_MAX ? UINT32_MAX : (uint32_t)x;
    }
  }
  void observeEnergy(uint32_t now, bool awake, bool freshHv, float hvKw,
                     bool freshSpeed, float speedKmh,
                     bool freshRpm, float rpm,
                     bool freshGearboxTorque=false, float gearboxTorqueNm=NAN) {
    const bool speedOk=awake && freshSpeed && isfinite(speedKmh) && speedKmh>=0.0f;
    hvSpeedTrend.observe(now,speedOk,speedKmh);
    // Observe the sign on EVERY sample (also during HV discharge), so a
    // later zero-torque HV-charge sample remembers which side it came from.
    // Ignore torque while the vehicle is asleep; ICE OFF resets the side.
    if (!awake) lastTorqueSide = 0;
    else bmwRememberTorqueSide(lastTorqueSide,freshRpm,rpm,
                               freshGearboxTorque,gearboxTorqueNm);
    if (lastEnergyTickMs == 0) { lastEnergyTickMs = now ? now : 1U; return; }
    const uint32_t dt = now - lastEnergyTickMs;
    lastEnergyTickMs = now;
    if (currentKey == INT32_MIN || !awake) return;
    if (dt > BMW_STATS_MAX_TICK_MS || !freshHv || !isfinite(hvKw) ||
        fabsf(hvKw) > BMW_STATS_MAX_HV_KW) {
      flags |= BMW_STATS_HV_GAPS;
      return;
    }
    const double kwh = (double)hvKw * ((double)dt / 3600000.0);
    if (kwh >= 0.0) {
      hvDrawKwh += kwh; // includes HVAC when awake but stopped
      if (!speedOk) { hvDrawUnknownKwh += kwh; flags |= BMW_STATS_DRAW_PARTIAL; }
      else if (speedKmh > BMW_STATS_MOVING_MIN_KMH) hvDrawMovingKwh += kwh;
      else hvDrawStoppedKwh += kwh;
      // Invariant: HV draw gross = moving + stopped + unknown.
    } else if (speedOk && speedKmh > BMW_STATS_MOVING_MIN_KMH) {
      const double inbound = -kwh;
      hvChargeDriveKwh += inbound;
      bool known=false;
      const bool falling=hvSpeedTrend.decreasing(now,speedKmh,known);
      const BmwHvChargeSource kind=bmwHvSourceWithTorque(
        freshRpm,rpm,freshGearboxTorque,gearboxTorqueNm,known,falling,
        lastTorqueSide);
      if(kind==BMW_HV_RECOVERY) hvRecoveryKwh += inbound;
      else if(kind==BMW_HV_ICE_GENERATED) hvIceChargeKwh += inbound;
      else {hvUnknownKwh += inbound;flags |= BMW_STATS_CLASS_PARTIAL;}
      // Invariant: total HV charge in motion = recovery + ICE + unknown.
    } else if (!speedOk) {
      flags |= BMW_STATS_HV_GAPS; // cannot distinguish wall charge from drive
    }
  }
  void observeAmbient(uint32_t now, bool awake, bool freshTemp, float tempC) {
    if (!lastAmbientTickMs) {lastAmbientTickMs=now?now:1;return;}
    const uint32_t dt=now-lastAmbientTickMs;
    lastAmbientTickMs=now;
    if (currentKey==INT32_MIN || !awake) return;
    if (dt>BMW_STATS_MAX_TICK_MS || !freshTemp || !isfinite(tempC) ||
        tempC < -45.0f || tempC > 65.0f) {
      // Allow the first CAN ambient frame to arrive after vehicle wake.
      // Gaps >10s of actual awake time make the daily mean incomplete.
      missingAmbientMs += dt > BMW_STATS_MAX_TICK_MS ? 0 : dt;
      if(missingAmbientMs>=10000UL || dt>BMW_STATS_MAX_TICK_MS)
        flags|=BMW_STATS_TEMP_PARTIAL;
      return;
    }
    const uint64_t next=(uint64_t)ambientObservedMs+(uint64_t)dt;
    if(next>UINT32_MAX) {flags|=BMW_STATS_TEMP_PARTIAL;return;}
    ambientObservedMs=(uint32_t)next;
    ambientWeightedCMs+=(double)tempC*(double)dt;
  }
  BmwDailyRecord snapshot(float dCycle, uint32_t fuelUl) const {
    BmwDailyRecord r = {};
    r.dayKey = currentKey;
    r.distanceKm = (isfinite(dCycle) && dCycle > 0.0f) ? dCycle : 0.0f;
    r.measuredMovingKm = fmaxf(0.0f, r.distanceKm - baselineKm);
    r.movingMs = movingMs;
    r.fuelUl = fuelUl;
    r.flags = flags;
    r.hvDrawKwh = hvDrawKwh;
    r.hvChargeDriveKwh = hvChargeDriveKwh;
    r.hvRecoveryKwh = hvRecoveryKwh;
    r.hvIceChargeKwh = hvIceChargeKwh;
    r.hvUnknownKwh = hvUnknownKwh;
    r.hvDrawMovingKwh=hvDrawMovingKwh;
    r.hvDrawStoppedKwh=hvDrawStoppedKwh;
    r.hvDrawUnknownKwh=hvDrawUnknownKwh;
    r.ambientMeanC=ambientObservedMs ? (float)(ambientWeightedCMs/(double)ambientObservedMs):NAN;
    r.ambientObservedMs=ambientObservedMs;
    return r;
  }
  bool append(const BmwDailyRecord& r) {
    if (r.dayKey == INT32_MIN || !isfinite(r.distanceKm)) return false;
    for (uint16_t i=0;i<history.count;++i) {
      if (history.days[i].dayKey == r.dayKey) {
        history.days[i] = r;
        history.serial++;
        history.check = bmwStatsCheck(history);
        return true;
      }
    }
    if (history.count >= BMW_STATS_MAX_DAYS) return false;
    history.days[history.count++] = r;
    history.serial++;
    history.check = bmwStatsCheck(history);
    return true;
  }
  uint16_t archivedCount() const { return history.count; }
  bool full() const { return history.count >= BMW_STATS_MAX_DAYS; }
};
