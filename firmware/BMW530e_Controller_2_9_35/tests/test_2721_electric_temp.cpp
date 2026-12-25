#include <cassert>
#include <cmath>
#include <cstdio>
#include "../BMW_DailyStats.h"
static bool eq(double x,double y,double eps=1e-7){return std::fabs(x-y)<=eps;}
int main(){
  BmwDailyStats s;
  s.start(20782,0.0f,false);
  // 4 kW for exactly one second in each of moving / parked / speed unknown.
  s.observeEnergy(1000,true,true,4.f,true,15.f,true,0);
  s.observeEnergy(2000,true,true,4.f,true,15.f,true,0);
  s.observeEnergy(3000,true,true,4.f,true,0.f,true,0);
  s.observeEnergy(4000,true,true,4.f,false,0.f,true,0);
  assert(eq(s.hvDrawKwh,4.0/1200));
  assert(eq(s.hvDrawMovingKwh,4.0/3600));
  assert(eq(s.hvDrawStoppedKwh,4.0/3600));
  assert(eq(s.hvDrawUnknownKwh,4.0/3600));
  assert(eq(s.hvDrawKwh,s.hvDrawMovingKwh+s.hvDrawStoppedKwh+s.hvDrawUnknownKwh));
  assert(s.flags&BMW_STATS_DRAW_PARTIAL);
  s.observeAmbient(1000,true,true,5.f);
  s.observeAmbient(2000,true,true,5.f);
  s.observeAmbient(3000,true,true,15.f);
  auto rec=s.snapshot(1.0f,5000);
  assert(eq(rec.ambientMeanC,10.0));
  assert(rec.ambientObservedMs==2000);
  assert(eq(rec.electricGrossKwh100(),rec.hvDrawKwh*100));
  assert(s.append(rec));assert(bmwStatsArchiveValid(s.history));
  // Prior 2.7.20 record preserves its gross HV total, but does NOT fabricate a temperature.
  BmwEnergy19Archive old{};old.magic=BMW_STATS_MAGIC;old.version=3;
  old.count=1;old.serial=8;old.days[0].dayKey=20781;
  old.days[0].distanceKm=30;old.days[0].hvDrawKwh=6;
  old.days[0].hvRecoveryKwh=0.9f;
  old.check=bmwStatsChecksum(old);
  assert(bmwEnergy19ArchiveValid(old));
  BmwStatsArchive converted{};bmwMigrateEnergy19Archive(old,converted);
  assert(bmwStatsArchiveValid(converted));
  assert(eq(converted.days[0].hvDrawUnknownKwh,6));
  assert(std::isnan(converted.days[0].ambientMeanC));
  assert(eq(converted.days[0].electricGrossKwh100(),20.0));
  assert(converted.days[0].flags&BMW_STATS_TEMP_PARTIAL);
  puts("PASS Shadow 2.7.21 moving/stopped/unknown electric, kWh/100, weighted temp, NVS v3 migration");
}
