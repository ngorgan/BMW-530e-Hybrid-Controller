#include <cassert>
#include <cmath>
#include <cstdio>
#include "../BMW_DailyStats.h"
int main() {
  BmwDailyStats ds;
  assert(bmwStatsArchiveValid(ds.history));
  ds.start(20782,0.0f,false);
  ds.observeEnergy(1000,true,true,3.6f,true,20.0f,true,0.f); // baseline
  ds.observeEnergy(2000,true,true,3.6f,true,20.0f,true,0.f); // 1 Wh out
  ds.observeEnergy(3000,true,true,-7.2f,true,15.0f,true,0.f); // 2 Wh charge
  ds.observeEnergy(4000,true,true,-7.2f,true,0.0f,true,0.f); // external/stationary: ignored
  ds.observeEnergy(5000,true,true,3.6f,true,0.0f,true,0.f); // parked HVAC: 1 Wh out
  assert(std::fabs(ds.hvDrawKwh-0.002f)<1e-6f);
  assert(std::fabs(ds.hvChargeDriveKwh-0.002f)<1e-6f);
  ds.observeEnergy(6000,false,true,-20.f,true,0.0f,true,0.f); // sleep/plug ignored
  assert(std::fabs(ds.hvChargeDriveKwh-0.002f)<1e-6f);
  ds.observeEnergy(7000,true,false,0.f,true,20.f,true,0.f); // missing CAN
  assert(ds.flags & BMW_STATS_HV_GAPS);
  ds.observeEnergy(8000,true,true,-4.0f,false,NAN,true,0.f); // unknown drive state
  assert(std::fabs(ds.hvChargeDriveKwh-0.002f)<1e-6f);
  ds.observeEnergy(14000,true,true,20.f,true,30.f,true,0.f); // delayed loop, no 6 s estimate
  assert(std::fabs(ds.hvDrawKwh-0.002f)<1e-6f);
  auto rec=ds.snapshot(12.f,1000000);
  assert(ds.append(rec));
  assert(bmwStatsArchiveValid(ds.history));
  BmwStatsArchive altered=ds.history;
  altered.days[0].hvDrawKwh += 0.01f;
  assert(!bmwStatsArchiveValid(altered));
  ds.start(20783,0.f,false);
  assert(ds.hvDrawKwh==0 && ds.hvChargeDriveKwh==0);
  // Migrate old archive without fabricating historical zero-energy days.
  BmwLegacyStatsArchive old = {};
  old.magic=BMW_STATS_MAGIC;old.version=1;old.serial=35;old.count=2;
  old.days[0].dayKey=20780;old.days[0].distanceKm=99.8f;
  old.days[1].dayKey=20781;old.days[1].fuelUl=7500000;
  old.check=bmwStatsChecksum(old);
  assert(bmwLegacyArchiveValid(old));
  BmwStatsArchive upgraded={};
  bmwMigrateLegacyArchive(old,upgraded);
  assert(bmwStatsArchiveValid(upgraded));
  assert(upgraded.count==2 && upgraded.days[0].distanceKm>99.7f);
  assert(upgraded.days[0].flags & BMW_STATS_ENERGY_PARTIAL);
  assert(std::isnan(upgraded.days[0].hvDrawKwh));
  assert(std::isnan(upgraded.days[1].hvChargeDriveKwh));
  puts("PASS 2.7.18 integration, CAN gaps, external charge exclusion, legacy migration");
}
