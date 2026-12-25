#include <cassert>
#include <cmath>
#include <cstdio>
#include "../BMW_DailyStats.h"
static bool close(double a,double b,double tol=1e-6){return std::fabs(a-b)<tol;}
int main(){
  assert(bmwHvSource(true,0,true,false)==BMW_HV_RECOVERY);
  assert(bmwHvSource(true,1550,true,true)==BMW_HV_RECOVERY);
  assert(bmwHvSource(true,1550,true,false)==BMW_HV_ICE_GENERATED);
  assert(bmwHvSource(false,1550,true,false)==BMW_HV_UNKNOWN);
  assert(bmwHvSource(true,1550,false,false)==BMW_HV_UNKNOWN);
  BmwDailyStats d; d.start(20782,0,false);
  // Engine OFF, rolling, negative power means recovery independent of slope.
  for(int i=0;i<10;++i) d.observeEnergy(1000+250*i,true,true,-7.2f,true,28.0f,true,0.0f);
  assert(d.hvRecoveryKwh>0.004);
  // ICE ON with speed stable, valid trend: assign to ICE charge estimate.
  for(int i=0;i<12;++i) d.observeEnergy(3500+250*i,true,true,-7.2f,true,30.0f,true,1500.0f);
  assert(d.hvIceChargeKwh>0.004);
  // ICE ON and slowing on a recent 1-second trend: count regeneration.
  const double beforeDecel=d.hvRecoveryKwh;
  for(int i=0;i<12;++i) d.observeEnergy(6600+250*i,true,true,-7.2f,true,35.0f-i*0.7f,true,1800.0f);
  assert(d.hvRecoveryKwh>beforeDecel);
  // Missing engine speed during HV intake is kept visible as unknown, not ICE.
  const double beforeUnknown=d.hvUnknownKwh;
  for(int i=0;i<5;++i)d.observeEnergy(9700+250*i,true,true,-7.2f,true,22.0f,false,0.0f);
  assert(d.hvUnknownKwh>beforeUnknown);
  assert(d.flags&BMW_STATS_CLASS_PARTIAL);
  assert(close(d.hvChargeDriveKwh,d.hvRecoveryKwh+d.hvIceChargeKwh+d.hvUnknownKwh));
  // Plug/stationary negative HV power is excluded entirely.
  const double total=d.hvChargeDriveKwh;
  d.observeEnergy(10950,true,true,-7.2f,true,0.0f,true,0.0f);
  assert(close(total,d.hvChargeDriveKwh));
  // Outbound power remains independent of split.
  d.observeEnergy(11200,true,true,7.2f,true,20.f,true,1800.f);
  assert(d.hvDrawKwh>0.0);
  BmwDailyRecord rec=d.snapshot(50.f,2000000);
  assert(d.append(rec));
  assert(bmwStatsArchiveValid(d.history));
  BmwEnergy18Archive old={};
  old.magic=BMW_STATS_MAGIC;old.version=2;old.count=1;old.serial=4;
  old.days[0].dayKey=20781;old.days[0].distanceKm=90.f;
  old.days[0].hvDrawKwh=9.f;old.days[0].hvChargeDriveKwh=2.5f;
  old.check=bmwStatsChecksum(old);
  assert(bmwEnergy18ArchiveValid(old));
  BmwStatsArchive migrated={};
  bmwMigrateEnergy18Archive(old,migrated);
  assert(bmwStatsArchiveValid(migrated));
  assert(close(migrated.days[0].hvUnknownKwh,2.5));
  assert(std::isnan(migrated.days[0].hvRecoveryKwh));
  assert(std::isnan(migrated.days[0].hvIceChargeKwh));
  assert(migrated.days[0].flags&BMW_STATS_CLASS_PARTIAL);
  puts("PASS 2.7.19 EV, ICE deceleration, ICE steady, unknown and NVS v2 migration");
}
