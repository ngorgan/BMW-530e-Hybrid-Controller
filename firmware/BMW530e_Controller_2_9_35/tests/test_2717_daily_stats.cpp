#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "../BMW_DailyStats.h"
int main() {
  BmwDailyStats ds;
  assert(ds.archivedCount()==0);
  assert(bmwStatsArchiveValid(ds.history));
  ds.start(20261125, 0.0f, false);
  // First sample establishes monotonic baseline; stops never count.
  ds.observe(1000,true,true,0);
  ds.observe(2000,true,true,30);
  ds.observe(3000,true,true,40);
  ds.observe(4000,true,true,0);
  ds.observe(5000,true,true,20);
  auto r=ds.snapshot(0.04f,10000);
  assert(r.movingMs == 3000);
  assert(std::fabs(r.movingAvgKmh()-48.0f)<0.0001f);
  assert(std::fabs(r.fuelL100()-25.f)<0.01f);
  ds.observe(12000,true,true,40); // >2s gap may be an interrupted CAN task
  assert(ds.movingMs==3000);
  assert(ds.flags&BMW_STATS_CAN_GAPS);
  ds.observe(13000,true,false,40); // no fresh CAN
  assert(ds.movingMs==3000);
  ds.observe(14000,false,true,40); // asleep / charging
  assert(ds.movingMs==3000);
  ds.observe(15000,true,true,30);
  assert(ds.movingMs==4000);
  r=ds.snapshot(10.f, 2500000);
  assert(ds.append(r));
  assert(ds.archivedCount()==1);
  assert(ds.append(r)); // idempotent
  assert(ds.archivedCount()==1);
  assert(bmwStatsArchiveValid(ds.history));
  BmwStatsArchive tampered=ds.history;
  tampered.days[0].fuelUl++;
  assert(!bmwStatsArchiveValid(tampered));
  ds.start(20261126,0.f,false);
  ds.observe(16000,true,true,0);  // baseline
  ds.observe(17000,true,true,30);
  assert(ds.movingMs==1000);
  // Migration in the middle of an existing workday: only observed distance
  // is paired with observed moving time; rest of cycle is retained as total.
  ds.start(20261127,28.0f,true);
  ds.observe(18000,true,true,0);
  ds.observe(19000,true,true,36);
  r=ds.snapshot(28.01f,500000);
  assert(r.flags&BMW_STATS_PARTIAL);
  assert(std::fabs(r.measuredMovingKm-0.01f)<0.0001f);
  assert(r.distanceKm>28.0f);
  assert(r.movingAvgKmh()>35.0f && r.movingAvgKmh()<37.0f);
  // 45 archived days is a hard cap: no unacknowledged overwrite.
  BmwDailyStats full;
  for(int i=0;i<BMW_STATS_MAX_DAYS;i++) {
    BmwDailyRecord rr = {}; rr.dayKey=20261001+i;
    rr.distanceKm=100.0f; rr.measuredMovingKm=100.0f;
    rr.movingMs=14400000;
    assert(full.append(rr));
  }
  assert(full.full());
  BmwDailyRecord extra = {}; extra.dayKey=20261201;
  assert(!full.append(extra));
  assert(full.archivedCount()==BMW_STATS_MAX_DAYS);
  assert(bmwStatsArchiveValid(full.history));
  // Only one moving average, NOT an average including parked time.
  auto avg=full.history.days[0].movingAvgKmh();
  assert(std::fabs(avg - 25.0f)<0.01f);
  std::puts("PASS test_2717_daily_stats");
}
