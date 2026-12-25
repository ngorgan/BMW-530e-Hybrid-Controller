// Host-side deterministic tests for 2.7.4 daily wake/pause calculation.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include "../BMW_DailyPause.h"

static constexpr uint32_t H=3600UL;
static constexpr uint32_t D=86400UL;
static bool newCycle(uint32_t wakeEpoch, uint32_t pauseSec,
                     int32_t previousServiceDay){
  int32_t serviceDay=(int32_t)((wakeEpoch-3*H)/D);
  uint32_t localHour=(wakeEpoch%D)/H;
  return wakeEpoch>=3*H && localHour>=3 &&
         pauseSec>=3*H && serviceDay!=previousServiceDay;
}
int main(){
  // Monday 07:00: real time arrived after 75 seconds on an ESP that
  // was UNPOWERED overnight. Old firmware captured pause=0 at CAN wake.
  uint32_t mon0700=20500*D + 7*H;
  uint32_t gotClock=mon0700+75;
  uint32_t wake=bmwWakeEpochAtFirstClock(gotClock,1000,76000);
  assert(wake==mon0700);
  uint32_t previousEvening=mon0700-10*H;
  uint32_t pause=bmwPauseFromPersistedEpochs(wake,0,previousEvening);
  assert(pause==10*H);
  assert(newCycle(wake,pause,(int32_t)((previousEvening-3*H)/D)));
  // When an exact NVS sleep checkpoint exists, prefer it.
  assert(bmwPauseFromPersistedEpochs(wake,mon0700-9*H,previousEvening)==9*H);
  // Same-day reboot after 20 minutes cannot trigger new daily reset.
  assert(!newCycle(wake+20*60,20*60,(int32_t)((wake-3*H)/D)));
  // A merely 2h59m pause is not enough.
  assert(!newCycle(wake,3*H-60,(int32_t)(((wake-D)-3*H)/D)));
  // The driver actually woke at 02:58, but valid time arrived after 03:00.
  uint32_t earlyWake=20500*D+2*H+58*60;
  wake=bmwWakeEpochAtFirstClock(earlyWake+180,1000,181000);
  assert(wake==earlyWake);
  assert(!newCycle(wake,9*H,(int32_t)(((earlyWake-D)-3*H)/D)));
  // No trustworthy persistent timestamp: no fabricated overnight pause.
  assert(bmwPauseFromPersistedEpochs(mon0700,0,0)==0);
  // millis() wrap-around is correctly handled within 49 days.
  assert(bmwWakeEpochAtFirstClock(mon0700+10,0xfffffff0U,9984U)==mon0700);
  puts("PASS daily reset: overnight power-off, late clock, 03:00 boundary, no double reset");
}
