#include <cassert>
#include <cmath>
#include <cstdio>
#include "../BMW_DailyPause.h"
#include "../BMW_GpsStopScheduler.h"
int main(){
 constexpr uint32_t D=86400U,H=3600U; const int32_t yesterday=20793;
 const uint32_t wake=20794U*D+12*H+35*60;
 const uint32_t sleep=20793U*D+19*H;
 const uint32_t firstClock=wake+360;
 assert(bmwWakeEpochAtFirstClock(firstClock,1000,361000)==wake);
 assert(bmwPauseFromPersistedEpochs(wake,sleep,sleep)==17*H+35*60);
 assert(bmwDailyResetAllowed(wake,yesterday,17*H,3,3*H,false));
 assert(bmwDailyResetAllowed(20794U*D+3*H,yesterday,3*H,3,3*H,false));
 assert(bmwDailyResetAllowed(20794U*D+4*H,yesterday,8*H,3,3*H,false));
 assert(!bmwDailyResetAllowed(20794U*D+2*H+59*60,yesterday,8*H,3,3*H,false));
 assert(!bmwDailyResetAllowed(wake,yesterday,3*H-1,3,3*H,false));
 assert(!bmwDailyResetAllowed(wake,20794,8*H,3,3*H,false));
 assert(!bmwDailyResetAllowed(wake,20795,8*H,3,3*H,false));
 assert(!bmwDailyResetAllowed(wake,yesterday,0,3,3*H,false));
 // 1 December, prior service day is 30 November.
 assert(!bmwDailyResetAllowed(20788U*D+2*H+59*60,20787,8*H,3,3*H,false));
 assert(bmwDailyResetAllowed(20788U*D+3*H,20787,8*H,3,3*H,false));
 assert(std::fabs(bmwDayDelta(51.450f,46.578f)-4.872f)<0.001f);
 assert(bmwDayDelta(4010400U,3346300U)==664100U);
 assert(bmwDayDelta(100U,200U)==0U);
 BmwGpsStopScheduler g; g.observeSpeedRaw(0,1000);
 assert(g.readyForQuery(3000,true,false,true)); g.markQueried(3000);
 assert(!g.readyForQuery(12999,true,false,true));
 assert(!g.readyForQuery(13000,true,false,false));
 assert(!g.readyForQuery(13000,false,false,true));
 assert(!g.readyForQuery(13000,true,true,true));
 assert(g.readyForQuery(13000,true,false,true));g.markQueried(13000);
 g.observeSpeedRaw(64,13001); assert(!g.readyForQuery(23000,true,false,true));
 puts("PASS 2.9.17: wake/pause boundary, one-off subtraction, retry guards");
}
