#include "../BMW_Warmup.h"
#include "../BMW_LaunchStrategy.h"
#include <cassert>
#include <cstdio>
int main(){
 using W=BmwWarmup; W w;
 float fluid=W::trafficSportKmh(false,BmwLaunchStrategy::speedKmh(49.9f,true,3.5f));
 assert(fabsf(fluid-25.5f)<.001f);
 assert(W::trafficSportKmh(true,32)==15);
 assert(W::trafficSportKmh(false,NAN)==15);
 assert(w.observe(1,true,83,0,false,fluid)==W::EV_LAUNCH);
 assert(w.observe(2,true,83,15.22f,false,fluid)==W::EV_LAUNCH);
 assert(w.observe(3,true,83,20,false,15)==W::EV_LAUNCH); // reclassified: no drop
 assert(w.sportKmh==fluid);
 assert(w.observe(4,true,83,fluid,false,15)==W::SPORT);
 assert(w.observe(5,true,83,10,true,15)==W::SPORT);
 assert(w.observe(6,true,83,0,true,15)==W::HOLD_STOP);
 assert(w.observe(7,true,83,0,false,15)==W::EV_LAUNCH);
 assert(w.observe(8,true,83,14.99f,false,fluid)==W::EV_LAUNCH);
 assert(w.sportKmh==15);
 assert(w.observe(9,true,83,15,false,fluid)==W::SPORT);
 assert(w.observe(10,true,90,30,true,fluid)==W::NORMAL);
 assert(w.observe(11,true,85,0,false,fluid)==W::NORMAL);
 assert(w.observe(12,true,84.9f,0,false,fluid)==W::EV_LAUNCH);
 assert(w.observe(13,false,84,20,false,fluid)==W::NORMAL && w.sportKmh==15);
 assert(w.observe(14,true,84,0,false,30)==W::EV_LAUNCH && w.sportKmh==30);
 puts("PASS 2.9.35 traffic-aware WARMUP, latched launch, thermal hysteresis, invalid data");
}
