#include "../BMW_Warmup.h"
#include <cassert>
#include <cstdio>
int main(){
 using W=BmwWarmup; W w;
 assert(w.observe(1000,true,45,0,false)==W::EV_LAUNCH);
 assert(w.active && w.launch);
 assert(w.observe(2000,true,45,14.9f,false)==W::EV_LAUNCH);
 assert(w.observe(2100,true,45,15,false)==W::SPORT);
 assert(w.observe(2200,true,45,10,false)==W::SPORT); // not a new launch
 assert(w.observe(2300,true,45,8,true)==W::SPORT);
 assert(w.observe(2400,true,45,0,true)==W::HOLD_STOP && w.holdStop);
 assert(w.observe(100000,true,45,0,true)==W::HOLD_STOP); // no 90s override
 assert(w.observe(101000,true,45,0,false)==W::EV_LAUNCH);
 assert(w.observe(102000,true,45,5,false)==W::EV_LAUNCH);
 assert(w.observe(103000,true,45,8,true)==W::SPORT); // BMW starts independently
 assert(w.observe(104000,true,85,5,false)==W::SPORT);
 assert(w.observe(900000,true,89.9f,30,true)==W::SPORT); // no 10-minute cap
 assert(w.observe(901000,true,90,30,true)==W::NORMAL && !w.armed);
 assert(w.observe(902000,true,85,30,true)==W::NORMAL);
 assert(w.observe(903000,true,84.9f,30,true)==W::SPORT);
 assert(w.observe(904000,false,60,30,true)==W::NORMAL && !w.active && w.armed);
 assert(w.observe(905000,true,NAN,30,true)==W::NORMAL);
 assert(w.observe(906000,true,255,30,true)==W::NORMAL);
 assert(w.observe(907000,true,87,30,true)==W::SPORT);
 w.reset();assert(w.observe(1,true,87,0,false)==W::EV_LAUNCH); // initial inside band
 w.reset();assert(w.observe(1,true,91,0,false)==W::NORMAL);
 w.reset();assert(w.observe(1,true,40,8,false)==W::SPORT); // boot moving, no known stop
 w.reset();assert(w.observe(1,true,40,0,true)==W::HOLD_STOP);
 assert(w.observe(2,true,40,5,true)==W::SPORT);
 puts("PASS 2.9.28 warmup hysteresis, launch-only EV, stationary hold, stale signals");
}
