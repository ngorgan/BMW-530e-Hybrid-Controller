#include <cassert>
#include <cstdint>
#include "../BMW_GpsStopScheduler.h"
int main() {
  BmwGpsStopScheduler s;
  // No CAN => never query.
  assert(!s.readyForQuery(100000,true,false));
  s.observeSpeedRaw(200,100); assert(!s.readyForQuery(9000,true,false));
  // First true zero; two seconds and a fresh zero required.
  s.observeSpeedRaw(0,1000);
  assert(s.zeroEverSeen && s.stopsObserved==1);
  assert(!s.readyForQuery(2999,true,false));
  assert(!s.readyForQuery(3000,false,false));
  assert(!s.readyForQuery(3000,true,true));
  assert(s.readyForQuery(3000,true,false));
  s.markQueried(); assert(s.queries==1);
  assert(!s.readyForQuery(120000,true,false)); // no repeated read while stationary
  s.observeSpeedRaw(0,120100);
  assert(s.stopsObserved==1 && !s.readyForQuery(130000,true,false));
  // A real movement and a second real stop re-arm.
  s.observeSpeedRaw(64,130000);
  assert(!s.readyForQuery(140000,true,false));
  s.observeSpeedRaw(0,140000);
  assert(s.stopsObserved==2 && !s.readyForQuery(140001,true,false));
  assert(s.readyForQuery(142000,true,false));
  s.markQueried(); assert(s.queries==2);
  // Failure still disarms this stop; next stop works.
  assert(!s.readyForQuery(149000,true,false));
  s.observeSpeedRaw(100,155000);
  s.observeSpeedRaw(0,160000);
  assert(s.readyForQuery(162000,true,false));
  s.markQueried(); assert(s.queries==3);
  // millis() wrap-safe 2-second calculation.
  BmwGpsStopScheduler wrap;
  wrap.observeSpeedRaw(0,0xFFFFFF00UL);
  assert(!wrap.readyForQuery(0x00000500UL,true,false));
  assert(wrap.readyForQuery(0x00000700UL,true,false));
  return 0;
}
