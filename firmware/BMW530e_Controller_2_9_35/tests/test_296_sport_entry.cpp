#include "../BMW_SportEntry.h"
#include <cassert>
#include <cstdio>
int main(){
  BmwSportEntry t;
  // Continuous threshold crossing, including alternating acceleration/easing.
  for(unsigned i=0;i<=10;i++){
    unsigned now=1000+i*500;
    assert(t.observe(now,i%2?26:31,25,true,800));
    assert(t.ready(now,5000,false,i%2==0)==(i==10));
  }
  // Deadline even while pedal HOLD remains active.
  assert(t.ready(6000,5000,true,true));
  assert(!t.observe(6100,25,25,true,800));
  assert(!t.ready(6100,5000,true,false));
  assert(t.observe(6200,26,25,true,800));
  assert(!t.ready(6200,5000,true,true));
  assert(t.ready(6200,5000,true,false)); // preconfirmed shortcut
  assert(t.observe(6700,28,25,true,800));
  assert(!t.observe(6800,24.9,25,true,800));
  assert(t.observe(6900,30,25,true,800));
  assert(t.elapsed(6900)==0);
  assert(!t.observe(7000,30,25,false,800));
  assert(t.observe(7100,30,25,true,800));
  assert(t.observe(8100,30,25,true,800)); // unobserved gap cannot count
  assert(t.elapsed(8100)==0);
  t.reset();assert(!t.ready(9000,5000,true,false));
  assert(t.observe(0,30,25,true,800));assert(t.observe(500,30,25,true,800));
  assert(t.elapsed(500)==500);
  t.reset();assert(t.observe(0xffffff00U,30,25,true,800));
  assert(t.observe(244U,30,25,true,800));assert(t.elapsed(244U)==500);
  puts("2.9.6 SPORT entry: PASS");
}
