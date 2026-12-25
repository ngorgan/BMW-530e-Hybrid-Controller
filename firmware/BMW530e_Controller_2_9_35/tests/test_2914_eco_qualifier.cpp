#include "../BMW_EcoPriority.h"
#include <cassert>
#include <cstdio>
int main(){
  BmwEcoPhysicalQualifier q;
  assert(!q.observe(1,100,BMW_LIN08_ECO_A)); // pre-wake held button
  assert(!q.observe(2,180,BMW_LIN08_ECO_B));
  assert(!q.observe(3,260,0));
  assert(!q.observe(4,340,BMW_LIN08_ECO_A));
  assert(!q.observe(5,420,0)); // isolated sample
  assert(!q.observe(6,500,BMW_LIN08_ECO_A));
  assert(q.observe(7,580,BMW_LIN08_ECO_B));
  q.reset();
  assert(!q.observe(10,1000,0));
  assert(!q.observe(11,1080,BMW_LIN08_ECO_A));
  assert(!q.observe(13,1160,BMW_LIN08_ECO_B)); // skipped serial
  q.reset();
  assert(!q.observe(20,2000,0));
  assert(!q.observe(21,2080,BMW_LIN08_ECO_A));
  assert(!q.observe(22,2300,BMW_LIN08_ECO_B)); // timing gap
  q.reset();
  assert(!q.observe(30,3000,0));
  assert(!q.observe(31,3080,BMW_LIN08_ECO_A));
  assert(!q.observe(32,3160,BMW_LIN08_SPORT_A));
  assert(!q.observe(33,3240,BMW_LIN08_ECO_B));
  // uint32 rollover for serial and time.
  q.reset();
  assert(!q.observe(UINT32_MAX-1,UINT32_MAX-100,0));
  assert(!q.observe(UINT32_MAX,UINT32_MAX-20,BMW_LIN08_ECO_A));
  assert(q.observe(0,59,BMW_LIN08_ECO_B));
  puts("2.9.14 ECO qualification: neutral, adjacent frames, gaps, sleep reset OK");
}
