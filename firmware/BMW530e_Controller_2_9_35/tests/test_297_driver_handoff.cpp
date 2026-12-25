#include "../BMW_DriverHandoff.h"
#include <cassert>
#include <cstdio>
static void sample(BmwDriverHandoff& d,BmwLinModeFeedback& f,uint8_t mode,uint32_t now,bool healthy=true){f.observe(mode,now);assert(!d.tick(now,f,healthy));}
int main(){
  BmwDriverHandoff d; BmwLinModeFeedback f;
  f.observe(0x63,100);f.observe(0x63,200);
  d.press(0x23,210);assert(d.active());
  sample(d,f,0x23,310);sample(d,f,0x23,410); // held, no confirmation
  d.neutral(420,f);assert(d.state==BmwDriverHandoff::WAIT_CONFIRM);
  sample(d,f,0x23,520);sample(d,f,0x23,620);assert(d.state==BmwDriverHandoff::STABILIZE);
  for(uint32_t t=720;t<3620;t+=100)sample(d,f,0x23,t);
  f.observe(0x23,3620);assert(d.tick(3620,f,true));assert(!d.active());assert(d.completed==1);
  // Old feedback of the requested family, even if fresh, cannot confirm.
  d.press(0x23,3700);d.neutral(3710,f);assert(!d.tick(3710,f,true));
  sample(d,f,0x23,3810);assert(d.state==BmwDriverHandoff::WAIT_CONFIRM);
  sample(d,f,0x23,3910);assert(d.state==BmwDriverHandoff::STABILIZE);
  // New physical request wins; no replay of the preceding SPORT.
  d.press(0x43,4000);d.neutral(4010,f);
  for(uint32_t t=4110;t<5010;t+=100)sample(d,f,0x23,t);
  assert(d.state==BmwDriverHandoff::WAIT_CONFIRM);
  sample(d,f,0x43,5010);sample(d,f,0x43,5110);assert(d.state==BmwDriverHandoff::STABILIZE);
  // A feedback gap or contrary mode invalidates the stability window.
  assert(!d.tick(6400,f,true));assert(d.state==BmwDriverHandoff::WAIT_CONFIRM);
  sample(d,f,0x43,6500);sample(d,f,0x43,6600);assert(d.state==BmwDriverHandoff::STABILIZE);
  sample(d,f,0x63,6700);assert(d.state==BmwDriverHandoff::WAIT_CONFIRM);
  sample(d,f,0x43,6800);sample(d,f,0x43,6900);
  // Physical LIN unhealthy: require fresh neutral and new PID49.
  assert(!d.tick(7000,f,false));assert(!d.released);
  d.neutral(7100,f);sample(d,f,0x43,7200);sample(d,f,0x43,7300);
  assert(d.state==BmwDriverHandoff::STABILIZE);
  d.press(0x43,7400);assert(!d.released);
  d.clear();assert(!d.active()); // ECO physical replaces outstanding handoff
  d.press(0,7500);d.neutral(7501,f);sample(d,f,0x43,7600);sample(d,f,0x43,7700);
  assert(d.active() && d.state==BmwDriverHandoff::WAIT_CONFIRM);
  puts("driver handoff scenarios OK");
}
