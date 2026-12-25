#include "../BMW_DriverHandoff.h"
#include <cassert>
#include <cstdio>
int main(){
  using D=BmwDriverHandoff;
  D d; BmwLinModeFeedback f;
  auto feed=[&](uint32_t t,uint8_t mode,bool good=true){f.observe(mode,t);return d.tick(t,f,good);};
  f.observe(0x43,100);f.observe(0x43,200);
  d.press(0x23,210);
  for(uint32_t t=310;t<=4310;t+=100)assert(!feed(t,0x43));
  assert(d.active()); // held: no timeout
  d.neutral(4320,f);
  for(uint32_t t=4420;t<7320;t+=100)assert(!feed(t,0x43));
  assert(d.remaining(7220)==100);
  assert(feed(7320,0x43));assert(!d.active()&&d.outcome==D::TIMEOUT&&d.completed==0);
  // Feedback missing: do not hand authority back using stale reports.
  d.press(0x23,8000);d.neutral(8010,f);
  assert(!d.tick(12000,f,true));assert(d.active());
  assert(!feed(12100,0x43));assert(feed(12200,0x43));assert(d.outcome==D::TIMEOUT);
  // Unhealthy CAN/LIN: fresh neutral and new post-release reports required.
  d.press(0x23,13000);d.neutral(13010,f);assert(!feed(14000,0x43,false));
  assert(!feed(18000,0x43));assert(!d.released&&d.active());
  d.neutral(18010,f);assert(!feed(18110,0x43));assert(!feed(18210,0x43));
  for(uint32_t t=18310;t<21010;t+=100)assert(!feed(t,0x43));
  assert(feed(21010,0x43));assert(d.outcome==D::TIMEOUT);
  // Positive confirmation before the deadline retains full 3s stabilization.
  d.press(0x23,22000);d.neutral(22010,f);
  for(uint32_t t=22110;t<24810;t+=100)assert(!feed(t,0x43));
  assert(!feed(24810,0x23));assert(!feed(24910,0x23));
  assert(d.state==D::STABILIZE);
  for(uint32_t t=25010;t<27910;t+=100)assert(!feed(t,0x23));
  assert(feed(27910,0x23));assert(d.outcome==D::VERIFIED&&d.completed==1);
  // New physical command supersedes prior wait, restarts clock on release.
  d.press(0x23,28000);d.neutral(28010,f);assert(!feed(29510,0x43));
  d.press(0x43,30000);d.neutral(30010,f);assert(!feed(30110,0x23));assert(!feed(30210,0x23));
  for(uint32_t t=30310;t<33010;t+=100)assert(!feed(t,0x23));
  assert(feed(33010,0x23));assert(d.outcome==D::TIMEOUT&&d.completed==1);
  // Wrap-safe millis counter.
  d.clear();f=BmwLinModeFeedback();f.observe(0x43,0xfffffb00U);f.observe(0x43,0xfffffb64U);
  d.press(0x23,0xfffffb70U);d.neutral(0xfffffb80U,f);
  for(uint32_t i=100;i<3000;i+=100)assert(!feed(0xfffffb80U+i,0x43));
  assert(feed(0xfffffb80U+3000U,0x43));assert(d.outcome==D::TIMEOUT);
  puts("PASS handoff timeout: hold, mismatch, stale data, recovery, confirmation, new press, wrap");
}
