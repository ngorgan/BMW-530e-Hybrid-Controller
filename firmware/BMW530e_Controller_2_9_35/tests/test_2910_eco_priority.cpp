#include "../BMW_EcoPriority.h"
#include <cassert>
#include <cstdio>
int main(){
  BmwEcoPriority e; BmwLinModeFeedback f;
  f.observe(0x63,100);f.observe(0x63,200);
  e.activate(BmwEcoPriority::PID49,200,0,f);
  assert(!e.active() && e.activations==0);
  e.activate(BmwEcoPriority::MQTT,300,0,f);
  assert(!e.active() && e.activations==0);
  e.activate(BmwEcoPriority::PHYSICAL,400,4,f);
  assert(e.active() && e.triggerMode==0x63 && e.triggerD2==4);
  f.observe(0x43,500);f.observe(0x43,600);
  e.activate(BmwEcoPriority::PID49,700,0,f);
  e.activate(BmwEcoPriority::MQTT,800,0,f);
  assert(e.active() && e.source==BmwEcoPriority::PHYSICAL);
  e.release(BmwEcoPriority::VERIFIED_DRIVER);assert(!e.active());
  e.activate(BmwEcoPriority::PHYSICAL,900,4,f);
  e.release(BmwEcoPriority::SESSION_END);
  assert(!e.active() && e.lastRelease==BmwEcoPriority::SESSION_END);
  e.release(BmwEcoPriority::SESSION_END);assert(e.releases==2);
  puts("2.9.10 ECO only physical; release on confirmed driver or session end OK");
}
