#include "../BMW_EvTransition.h"
#include <cassert>
#include <cstdio>
int main(){
  BmwEvPreparation p;
  assert(p.observe(1000,8,9,17,true,false,true,false));
  assert(p.observe(2000,5,9,17,true,false,true,false));
  assert(p.elapsed==1000);
  assert(!p.observe(2500,6,9,17,true,true,false,false));
  assert(p.paused && p.elapsed==1000);
  assert(!p.observe(3000,10,9,17,true,true,false,false));
  assert(!p.observe(3500,12,9,17,true,false,true,false));
  assert(p.elapsed==1000);
  assert(p.observe(4000,8,9,17,true,false,true,false));
  assert(p.elapsed==1000 && p.interrupted);
  assert(p.observe(5000,5,9,17,true,false,true,false));
  assert(p.elapsed==2000);
  assert(!p.observe(5500,17,9,17,true,true,false,false));
  assert(!p.active && p.elapsed==0);
  assert(!p.observe(6000,7,9,17,true,true,false,false)); // cannot begin while rising
  assert(p.observe(6500,7,9,17,true,false,false,false));
  assert(p.observe(8500,7,9,17,true,false,false,false)); // gap: starts new episode
  assert(p.elapsed==0);
  assert(!p.observe(9000,7,9,17,false,false,false,false));
  assert(!p.active);
  assert(p.observe(9500,0,9,17,true,false,false,true));
  assert(p.observe(10000,0,9,17,true,false,false,true));
  assert(p.elapsed==500);
  BmwEvMotion m;
  m.observe(1000,4,true,false);
  m.observe(1300,3,true,false);assert(m.falling && !m.rising);
  m.observe(1600,4,true,false);assert(m.rising && !m.confirmed(1600));
  m.observe(1900,5,true,false);assert(!m.confirmed(1900));
  m.observe(2200,7,true,false);assert(m.confirmed(2200));
  m.observe(2500,6,true,false);assert(!m.confirmed(2500));
  m.observe(2800,0,false,true);assert(!m.valid && !m.rising);
  m.observe(3000,3,true,true);assert(m.rising);
  m.observe(3300,4,true,true);m.observe(3600,5,true,true);assert(m.confirmed(3600));
  BmwEvConfirmation c;
  c.confirmedComfort(1000,true,true);assert(c.state==BmwEvConfirmation::WAIT_EV);
  c.observe(true,true,true,false);assert(c.state==BmwEvConfirmation::RETURN_SPORT);
  c.observe(true,true,false,false);assert(c.state==BmwEvConfirmation::WAIT_EV);
  c.observe(true,true,true,false);c.observe(true,true,false,true);assert(c.state==BmwEvConfirmation::RETURN_SPORT);
  c.observe(true,false,true,false);assert(c.state==BmwEvConfirmation::IDLE);
  c.confirmedComfort(1000,true,false);assert(c.state==BmwEvConfirmation::IDLE);
  c.confirmedComfort(1000,false,true);assert(c.state==BmwEvConfirmation::IDLE);
  c.confirmedComfort(1000,true,true);c.observe(false,true,true,false);assert(c.state==BmwEvConfirmation::IDLE);
  BmwEvAfterReturn g;g.arm();
  assert(!g.observe(true,false,false,false)); // no inherited deceleration
  assert(!g.observe(true,true,false,false));
  assert(g.observe(true,false,true,false));
  assert(g.observe(true,false,false,false));
  assert(!g.observe(true,true,false,false)); // new acceleration before V_EV
  assert(g.observe(true,false,true,false));
  assert(g.observe(true,true,false,true)); // keep pending timer, which pauses
  assert(!g.observe(false,false,false,true));
  g.reset();assert(g.observe(true,false,false,false));
  puts("PASS 2.9.5 EV preparation, acceleration, confirm/abort and invalid inputs");
}
