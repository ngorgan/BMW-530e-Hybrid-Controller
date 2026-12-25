#include <cassert>
#include "../BMW_SocStability.h"
#include "../BMW_LowSocGate.h"
int main(){
  BmwSocStability s; BmwLowSocGate gate;
  auto obs=[&](uint8_t v,uint32_t t){bool ok=s.observe(v,t);gate.observe(ok,s.accepted/2.0f);return ok;};
  // Initial wake: 0% for 1s then 100%. Never accept false zero.
  assert(!obs(0,100));assert(!obs(0,600));assert(!obs(200,1100));
  assert(!obs(200,2100));assert(!obs(200,3100));assert(!obs(200,4100));
  assert(obs(200,5100));assert(s.accepted==200 && !gate.inhibited && s.rejectedZeroWindows==1);
  // Normal 0.5% changes are immediate; sporadic bad reading invalidates.
  assert(obs(199,6100));assert(obs(198,7100));assert(!obs(0,8100));
  assert(!gate.inhibited && s.accepted==198 && !s.valid);
  assert(!obs(198,9100));assert(!obs(198,11100));assert(obs(197,13100));
  assert(s.rejectedZeroWindows==2 && !gate.inhibited);
  // Three-second zero glitch, then a different real value. No low latch.
  assert(!obs(0,14100));assert(!obs(0,15100));assert(!obs(0,16100));assert(!obs(0,17100));
  assert(!obs(15,17200));assert(!obs(15,19200));assert(obs(15,21200));
  assert(!gate.inhibited && s.accepted==15);
  // Real low SOC, including zero, is accepted after qualification. Ordinary
  // 0.5% changes preserve the original 5/8 hysteresis.
  assert(!obs(10,22200));assert(!obs(10,24200));assert(obs(10,26200));assert(gate.inhibited);
  assert(obs(11,27200));assert(obs(12,28200));assert(obs(13,29200));assert(obs(14,30200));
  assert(obs(15,31200));assert(gate.inhibited);assert(obs(16,32200));assert(!gate.inhibited);
  assert(!obs(0,33200));assert(!obs(0,35200));assert(obs(0,37200));assert(gate.inhibited);
  // Genuine 0 at boot is not blacklisted.
  BmwSocStability z;assert(!z.observe(0,100));assert(!z.observe(0,2100));assert(z.observe(0,4100));
  // No qualification from time passing alone or a burst of queued frames.
  BmwSocStability b;for(int i=0;i<100;i++)assert(!b.observe(80,100));
  b.expire(4200);assert(!b.valid);assert(!b.observe(80,6200));assert(!b.observe(80,8200));assert(b.observe(80,10200));
  b.expire(15201);assert(!b.valid && b.gaps==2);
  // Never join candidates across the low/restart thresholds or invalid raw.
  assert(!b.observe(10,16000));assert(!b.observe(11,18000));assert(!b.observe(10,20000));
  assert(!b.observe(255,22000));assert(b.invalidRaw==1 && !b.valid);
  assert(!b.observe(16,23000));assert(!b.observe(15,25000));assert(!b.observe(16,27000));
  // Sleep reset, timestamp wrap, latest real sample rather than an average.
  z.invalidate();assert(!z.observe(80,5100));assert(!z.observe(80,7100));assert(z.observe(81,9100));
  BmwSocStability w;assert(!w.observe(80,UINT32_MAX-1999));assert(!w.observe(81,0));assert(w.observe(82,2000));assert(w.accepted==82);
}
