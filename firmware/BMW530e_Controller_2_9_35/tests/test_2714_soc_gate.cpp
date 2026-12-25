#include <cassert>
#include <cmath>
#include <cstdio>
#include "../BMW_LowSocGate.h"
int main() {
  BmwLowSocGate g;
  g.observe(false,0); assert(!g.initialized && !g.inhibited);
  g.observe(true,12); assert(g.initialized && !g.inhibited);
  g.observe(true,5.5f); assert(!g.inhibited);
  g.observe(true,5.0f); assert(g.inhibited);
  g.observe(true,6.9f); assert(g.inhibited);
  g.observe(false,99); assert(g.inhibited);
  g.observe(true,NAN); assert(g.inhibited);
  g.observe(true,8.0f); assert(!g.inhibited);
  g.observe(true,7.0f); assert(!g.inhibited);
  g.observe(true,4.0f); assert(g.inhibited);
  BmwLowSocGate restarted;
  restarted.observe(true,7.0f); assert(restarted.inhibited);
  restarted.observe(true,8.0f); assert(!restarted.inhibited);
  puts("PASS 2.7.14: AUTO LIN 5%/8% hysteresis + recovery after boot");
}
