#include "../BMW_LinRecoveryGate.h"
#include "../BMW_LowSocGate.h"
#include <cassert>
#include <cstdint>

int main() {
  // LOW_SOC output gate is unchanged: inhibit <=5, release at >=8.
  BmwLowSocGate soc;
  soc.observe(true, 4.5f); assert(soc.inhibited);
  soc.observe(true, 7.5f); assert(soc.inhibited);
  soc.observe(true, 8.0f); assert(!soc.inhibited);
  // On LOW_SOC release: three *continuous* seconds of healthy CAN+LIN.
  BmwLinRecoveryGate g;
  g.startLowSocExit(); assert(g.active && !g.faultRecovery);
  assert(!g.tick(1000, true));
  assert(!g.tick(3999, true));
  assert(g.tick(4000, true));
  assert(!g.active);
  // A fault never latches recovery permanently and does not permit immediate retry.
  g.startFault(7000);
  assert(g.faultRecovery && g.active && g.faultCount==1);
  assert(g.requiredStableMs==3000);
  assert(!g.tick(7000, true));
  assert(!g.tick(8000, false)); // communications dropped; restart stabilization
  assert(!g.tick(9000, true));
  assert(!g.tick(11999, true));
  assert(g.tick(12000, true));
  // Another fault within a minute needs six seconds of continuous health.
  g.startFault(12500);
  assert(g.faultCount==2 && g.requiredStableMs==6000);
  assert(!g.tick(12500, true));
  assert(!g.tick(18499, true));
  assert(g.tick(18500, true));
  // Repeated faults: max 24s; old fault outside 60s restarts at 3s.
  g.startFault(20000); assert(g.requiredStableMs==12000);
  g.startFault(30000); assert(g.requiredStableMs==24000);
  g.startFault(35000); assert(g.requiredStableMs==24000);
  g.startFault(96000); assert(g.requiredStableMs==3000);
  // Correct even across millis() wrap-around.
  g.reset();
  g.startLowSocExit();
  assert(!g.tick(UINT32_MAX-1000, true));
  assert(!g.tick(1998, true));
  assert(g.tick(1999, true));
  // Re-entering from LOW_SOC does not reuse an old fault backoff.
  g.startFault(100000); assert(g.requiredStableMs==3000);
  g.startLowSocExit(); assert(!g.faultRecovery && g.requiredStableMs==3000);
  return 0;
}
