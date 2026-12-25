#include "../BMW_ThresholdLatch.h"
#include <cassert>
#include <cmath>
#include <cstdio>

static bool near(float a, float b){return fabsf(a-b)<0.001f;}
int main(){
  BmwThresholdLatch p;
  // 22:18 urban sequence: decelerating, the wallet drops 30 -> 15.
  // No stop, no real ICE change: the threshold must NOT trigger SPORT.
  assert(p.observe(29.99f,19.99f,true,17.4f,false,true,false));
  assert(near(p.sportKmh,29.99f));
  assert(!p.pending());
  const float speeds[]={17.0f,15.0f,17.7f,19.6f,20.4f,23.3f,26.1f};
  for(float speed : speeds){
    assert(!p.observe(15.0f,7.0f,true,speed,false,true,false));
    assert(near(p.sportKmh,29.99f));
    assert(near(p.evKmh,19.99f));
    assert(speed<p.sportKmh); // no ordinary SPORT confirmation can start
  }
  assert(p.pending());
  assert(p.lastCause==BmwThresholdLatch::INITIAL);
  // A new plan during the SAME uninterrupted EV stretch never re-arms it.
  assert(!p.observe(23.0f,13.0f,true,43.0f,false,true,false));
  assert(near(p.sportKmh,29.99f));
  // Merely changing the algorithm's requested LIN mode is NOT an event here;
  // a complete physical RPM change is the event. Without that, still frozen.
  assert(!p.observe(16.0f,8.0f,true,27.0f,false,true,false));
  assert(near(p.sportKmh,29.99f));
  // A genuine STOP (existing 0.5 km/h + 2 s test by caller) refreshes both.
  assert(p.observe(15.0f,7.0f,true,0.0f,true,true,false));
  assert(near(p.sportKmh,15.0f) && near(p.evKmh,7.0f));
  assert(p.lastCause==BmwThresholdLatch::STOP);
  assert(!p.pending());
  // While stopped, preserve the most recent SOC correction for the next launch.
  assert(p.observe(20.0f,12.0f,true,0.0f,true,true,false));
  assert(near(p.sportKmh,20.0f));
  // No false STOP flag accepted above 0.5 km/h.
  assert(!p.observe(18.0f,10.0f,true,10.0f,true,true,false));
  assert(near(p.sportKmh,20.0f));
  // An actual RPM edge is the second permitted refresh event.
  assert(p.observe(24.0f,14.0f,true,35.0f,false,true,true));
  assert(near(p.sportKmh,24.0f));
  assert(p.lastCause==BmwThresholdLatch::ICE_EDGE);
  assert(!p.observe(12.0f,4.0f,true,33.0f,false,true,true));
  assert(near(p.sportKmh,24.0f));
  // CAN RPM signal temporarily expires. The first renewed sample must NOT
  // invent a real ON/OFF transition from a stale old value.
  assert(!p.observe(12.0f,4.0f,true,33.0f,false,false,false));
  assert(!p.observe(12.0f,4.0f,true,33.0f,false,true,false));
  assert(near(p.sportKmh,24.0f));
  // After resynchronization, observe a real second transition.
  assert(p.observe(19.0f,11.0f,true,22.0f,false,true,true));
  assert(near(p.sportKmh,19.0f));
  // No changes on missing speed; session/wake invokes explicit reset().
  assert(!p.observe(17.0f,9.0f,false,NAN,false,true,false));
  assert(near(p.sportKmh,19.0f));
  p.reset();
  assert(!p.valid && !p.rpmKnown && !p.pending());
  assert(p.observe(31.0f,21.0f,true,0.0f,true,true,false));
  assert(near(p.sportKmh,31.0f));
  std::puts("2.7.33 threshold latch / 22:18 replay: PASS");
}
