#include <cassert>
#include <cmath>
#include <iostream>
#include "../BMW_LaunchStrategy.h"
static bool same(float a, float b) { return std::fabs(a-b) < 0.001f; }
int main() {
  const float sport[] = {15,17,20,25,30};
  const float ev[] = {7,9,12,15,20};
  const float hysteresis[] = {8,8,8,10,10};
  for (int i=0;i<5;i++) {
    assert(same(BmwLaunchStrategy::returnEvKmh(sport[i]),ev[i]));
    assert(same(sport[i] - BmwLaunchStrategy::returnEvKmh(sport[i]),hysteresis[i]));
    assert(ev[i]<sport[i]);
  }
  // 19:43 regression: ICE at 17 km/h may NOT return to EV at 20-25 km/h.
  assert(17.0f > BmwLaunchStrategy::returnEvKmh(17.0f));
  assert(20.7f > BmwLaunchStrategy::returnEvKmh(17.0f));
  assert(23.3f > BmwLaunchStrategy::returnEvKmh(17.0f));
  assert(same(BmwLaunchStrategy::returnEvKmh(22.5f),13.5f));
  assert(same(BmwLaunchStrategy::returnEvKmh(27.5f),17.5f));
  assert(same(BmwLaunchStrategy::returnEvKmh(42.0f),32.0f));
  assert(same(BmwLaunchStrategy::returnEvKmh(255.0f),245.0f));
  float prevEv=7;
  for (float t=15.01f;t<=30;t+=0.01f) {
    float e = BmwLaunchStrategy::returnEvKmh(t);
    assert(e>=prevEv-0.0001f);
    assert(e<t);
    prevEv=e;
  }
  std::cout<<"PASS threshold pair 8/8/8/10/10, continuous, 19:43 regression\n";
}
