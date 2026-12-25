#include <cassert>
#include <cmath>
#include <iostream>
#include "../BMW_SocReserve.h"
static bool near(float a,float b){return std::fabs(a-b)<0.01f;}
int main(){
  // No unnecessary cap until battery lags 5 percentage points.
  assert(near(BmwSocReserve::maxSportKmh(3),60));
  assert(near(BmwSocReserve::maxSportKmh(-5),60));
  assert(near(BmwSocReserve::maxSportKmh(-7.5f),42.5f));
  assert(near(BmwSocReserve::maxSportKmh(-8),39));
  assert(near(BmwSocReserve::maxSportKmh(-9),32));
  assert(near(BmwSocReserve::maxSportKmh(-10),25));
  assert(near(BmwSocReserve::maxSportKmh(-15),25));
  assert(near(BmwSocReserve::maxSportKmh(-100),25));
  assert(near(BmwSocReserve::maxSportKmh(NAN),25));
  assert(BmwSocReserve::allowDemandBonus(0));
  assert(BmwSocReserve::allowDemandBonus(5));
  assert(!BmwSocReserve::allowDemandBonus(-0.1f));
  assert(!BmwSocReserve::allowDemandBonus(-15));
  // Examples from 24 Nov: with a -14pp deficit and SOC correction -12,
  // a FLUID base 42-12 is capped to 25. Demand bonus remains zero.
  const float afterCorrections=42.f-12.f;
  assert(near(fminf(afterCorrections,BmwSocReserve::maxSportKmh(-14)),25));
  std::cout<<"PASS SOC reserve ramp, deficit bonus suppression, hard floor\n";
}
