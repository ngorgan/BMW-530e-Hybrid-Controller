#include <cassert>
#include <cmath>
#include <iostream>
#include "../BMW_EnergyPlan.h"
#include "../BMW_SocReserve.h"
static bool near(float a,float b,float eps=0.005f){return std::fabs(a-b)<eps;}
int main(){
  assert(near(BmwEnergyPlan::socTarget(0),100));
  assert(near(BmwEnergyPlan::socTarget(20),82));
  assert(near(BmwEnergyPlan::socTarget(94),15.4));
  assert(near(BmwEnergyPlan::socTarget(99.999f),10.0009f));
  assert(near(BmwEnergyPlan::socTarget(100),10));
  assert(near(BmwEnergyPlan::socTarget(100.001f),10));
  assert(near(BmwEnergyPlan::socTarget(120),10));
  assert(near(BmwEnergyPlan::socTarget(200),10));
  assert(near(BmwEnergyPlan::socTarget(300),10));
  assert(near(BmwEnergyPlan::socTarget(NAN),100));
  // A partial charge does not move the target; eSoc changes with real SOC.
  float target=BmwEnergyPlan::socTarget(120);
  assert(near(13-target,3));
  assert(near(43-target,33));
  // 24 Nov screenshot: 13% SOC, 3.5 C, must be <28 km/h, not 44.9.
  float cap=BmwSocReserve::absoluteSportCapKmh(13,true,3.5);
  assert(cap>=27 && cap<28);
  assert(near(BmwSocReserve::absoluteSportCapKmh(13,true,0),27));
  assert(near(BmwSocReserve::absoluteSportCapKmh(13,true,15),30));
  assert(near(BmwSocReserve::absoluteSportCapKmh(13,false,NAN),30));
  assert(near(BmwSocReserve::absoluteSportCapKmh(80,true,0),35));
  assert(near(BmwSocReserve::absoluteSportCapKmh(80,true,16),45));
  assert(BmwSocReserve::absoluteSportCapKmh(30,true,3.5f)<35);
  // When the old eSoc cap is stricter (-10pp), it still wins.
  assert(near(fminf(BmwSocReserve::absoluteSportCapKmh(13,true,3.5f),
                    BmwSocReserve::maxSportKmh(-12)),25));
  // Non-synthetic monotonicity across ambient/temp/SOC anchors.
  float previous=0;
  for(float soc=0;soc<=100;soc+=0.5f) {
    float cur=BmwSocReserve::absoluteSportCapKmh(soc,true,3.5f);
    assert(cur+0.001f>=previous); previous=cur;
    assert(cur>=25 && cur<=45);
  }
  for(float temp=-15;temp<=30;temp+=0.25f) {
    assert(BmwSocReserve::absoluteSportCapKmh(13,true,temp)>=27);
    assert(BmwSocReserve::absoluteSportCapKmh(13,true,temp)<=30);
  }
  std::cout << "PASS continuous SOC 0..300km, partial charge, cold absolute-SOC cap\n";
}
