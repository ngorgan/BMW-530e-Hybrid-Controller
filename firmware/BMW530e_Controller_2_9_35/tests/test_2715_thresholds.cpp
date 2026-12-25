#include <cassert>
#include <cmath>
#include <iostream>
#include "../BMW_SportThreshold.h"
#include "../BMW_EnergyPlan.h"
#include "../BMW_SocReserve.h"
static bool near(float a,float b,float tol=0.03f){return fabsf(a-b)<tol;}
int main(){
  // User-requested maxima: >10 C ->35, <=10 C ->32; invalid air ->32.
  assert(near(BmwSportThreshold::normalCapKmh(10,true,12),35));
  assert(near(BmwSportThreshold::normalCapKmh(10,true,10),32));
  assert(near(BmwSportThreshold::normalCapKmh(10,true,4),32));
  assert(near(BmwSportThreshold::normalCapKmh(10,false,NAN),32));
  assert(near(BmwSportThreshold::normalCapKmh(0,true,15),25));
  assert(near(BmwSportThreshold::normalCapKmh(0,true,4),22));
  assert(near(BmwSportThreshold::normalCapKmh(-8,true,4),17));
  assert(near(BmwSportThreshold::normalCapKmh(-8,true,15),20));
  // 25 Nov 13:05, 84% SOC over 9.3 km: target91.63%, deficit7.63pp.
  const float target=BmwEnergyPlan::socTarget(9.3f);
  const float cap=BmwSportThreshold::normalCapKmh(84-target,true,4);
  assert(near(target,91.63f));assert(near(cap,17));
  assert(near(BmwLaunchStrategy::returnEvKmh(cap),9));
  // End of long cold day: 13% SOC at 94 km must not get 37..45 km/h.
  const float capLong=BmwSportThreshold::normalCapKmh(
      13-BmwEnergyPlan::socTarget(94),true,3.5f);
  assert(capLong>=17&&capLong<23);
  assert(capLong<BmwSocReserve::absoluteSportCapKmh(13,true,3.5f));
  // Cold on-target => no huge 17 ->37 jump.
  assert(near(BmwSportThreshold::normalCapKmh(0,true,3.5f),22));
  // Anchors remain monotone with the SOC surplus inside each temperature band.
  for(float temp:{-12.0f,-5.0f,4.0f,10.0f,10.1f,20.0f}){
    float prev=0;
    for(float d=-30;d<=20;d+=0.1f){
      float v=BmwSportThreshold::normalCapKmh(d,true,temp);
      assert(v>=15&&v<=(temp>10?35:32));
      assert(v+0.01f>=prev);prev=v;
    }
  }
  // Same five-second normal preconfirmation helper as EV START.
  BmwLaunchIntent intent;
  intent.observe(true,1000);assert(!intent.confirmed(5900,5000));
  assert(intent.confirmed(6000,5000));
  intent.reset();assert(!intent.confirmed(7000,5000));
  std::cout<<"PASS 2.7.15 coherent normal 35/32 caps and 17..25 under-plan thresholds\n";
}
