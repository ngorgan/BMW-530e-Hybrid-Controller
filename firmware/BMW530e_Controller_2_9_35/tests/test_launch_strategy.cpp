#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include "../BMW_LaunchStrategy.h"
static bool eq(float a,float b){return std::fabs(a-b)<0.0001f;}
int main(){
  // On-target and deficit: baseline is now 20 km/h, not 25.
  assert(eq(BmwLaunchStrategy::speedKmh(-65,false,NAN),20));
  assert(eq(BmwLaunchStrategy::speedKmh(-5,false,NAN),20));
  assert(eq(BmwLaunchStrategy::speedKmh(0,false,NAN),20));
  assert(eq(BmwLaunchStrategy::speedKmh(2.5f,false,NAN),25));
  assert(eq(BmwLaunchStrategy::speedKmh(5,false,NAN),30));
  assert(eq(BmwLaunchStrategy::speedKmh(25,false,NAN),30));
  assert(eq(BmwLaunchStrategy::speedKmh(NAN,false,NAN),20));
  // Temperature is an EV START policy coefficient, NEVER a SOC substitution.
  assert(eq(BmwLaunchStrategy::speedKmh(-15,true,12),20));
  assert(eq(BmwLaunchStrategy::speedKmh(-15,true,5),17));
  assert(eq(BmwLaunchStrategy::speedKmh(5,true,5),25.5f));
  assert(eq(BmwLaunchStrategy::speedKmh(-15,true,-5),15));
  assert(eq(BmwLaunchStrategy::speedKmh(5,true,-5),21));
  assert(eq(BmwLaunchStrategy::speedKmh(-15,true,-12),15));
  assert(eq(BmwLaunchStrategy::speedKmh(5,true,-12),15));
  assert(eq(BmwLaunchStrategy::speedKmh(-15,true,NAN),20));
  assert(eq(BmwLaunchStrategy::speedKmh(-15,false,-40),20));
  for(float soc=-100;soc<=100;soc+=0.5f)
    for(float t=-35;t<=35;t+=0.25f) {
      const float v=BmwLaunchStrategy::speedKmh(soc,true,t);
      assert(v>=15 && v<=30);
    }
  // In confirmed JAM no early ICE. Mild deficits do not flip ICE on rounding.
  assert(BmwLaunchStrategy::preconfirmIce(-10,0));
  assert(BmwLaunchStrategy::preconfirmIce(-10,1));
  assert(!BmwLaunchStrategy::preconfirmIce(-10,2));
  assert(!BmwLaunchStrategy::preconfirmIce(-4.99f,0));
  assert(!BmwLaunchStrategy::preconfirmIce(3,0));
  assert(!BmwLaunchStrategy::preconfirmIce(NAN,0));
  // Five seconds of intention may elapse while waiting at the red light,
  // but not while interpreting the stop as evidence of SLOW/JAM.
  BmwLaunchIntent intent;
  intent.observe(true,1000);
  assert(!intent.confirmed(5999,5000));
  assert(intent.confirmed(6000,5000));
  assert(intent.confirmed(7000,5000));
  intent.observe(false,7001); // confirmed jam cancels it
  assert(!intent.confirmed(12000,5000));
  intent.observe(true,13000);
  assert(!intent.confirmed(16000,5000));
  assert(intent.confirmed(18000,5000));
  intent.reset(); // next stop = new launch
  assert(!intent.confirmed(30000,5000));
  // millis wrap-around supported, and millis()==0 is not a special sentinel.
  intent.observe(true,UINT32_MAX-1000U);
  assert(intent.confirmed(4000U,5000U));
  std::cout<<"PASS EV START dynamic 15..30 km/h, cold bands, ice intent ahead of threshold\n";
}
