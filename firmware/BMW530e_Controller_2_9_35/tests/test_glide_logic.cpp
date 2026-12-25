#include <cassert>
#include <cmath>
#include <iostream>
#include "../BMW_GlideLogic.h"

static BmwGlideWindow trace(float fuelL100,float speedStart,float speedMin,float speedLast,
                            float hvKw,bool iceOn){
 BmwGlideHistory history;
 // Every second: 16 samples / 15 s, with linear descent 0..7 and recovery 8..15.
 double liters=0.0;
 double distance=0.0;
 for(unsigned i=0;i<=15;++i){
    float speed=(i<=7)?speedStart+(speedMin-speedStart)*(float)i/7.f:
                           speedMin+(speedLast-speedMin)*(float)(i-7)/8.f;
    if(i){
      // Approximate integrated consumption (small tolerance due to trapezoid).
      float prev=(i<=8)?speedStart+(speedMin-speedStart)*(float)(i-1)/7.f:
                              speedMin+(speedLast-speedMin)*(float)(i-8)/8.f;
      distance+=(speed+prev)*0.5/3600.;
      liters+=(speed+prev)*0.5/3600.*fuelL100/100.;
    }
    history.push(1000*i,speed,hvKw,(uint64_t)std::llround(liters*1e6),0,iceOn);
 }
 BmwGlideWindow w;assert(history.window(15000,15000,w));return w;
}
int main(){
 // ICE genuinely economical in a descent; no falling stop pattern.
 {auto w=trace(0.5f,60,60,60,-9,true);assert(w.fuelL100<2);assert(BmwGlideHistory::speedCompatibleWithDescent(w));}
 // At 9.9 l/100km urban, charging the HV battery is NOT a valley.
 {auto w=trace(9.9f,60,60,60,-12,true);assert(w.fuelL100>2);}
 // Braking toward a red light is NOT a descent candidate.
 {auto w=trace(0.0f,55,30,25,-7,true);assert(!BmwGlideHistory::speedCompatibleWithDescent(w));}
 // 50 -> 20 -> 50 is allowed (serpentine at near-zero fuel).
 {auto w=trace(0.5f,50,20,50,-2,true);assert(BmwGlideHistory::speedCompatibleWithDescent(w));}
 // EV 2 kWh/100km at 140 km/h can be held with ICE off.
 {auto w=trace(0.f,140,140,140,2.8f,false);assert(w.allIceOff);assert(std::abs(w.evKwh100-2.f)<0.1f);}
 // False "economy" if ICE itself supplies propulsion.
 {auto w=trace(0.f,80,80,80,-10.f,true);assert(!w.allIceOff);}
 // A CAN gap invalidates the window instead of extrapolating.
 {BmwGlideHistory h; BmwGlideWindow w;h.push(0,50,1,0,0,false);h.push(1000,50,1,0,0,false);h.push(6000,50,1,0,0,false);assert(!h.window(6000,6000,w));}
 // Fuel counter discontinuity invalidates the window.
 {BmwGlideHistory h; BmwGlideWindow w; for(int i=0;i<16;++i)h.push(i*1000,50,0,0,i>=7?1:0,false);assert(!h.window(15000,15000,w));}
 // Regression 13:19 / 13:39: EV fuel=0 immediately before verified SPORT must
 // NOT yield a downhill trial a second after selecting SPORT.
 {BmwGlideHistory h; BmwGlideWindow w;
  for(int i=0;i<15;++i)h.push(i*1000,45,18,0,0,false,false);
  h.push(15000,44,18,0,0,true,true); // only 1 s of confirmed SPORT / ICE
  assert(h.window(15000,15000,w));
  assert(!w.allSportIce);
  assert(!h.sportIceObservedFor(15000,15000));
 }
 // Even ICE spinning throughout does not count without fresh and stable actual SPORT
 // mode feedback.
 {BmwGlideHistory h; BmwGlideWindow w;
  for(int i=0;i<=15;++i)h.push(i*1000,50,0,0,0,true,i>=10);
  assert(h.window(15000,15000,w));
  assert(!w.allSportIce);
  assert(!h.sportIceObservedFor(15000,15000));
 }
 // A real economical descent with 15 full seconds SPORT+ICE can qualify.
 {BmwGlideHistory h; BmwGlideWindow w;
  for(int i=0;i<=15;++i)h.push(i*1000,50,-2,0,0,true,true);
  assert(h.window(15000,15000,w));
  assert(w.allSportIce);
  assert(h.sportIceObservedFor(15000,15000));
  assert(!h.sportIceObservedFor(14999,15000));
  assert(BmwGlideHistory::speedCompatibleWithDescent(w));
  h.push(16000,50,3,0,0,false,true); // engine stops -> reset SPORT qualification
  assert(!h.sportIceObservedFor(16000,15000));
 }
 // A gap must reset SPORT observation and require 15 new actual seconds.
 {BmwGlideHistory h; BmwGlideWindow w;
  for(int i=0;i<=8;++i)h.push(i*1000,50,0,0,0,true,true);
  h.push(12000,50,0,0,0,true,true);
  assert(!h.sportIceObservedFor(20000,15000));
 }
 std::cout << "PASS 12 host scenarios (descent, urban ICE, light, serpentine, EV, gaps)\n";
}
