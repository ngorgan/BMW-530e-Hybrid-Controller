#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include "../BMW_EnergyWallet.h"
int main(){
  BmwEnergyWallet w;
  constexpr int N=180;
  float speed[N]={};uint32_t times[N]={};bool valid[N]={};
  auto first=w.estimate(180000,60,20,speed,times,valid,0,0);
  assert(!first.valid);
  assert(std::fabs(BmwEnergyWallet::availableKwh(100.0f)-7.0f)<1e-5f);
  assert(std::fabs(BmwEnergyWallet::availableKwh(55.0f)-3.5f)<1e-5f);
  assert(BmwEnergyWallet::availableKwh(9.0f)==0.0f);
  assert(std::isnan(BmwEnergyWallet::availableKwh(150.0f)));
  // 3km of actual EV travel at 36km/h and 14.4kW (0.40kWh/km).
  uint32_t now=1000;
  for(int i=0;i<310;i++){
    w.observe(now,true,true,36.0f,true,0.0f,true,14.4f);
    now+=1000;
  }
  assert(w.observedKm()>3.0f && w.observedKm()<3.2f);
  assert(std::fabs(w.observedKwhPerKm()-0.4f)<0.001f);
  // 90sec at 10km/h + 90sec at 30km/h: distance shares 25%/75%.
  for(int i=0;i<N;i++){speed[i]=(i<90?10.0f:30.0f);times[i]=132000+i*1000;valid[i]=true;}
  auto p=w.estimate(311000,50.0f,20.0f,speed,times,valid,0,180);
  assert(p.valid);
  assert(std::fabs(p.availableKwh-7.0f*40.0f/90.0f)<0.001f);
  assert(p.requestedDistanceFraction>.09f && p.requestedDistanceFraction<.11f);
  assert(std::fabs(p.trafficDistanceAtFloor-.25f)<.001f);
  assert(p.undersuppliedAtFloor);
  assert(p.trafficQuantileKmh==10.0f);
  assert(p.ordinarySportCapKmh==15.0f);
  // With more energy, the quantile moves to 30km/h, not the arithmetic mean.
  auto more=w.estimate(311000,100.0f,50.0f,speed,times,valid,0,180);
  assert(more.valid && more.trafficQuantileKmh==30.0f);
  assert(!more.undersuppliedAtFloor);
  // No future prediction / 100km block naturally disables governor.
  auto done=w.estimate(311000,50.0f,100.0f,speed,times,valid,0,180);
  assert(!done.valid);
  // Ignore CAN gaps/idle/ICE-on/invalid power; retain good historical EV.
  auto before=w.observedKm();
  w.observe(now+30000,true,true,100,true,0,true,50);
  w.observe(now+31000,true,true,20,true,2500,true,20);
  w.observe(now+32000,true,true,0,true,0,true,4);
  w.observe(now+33000,true,true,20,true,0,false,20);
  assert(std::fabs(w.observedKm()-before)<1e-6f);
  w.resetTime();assert(std::fabs(w.observedKm()-before)<1e-6f);
  w.reset();assert(std::isnan(w.observedKwhPerKm()));
  std::cout<<"PASS 2.7.26 wallet SOC kWh, EV-only calibration, distance quantile, fail-safe, no bridging CAN gaps\n";
}
