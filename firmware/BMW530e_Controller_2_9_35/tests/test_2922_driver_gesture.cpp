#include <cassert>
#include <cstdio>
#include <initializer_list>
#include "../BMW_DriverGesture.h"
#include "../BMW_EnergyPlan.h"
struct Sim {
  BmwDriverGesture g; uint32_t us=100,serial=0; bool enabled=true;
  void frame(uint8_t d,uint32_t dt=80000,bool coherent=true){
    us+=dt; if(g.observe(++serial,us,d,coherent))enabled=!enabled;
  }
  void press(uint8_t a,uint8_t b){frame(a);frame(b);frame(0);}
  void sport(){press(BMW_LIN08_SPORT_A,BMW_LIN08_SPORT_B);}
  void comfort(){press(BMW_LIN08_COMFORT_A,BMW_LIN08_COMFORT_B);}
  void eco(){press(BMW_LIN08_ECO_A,BMW_LIN08_ECO_B);}
  void gesture(){frame(0);sport();comfort();eco();}
};
int main(){
 Sim a;a.gesture();assert(!a.enabled && a.g.completed==1);a.gesture();assert(a.enabled && a.g.completed==2);
 // Every other permutation fails, as do missing presses, unknown inputs,
 // and interleaving duplicate COMFORT. A new SPORT starts a new prefix.
 const uint8_t A[]={BMW_LIN08_SPORT_A,BMW_LIN08_COMFORT_A,BMW_LIN08_ECO_A};
 const uint8_t B[]={BMW_LIN08_SPORT_B,BMW_LIN08_COMFORT_B,BMW_LIN08_ECO_B};
 for(int x=0;x<3;++x)for(int y=0;y<3;++y)for(int z=0;z<3;++z){
   Sim s;s.frame(0);s.press(A[x],B[x]);s.press(A[y],B[y]);s.press(A[z],B[z]);
   assert(s.enabled==!(x==0 && y==1 && z==2));
 }
 Sim b;b.frame(0);b.sport();b.comfort();b.comfort();b.eco();assert(b.enabled);
 Sim c;c.frame(0);c.sport();c.frame(0x01);c.frame(0);c.comfort();c.eco();assert(c.enabled);
 Sim d;d.frame(0);d.sport();d.frame(BMW_LIN08_COMFORT_A);d.frame(0);d.comfort();d.eco();assert(d.enabled);
 Sim e;e.frame(0);e.sport();e.frame(0,80000,false);e.comfort();e.eco();assert(e.enabled);
 Sim f;f.frame(0);f.sport();f.frame(0,200000);f.comfort();f.eco();assert(f.enabled);
 Sim h;h.frame(0);h.sport();h.comfort();h.frame(BMW_LIN08_ECO_A);h.frame(0);assert(h.enabled);
 Sim i;i.frame(0);i.sport();i.comfort();i.frame(BMW_LIN08_ECO_A);i.frame(BMW_LIN08_ECO_B);for(int n=0;n<40;++n)i.frame(BMW_LIN08_ECO_B);assert(!i.enabled && i.g.completed==1);
 Sim j;j.frame(BMW_LIN08_SPORT_A);j.frame(BMW_LIN08_SPORT_B);j.frame(0);j.comfort();j.eco();assert(j.enabled);
 Sim k;k.us=UINT32_MAX-400000;k.gesture();assert(!k.enabled);
 // Strict boundary measured from first SPORT physical frame to first ECO
 // frame, not the later qualification. Keep neutral frames continuous.
 for(uint32_t age: {2999999U,3000000U,3000001U}){
   Sim x;x.frame(0);x.sport();uint32_t first=x.g.startUs;x.comfort();
   while((uint32_t)(x.us-first)+80000U<age)x.frame(0);
   x.frame(BMW_LIN08_ECO_A,age-(uint32_t)(x.us-first));
   x.g.expire(x.us+10000);x.frame(BMW_LIN08_ECO_B);
   assert(x.enabled==(age>=3000000U));
 }
 // No real cycle reset while the clock is pending. A new provisional plan
 // after 60 old km and 6 new km uses only the new urban km (4).
 assert(BmwEnergyPlan::planningUrbanKm(true,66,7,60,5)==4);
 assert(BmwEnergyPlan::planningUrbanKm(false,66,7,60,5)==59);
 assert(BmwEnergyPlan::planningUrbanKm(true,60,5,60,5)==0);
 assert(BmwEnergyPlan::planningUrbanKm(true,60,5,70,5)==0);
 assert(BmwEnergyPlan::socTarget(0)==100);
 puts("PASS gesture: 27 combinations, holds, gaps, CRC discontinuity, strict boundary, wrap, provisional plan");
}
