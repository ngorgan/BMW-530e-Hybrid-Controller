#include "../BMW_ShadowObservation.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>

int main() {
  // 0x0D9 example from the supplied CAN recording: C4 15 -> 36.9%.
  assert(fabsf(bmwPedalCandidatePct(0xC4, 0x15)-36.9f)<0.001f);
  // 0x0A5 candidate1 raw=2047 -> 0 Nm.
  assert(fabsf(bmwEngineTorqueCandidateNm(0xFF,0x07)-0.0f)<0.001f);
  BmwShadowMonitor m;
  BmwShadowWindow w;
  // Seven seconds, 72 km/h, EV only. Alternating drawing/regen.
  for(uint32_t s=1;s<=9;++s){
    const float hv=(s<=5)?7.0f:-4.0f;
    m.observe(s*1000UL,72.0f,hv,false,true,false,14.0f,20.0f,21.0f);
  }
  assert(m.window(9000UL,7000UL,w));
  assert(w.valid && w.allIceOff && !w.allSportIce);
  assert(w.distanceKm>0.13f && w.distanceKm<0.15f);
  assert(w.hvDrawKwh>=0.0f && w.hvRegenKwh>0.0f);
  assert(fabsf((w.hvDrawKwh-w.hvRegenKwh)-w.hvNetKwh)<1.e-5f);
  assert(fabsf((w.grossKwh100-w.regenKwh100)-w.netKwh100)<1.e-4f);
  assert(w.pedalN>0 && w.torqueN>0);
  // High power and a short gap invalidate, no stale economy window.
  m.observe(14000UL,72.0f,10.0f,false,true,false,14,20,21);
  assert(!m.window(14000UL,7000UL,w));
  // Low speed is not an efficient km-based window.
  m.reset();
  for(uint32_t s=1;s<=10;++s)
    m.observe(s*1000UL,2.0f,5.0f,false,true,false,0,50,52);
  assert(!m.window(10000UL,7000UL,w));
  // ICE/Sport is not counted as purely EV; net HV may include ICE charging.
  m.reset();
  for(uint32_t s=1;s<=19;++s)
    m.observe(s*1000UL,65.0f,-5.0f,true,false,true,8,7,9);
  assert(m.window(19000UL,15000UL,w));
  assert(w.allSportIce && !w.allIceOff);
  printf("shadow observer tests: PASS\n");
}
