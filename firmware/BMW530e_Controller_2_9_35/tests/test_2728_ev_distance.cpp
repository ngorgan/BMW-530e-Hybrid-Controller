#include <assert.h>
#include <math.h>
#include "../BMW_EvDistance.h"
int main(){
  BmwEvDistance e;
  e.reset(21000);
  e.observe(1000,true,0); // First interval has no previous RPM classification
  e.observe(2000,true,0);
  e.observe(1000,true,0);
  e.observe(1000,true,300); // transition boundary unknown
  e.observe(3000,true,300);
  e.observe(1000,true,0);
  e.observe(1000,true,0);
  assert(fabs(e.km()-0.04f)<1e-6f);
  assert(fabs(e.classifiedKm()-0.07f)<1e-6f);
  assert(fabs(e.unknownKm()-0.03f)<1e-6f);
  assert(!e.incomplete(0.10f));
  assert(e.incomplete(0.50f));
  BmwEvDistance reboot;
  reboot.restore(21000,e.evUnits,e.classifiedUnits,e.unknownUnits,e.partial);
  reboot.observe(1000,true,0); // rebase first segment after reboot
  reboot.observe(1000,true,0);
  assert(reboot.evUnits==e.evUnits+1000);
  reboot.gap();assert(reboot.incomplete(0.10f));
  reboot.reset(21001);assert(reboot.evUnits==0 && !reboot.partial);
}
