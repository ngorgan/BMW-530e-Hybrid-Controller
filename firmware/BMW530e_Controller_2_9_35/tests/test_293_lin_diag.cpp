#include <cassert>
#include "../BMW_LinDiagnostics.h"
int main(){
  BmwLin08Diagnostics d;
  BmwLin08Frame f={};f.data[1]=0x71;
  f=bmwLin08WithD2(f,0);
  assert(d.validate(f) && bmwLin08Valid(f));
  auto bad=f;bad.lin_checksum^=1;assert(!d.validate(bad) && !bmwLin08Valid(bad));
  assert(d.badChecksum==1 && d.badCrc8==0 && d.badBoth==0);
  bad=f;bad.data[0]^=1;bad.lin_checksum=bmwLinEnhancedChecksum(0x08,bad.data,8);
  assert(!d.validate(bad) && d.badCrc8==1 && d.badChecksum==1);
  bad.lin_checksum^=1;assert(!d.validate(bad) && d.badBoth==1);
  assert(d.badCrc8==2 && d.badChecksum==2);
  d.sequence(false,false,false);assert(d.firstBaseline==1 && d.badInterval==0 && d.badCounter==0);
  d.sequence(true,false,true);d.sequence(true,true,false);d.sequence(true,false,false);
  assert(d.badInterval==2 && d.badCounter==2);
  BmwLinWaitDiagnostics w;w.gate(32|128);w.set(UINT32_MAX-49,true);
  assert(w.elapsed(50)==100 && w.gateChecks[5]==1 && w.gateChecks[7]==1);
  w.set(50,false);assert(w.elapsed(100)==100 && w.mask==0 && w.episodes==1);
  w.armError();w.set(100,true);w.set(300,true);w.set(400,false);
  assert(w.elapsed(500)==400 && w.episodes==2 && w.armErrors==1);
}
