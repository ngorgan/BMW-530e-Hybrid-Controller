#include "../BMW_AdaptiveEv.h"
#include "../BMW_ThresholdLatch.h"
#include <cassert>
#include <cstdio>
int main(){
 BmwAdaptiveEv x; BmwThresholdLatch l;
 assert(l.observe(25,15,true,20,false,true,false));
 // Only confirmed eligible auto SPORT episodes are observed.
 x.onAutoSport(1000,false,false);assert(!x.sportEvaluating);
 x.onAutoSport(1000,true,false);
 for(unsigned t=1500;t<=4500;t+=500)x.observeSport(t,true,true,22,true,false);
 x.observeSport(5000,true,true,14,false,true);
 assert(x.sportCaution==1 && x.earlySport==1 && x.caution==0);
 assert(x.adjustedSport(25,30,true)==26);
 assert(x.adjustedSport(25,25.5f,true)==25.5f);
 assert(x.adjustedSport(25,30,false)==25);
 assert(x.adjustedSport(25,24,true)==25); // cap cannot add a reduction
 assert(x.adjustedEv(15)==15); // independent offsets
 assert(!l.observe(26,15,true,20,false,true,false)); // no immediate pair change
 assert(l.observe(26,15,true,20,false,true,true));
 // Existing premature EV: time penalty plus lower future EV threshold.
 x.onAutoComfort(6000,true,true);
 x.observe(6500,true,false,14,false);x.observe(7000,true,false,18,true);
 assert(x.caution==2 && x.adjustedEv(15)==13 && x.extraConfirmMs()==4000);
 assert(x.adjustedEv(1)==0);
 assert(x.adjustedSport(25,30,true)==26);
 // Autonomous engine stop and loss of valid observations do not train.
 x.onAutoSport(10000,true,true);x.observeSport(10500,true,false,20,true,false);
 assert(!x.sportEvaluating && x.sportCaution==1);
 x.onAutoSport(11000,true,false);x.observeSport(11500,false,false,20,false,true);
 assert(x.sportCaution==1);
 x.onAutoSport(12000,true,true);x.observeSport(12500,true,true,20,false,false);
 assert(x.sportCaution==1); // non-normal mode request
 // Saturation and successful episode decay.
 for(unsigned t=20000;t<50000;t+=5000){x.onAutoSport(t,true,true);x.observeSport(t+500,true,true,10,false,true);}
 assert(x.sportCaution==3);
 x.onAutoSport(60000,true,true);
 for(unsigned t=60500;t<=78000;t+=500)x.observeSport(t,true,true,30,true,false);
 assert(x.sportCaution==2 && x.usefulSport==1);
 x.observeSport(258001,true,true,30,true,false);assert(x.sportCaution==1);
 x.onAutoSport(260000,true,true);x.cancel();assert(!x.sportEvaluating && !x.evaluating);
 x.reset();assert(x.sportCaution==0 && x.caution==0);
 puts("PASS 2.9.28 independent adaptive thresholds, limits, latch, cancellation, decay");
}
