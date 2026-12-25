#include <cassert>
#include <cstdio>
#include <cstring>
#include "../BMW_LinModeFeedback.h"
int main(){
  using V=BmwLinModeVerify;
  BmwLinModeFeedback f;V v;BmwLinNeutralRun neutral;
  f.observe(0x43,1000);assert(!f.fresh(1000));f.observe(0x43,1400);assert(f.fresh(1400));
  v.begin(0x23,f);assert(v.pending());v.completed(1500,f,1);
  f.observe(0x43,1800);v.poll(1800,f,1);assert(v.pending());
  for(unsigned t=2200;t<=4600;t+=400){f.observe(0x43,t);v.poll(t,f,100);}
  assert(v.result==V::UNCHANGED && v.frames==1 && v.failureMs==4600);
  assert(!strcmp(v.retryBlock(4600,f,100,3),"RETRY_DELAY"));
  f.observe(0x43,5000);f.observe(0x43,5400);f.observe(0x43,5600);
  assert(!strcmp(v.retryBlock(5599,f,103,3),"RETRY_DELAY"));
  assert(!strcmp(v.retryBlock(5600,f,102,3),"RETRY_PID08"));
  assert(!strcmp(v.retryBlock(5600,f,103,2),"RETRY_PID08"));
  assert(!v.retryBlock(5600,f,103,3));
  assert(!strcmp(v.retryBlock(8000,f,104,3),"RETRY_PID49"));
  // Multiple failures are recoverable, irrespective of requested mode.
  for(unsigned i=0;i<300;++i){
    const unsigned t=10000+i*5000;
    f.observe(0x43,t);f.observe(0x43,t+100);v.begin(0x23,f);v.completed(t+200,f,0);
    for(unsigned k=400;k<=3200;k+=400){f.observe(0x43,t+200+k);v.poll(t+200+k,f,200+i*4);}
    assert(v.result==V::UNCHANGED);
    f.observe(0x43,t+3800);f.observe(0x43,t+4400);
    assert(!v.retryBlock(t+4400,f,203+i*4,3));
  }
  // No PID49 during TX verification; fresh but discontinuous feedback yields
  // CONFLICT, not success, then requires new reports and a new neutral run.
  f=BmwLinModeFeedback();f.observe(0x43,1000);f.observe(0x43,1400);
  v.begin(0x23,f);v.completed(1500,f,0);v.poll(5000,f,0);assert(v.pending());
  for(unsigned t=5400;t<=6200;t+=400){f.observe(0x43,t);v.poll(t,f,50);}
  assert(v.result==V::CONFLICT);
  f.observe(0x43,6600);f.observe(0x43,7000);
  assert(!v.retryBlock(7200,f,53,3));
  // Real partial acceptance: fresh post-TX target remains authoritative.
  v.begin(0x23,f);v.completed(7300,f,1);f.observe(0x23,7500);v.poll(7500,f,55);assert(v.pending());
  f.observe(0x23,7900);v.poll(7900,f,60);assert(v.result==V::CONFIRMED);
  BmwLinModeFeedback burst;burst.observe(0x23,1000);burst.observe(0x23,1000);assert(!burst.fresh(1000));
  neutral.observe(true,false);neutral.observe(true,true);assert(neutral.count==2);
  neutral.observe(false,true);assert(neutral.count==0);
  neutral.observe(true,true);neutral.observe(true,true);neutral.observe(true,true);assert(neutral.count==3);
  neutral.observe(true,false);assert(neutral.count==1);neutral.clear();assert(neutral.count==0);
  // Modular clock and receive serial wrap; never treat wrap as expiration.
  f=BmwLinModeFeedback();f.serial=UINT32_MAX-1;f.observe(0x43,UINT32_MAX-700);f.observe(0x43,UINT32_MAX-500);
  v.failure(V::CONFLICT,UINT32_MAX-500,f,UINT32_MAX-1);
  f.observe(0x43,UINT32_MAX-100);f.observe(0x43,499);
  assert(!strcmp(v.retryBlock(498,f,1,3),"RETRY_DELAY"));
  assert(!v.retryBlock(499,f,1,3));
  puts("PASS PID49 verification, unbounded controlled recovery, neutral runs, wrap");
}
