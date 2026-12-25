#include <cassert>
#include <cmath>
#include <cstdio>
#include "../BMW_DailyPlan.h"
#include "../BMW_EnergyWallet.h"
static bool eq(float a,float b){return fabs(a-b)<.001f;}
static int day(int y,unsigned m,unsigned d){return bmwDaysFromCivil(y,m,d);}
int main(){
 BmwDailyPlan p;p.reset();assert(p.valid()&&p.count==0);
 assert(BmwDailyPlan::classify(44.4268,26.1025)==BmwDailyPlan::BUCHAREST);
 assert(BmwDailyPlan::classify(44.5711,26.085)==BmwDailyPlan::BUCHAREST);
 assert(BmwDailyPlan::classify(45.65,25.6)==BmwDailyPlan::OUTSIDE);
 assert(BmwDailyPlan::classify(NAN,0)==BmwDailyPlan::UNKNOWN);
 for(int h=8;h<=22;h++)assert(eq(BmwDailyPlan::outsideFactor(h*60),1-(h-12)*.05f));
 assert(eq(BmwDailyPlan::outsideFactor(60),1.2));
 assert(eq(BmwDailyPlan::outsideFactor(23*60),.5));
 for(int h=17;h<=23;h++)assert(eq(BmwDailyPlan::bucharestFactor(h*60),1-(h-17)*.1f));
 int d=day(2026,12,23);
 p.begin(d,12*60,65);p.rebase(BmwDailyPlan::BUCHAREST);
 assert(eq(p.baseKm,100)&&eq(p.budgetKm,100*55.f/90.f));
 assert(eq(p.targetSoc(0,1),65)&&eq(p.targetSoc(p.budgetKm,1),10));
 assert(p.targetSoc(10,1.12)>p.targetSoc(10,1));
 p.finish(d,60,65,1234);assert(!p.count);
 p.begin(d,20*60,100);p.rebase(BmwDailyPlan::BUCHAREST);assert(eq(p.budgetKm,70));
 p.begin(d,12*60,5);assert(eq(p.budgetKm,0)&&eq(p.targetSoc(0,1),10));
 assert(eq(p.credit(14),0)); // <10 points
 assert(eq(p.credit(15),100*5.f/90)); // reserve portion excluded
 p.baselineSoc=15;assert(eq(p.credit(25),100*10.f/90)); // exactly 10 accepted
 p.baselineSoc=25;assert(eq(p.credit(100),100*75.f/90));
 p.baselineSoc=50;assert(eq(p.credit(50),0)); // passive loss + refill
 assert(p.credit(100)>0&&eq(p.budgetKm,110));
 p.baselineSoc=80;assert(eq(p.credit(70),0));
 p.seal();assert(p.valid());
 BmwDailyPlan restored;memcpy(&restored,&p,sizeof(p));assert(restored.valid());
 restored.baselineSoc+=1;assert(!restored.valid());
 // New service day discards overnight charge credits, retains history.
 p.begin(d+1,720,65);assert(eq(p.chargePoints,0)&&eq(p.budgetKm,100*55.f/90));
 // Actual dates: Monday 14, Tue 15, Monday 21, Saturday 19, legal holiday 25.
 p.reset();p.addRecord({day(2026,12,14),720,120,40,50});
 p.addRecord({day(2026,12,15),720,120,80,85});
 p.addRecord({day(2026,12,21),960,120,32,50}); // normalized 40
 p.addRecord({day(2026,12,19),720,120,20,25});
 // ordinary Monday: group 53.333 and Monday 40 -> 46.666
 assert(eq(p.predict(day(2026,12,28),720,BmwDailyPlan::OUTSIDE),46.666667));
 assert(eq(p.predict(day(2026,12,28),1200,BmwDailyPlan::OUTSIDE),28));
 assert(eq(p.predict(day(2026,12,25),720,BmwDailyPlan::OUTSIDE),20));
 assert(eq(p.predict(day(2026,12,26),720,BmwDailyPlan::OUTSIDE),20));
 p.begin(day(2026,12,25),720,100);p.rebase(BmwDailyPlan::OUTSIDE);
 p.finish(p.day,15,20,600000);assert(p.count==5);
 p.finish(p.day,17,20,600000);assert(p.count==5&&eq(p.history[4].urbanKm,17));
 for(int i=1;i<=21;i++)p.addRecord({day(2027,1,1)+i,720,60,20,30});
 assert(p.count==21&&p.history[0].key==day(2027,1,2));
 p.seal();assert(p.valid());
 BmwPlanCanWake w;
 assert(!w.update(true,100));assert(!w.ready(60099));assert(w.ready(60100));
 w.resolved();assert(w.update(false,60200));assert(w.pending);
 w.update(true,70000);assert(w.update(false,80000)); // interrupted qualification
 w.update(true,90000);assert(!w.ready(149999)&&w.ready(150000));
 w.newDay();assert(!w.pending&&!w.ready(150001));
 assert(w.update(false,151000));w.update(true,0xfffff000U);
 assert(w.ready(0xfffff000U+60000U)); // millis wrap
 puts("PASS adaptive SOC budget, city/clock, history normalisation, holidays, 21 ring, NVS checksum, CAN requalification");
}
