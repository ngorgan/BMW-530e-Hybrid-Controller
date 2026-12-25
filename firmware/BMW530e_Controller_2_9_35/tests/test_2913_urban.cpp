#include "../BMW_UrbanBudget.h"
#include "../BMW_EnergyPlan.h"
#include <cassert>
#include <cmath>
int main(){ BmwUrbanBudget u; u.restore(20792,42,nullptr,true); assert(u.urbanKm(42)==17);
 u.observe(.1f,true,70);u.observe(.1f,false,90);assert(fabs(u.excluded(42.2f)-25)<.001);
 u.observe(.2f,true,71);assert(fabs(u.urbanKm(42.4f)-17.2f)<.001);
 auto cp=u.checkpoint(20792,42.4f);u.restore(20792,42.4f,&cp,false);assert(fabs(u.urbanKm(42.4f)-17.2f)<.001);
 assert(BmwEnergyPlan::socTarget(u.urbanKm(42.4f))>BmwEnergyPlan::socTarget(42.4f));
 u.restore(20793,0,&cp,false);assert(u.urbanKm(0)==0);u.observe(.2f,true,80);assert(fabs(u.urbanKm(.2f))<.001);
 u.restore(20792,10,nullptr,true);assert(u.urbanKm(10)==0);u.restore(20793,30,nullptr,true);assert(u.urbanKm(30)==30);
 u.restore(20792,42,nullptr,false);assert(u.urbanKm(42)==42); }
