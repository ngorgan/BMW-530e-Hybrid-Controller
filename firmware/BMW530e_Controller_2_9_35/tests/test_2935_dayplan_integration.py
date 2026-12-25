"""Compile the actual CAN-return integration function with explicit host mocks."""
from pathlib import Path
import tempfile,subprocess
root=Path(__file__).resolve().parents[1]
s=(root/'BMW530e_Controller_2_9_35.ino').read_text()
a=s.index('static void updateAdaptiveDay() {')
b=s.index('// -------------------------- Temporary DKOMBI',a)
fn=s[a:b]
assert '  updateVehicleSession();\n  processWakeEvents();' in s
assert '  updateCycleDistance();\n  observeDailyMovingTime();\n  updateAdaptiveDay();' in s
assert 'bmwPlanCanWake.newDay();' in s
assert 'bmwAdaptiveDay.finish(old.dayKey,' in s
assert 'bmwAdaptiveDay.targetSoc(planningUrbanKm,factor)' in s
assert 'prefs.putBytes("dayplan_v1",&bmwAdaptiveDay,sizeof(bmwAdaptiveDay))' in s
assert '  detectLiveCharging();' not in s
stub=r'''
#include <cassert>
#include <cstdio>
#include "BMW_DailyPlan.h"
BmwDailyPlan bmwAdaptiveDay, flash;
BmwPlanCanWake bmwPlanCanWake;
uint32_t t=0,lastAnyCanRx=0,lastSocOk=0,wakeStartedMs=0,bmwLastStopGpsCapturedAtMs=0,bmwPlanSaveAt=0;
constexpr uint32_t FRESH_SOC_MS=5000;
bool wakeProcessingPending=false,bmwLastStopGpsValid=false,coreSilent=false;
double bmwLastStopGpsLatitude=45.65,bmwLastStopGpsLongitude=25.6;
int32_t lastCycleServiceDay=bmwDaysFromCivil(2026,12,23);
enum {SESSION_SLEEP,SESSION_AWAKE};
int vehicleSession=SESSION_AWAKE;
struct {float soc=0;bool socValid=true;} car;
struct {float dCycle=0;} algo;
struct {template<class ...Args>void printf(const char*,Args...){}} Serial;
uint32_t millis(){return t;}
bool driveCoreSilentForSleep(uint32_t){return coreSilent;}
void persistAdaptiveDay(){bmwAdaptiveDay.seal();flash=bmwAdaptiveDay;bmwPlanSaveAt=t;}
'''
cases=r'''
static void tick(uint32_t now,float soc,bool can=true,bool valid=true){
 t=now;car.soc=soc;car.socValid=valid;
 if(can){lastAnyCanRx=t;lastSocOk=t;coreSilent=false;}else coreSilent=true;
 updateAdaptiveDay();
}
static bool eq(float a,float b){return fabs(a-b)<.001f;}
int main(){
 bmwAdaptiveDay.reset();bmwAdaptiveDay.begin(lastCycleServiceDay,720,50);
 bmwPlanCanWake.newDay();
 tick(1000,45);tick(2000,44);assert(eq(bmwAdaptiveDay.baselineSoc,44));
 tick(8000,44,false,false);assert(flash.valid()&&eq(flash.baselineSoc,44));
 // Short CAN return, even with transient high SOC, then loss: no credit or baseline change.
 tick(10000,95);tick(16000,95,false,false);assert(eq(flash.baselineSoc,44));
 tick(20000,54);tick(79999,54);assert(eq(bmwAdaptiveDay.baselineSoc,44));
 // Exactly 10 pp counts; atomic persist of both budget and new baseline.
 tick(80000,54);assert(flash.valid()&&eq(flash.baselineSoc,54)&&eq(flash.chargePoints,10));
 const float budget=flash.budgetKm;
 // Simulated ESP reboot during same day: no duplicate charge.
 bmwAdaptiveDay=flash;bmwPlanCanWake=BmwPlanCanWake();
 tick(90000,54);tick(150000,54);assert(eq(flash.budgetKm,budget)&&eq(flash.chargePoints,10));
 // Stationary loss and refill to the same previous SOC yields no additional budget.
 tick(160000,54);tick(166000,54,false,false);
 tick(170000,54);tick(230000,54);assert(eq(flash.budgetKm,budget));
 // The clock/daily decision must finish first.
 tick(240000,54,false,false);wakeProcessingPending=true;
 tick(250000,98);tick(310000,98);assert(eq(flash.budgetKm,budget));
 // New service day consumes the overnight increase once through initial SOC.
 ++lastCycleServiceDay;bmwAdaptiveDay.begin(lastCycleServiceDay,720,98);
 bmwPlanCanWake.newDay();wakeProcessingPending=false;
 tick(311000,98);assert(eq(bmwAdaptiveDay.chargePoints,0));
 // GPS classification only on an early fix (and never reclassify on later stops).
 wakeStartedMs=300000;bmwLastStopGpsValid=true;bmwLastStopGpsCapturedAtMs=312000;
 algo.dCycle=1;tick(313000,98);assert(bmwAdaptiveDay.zone==BmwDailyPlan::OUTSIDE);
 bmwLastStopGpsLatitude=44.4;bmwLastStopGpsLongitude=26.1;
 tick(314000,98);assert(bmwAdaptiveDay.zone==BmwDailyPlan::OUTSIDE);
 puts("PASS actual updateAdaptiveDay: loss, short return, +10, reboot, refill, new day, GPS");
}
'''
with tempfile.TemporaryDirectory() as td:
 p=Path(td)/'test.cpp';p.write_text(stub+fn+cases)
 exe=Path(td)/'test'
 subprocess.run(['g++','-std=c++17','-I',str(root),str(p),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
