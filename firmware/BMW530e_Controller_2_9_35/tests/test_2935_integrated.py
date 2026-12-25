"""Compile the ACTUAL sketch decision functions with AUTO-LIN and real helpers.
Only external acquisition, thermal/energy observations and hardware TX are stubbed.
No firmware is flashed. No rewriting the decision functions in the test.
"""
from pathlib import Path
import tempfile, subprocess
root=Path(__file__).resolve().parents[1]
ino=(root/'BMW530e_Controller_2_9_35.ino').read_text()
base=(root/'tests/test_auto_lin.cpp').read_text().split('// Synthetic master reports')[0]
# Extend the existing executor harness with the sketch's decision inputs.
base=base.replace('uint16_t rpmRaw=0; } car;', 'uint16_t rpmRaw=0; float acceleratorPedalCandidatePct=0,hvPowerKw=-5; bool hvValid=true; } car;')
base=base.replace('struct {RequestedMode request=', '''enum TrafficState {TRAFFIC_FLUID,TRAFFIC_SLOW,TRAFFIC_JAM,TRAFFIC_STOP};
struct TestString : std::string {
 using std::string::string;
 TestString(const std::string& s):std::string(s){}
 TestString():std::string(){}
 template<class T> explicit TestString(T v):std::string(std::to_string(v)){}
 TestString(float v,unsigned):std::string(std::to_string(v)){}
};
using String=TestString;
struct {String reason; float eSoc=1,vSportNormal=20;bool thermalKnown=true,iceWarm=true,iceOn=false;TrafficState trafficState=TRAFFIC_FLUID;RequestedMode request=''')
base=base.replace('struct BootSyncMock {bool pending=false;};','''struct BootSyncMock {bool pending=false;
 bool observeFreshRpm(bool valid,uint16_t rpm,RequestedMode& out){
   if(!valid)return false;pending=false;out=rpm>100?REQUEST_SPORT:REQUEST_EV;return true;
 }
};''')
# The exact function bodies are extracted by stable section markers.
a=ino.index('void setRequest(RequestedMode r, const String &why, bool normalEv, bool normalSport,')
dec=ino[a:ino.index('// -------------------------- Driver panel / LIN bridge',a)]
bridge=ino[ino.index('static bool bmwHandleWarmup(uint32_t now) {'):
           ino.index('// Glide observations depend')]
launch=ino[ino.index('int launchTrafficContext() {'):ino.index('void updateLaunchOverrideState() {')]
stub=r'''
#include "../BMW_SocReserve.h"
#include "../BMW_StopRecovery.h"
using std::min;
static BmwStopRecovery stopTrafficRecovery;
#include "../BMW_SportEntry.h"
#include "../BMW_DriverAcceleration.h"
#include "../BMW_LaunchStrategy.h"
#include "../BMW_LaunchManeuver.h"
#include "../BMW_SpeedTrend.h"
static BmwSportEntry bmwSportEntry;
static BmwDriverAcceleration driverAcceleration;
static BmwLaunchIntent normalIceIntent,launchIceIntent;
static BmwLaunchManeuver launchManeuver;
static BmwSpeedTrend speedDowntrend;
static BmwEvPreparation bmwEvPrep;
static bool launchEvActive=false;
static float launchReleaseKmh=20;
enum GlideTrialState {GLIDE_IDLE,GLIDE_EV_TRIAL,GLIDE_COOLDOWN};
static GlideTrialState glideTrialState=GLIDE_IDLE;
#include "../BMW_GlideLogic.h"
static BmwGlideHistory glideHistory;
static uint32_t glideTrialStartedMs=0,glideCooldownUntilMs=0;
static String glideStatus;
static bool realGlide=false;
static float mockFuelL100=1;
static bool evEconomyNetEligible=false;
static uint32_t evEconomyExitSinceMs=0,wakeStartedMs=0,lastPedalOk=0,lastLongAccelOk=0;
static uint16_t longAccelRaw=0x7f00;
static constexpr uint32_t FRESH_PEDAL_MS=500,FRESH_LONG_ACCEL_MS=500,LAUNCH_ICE_INTENT_CONFIRM_MS=5000;
static constexpr float STOP_ENTER_KMH=.5;
struct {struct {float c=95;uint32_t lastMs=0;bool fresh(uint32_t now){return lastMs && now-lastMs<=500;}} coolant,ambient;
 uint64_t fuelTotalUl=0;uint32_t fuelGaps=0;bool fuelFresh(uint32_t){return true;}} bmwObs;
static uint32_t sportToEvConfirmMs(){return 5000;}
static uint32_t evToSportConfirmMs(){return 5000;}
static void updateThermalState(){algo.iceOn=car.rpmRaw>100;algo.iceWarm=bmwObs.coolant.c>=85;}
void updateGlideObservationsReal();
void updateEvEconomyLatch();
void updateGlideTrialStateReal();
static void updateGlideObservations(){if(realGlide)updateGlideObservationsReal();}
static void updateEnergyRolling(){if(realGlide)updateEvEconomyLatch();} // fixed threshold pair in existing tests
static void updateLaunchOverrideState(){} // no new stop/launch episode in moving tests
static void updateGlideTrialState(){if(realGlide)updateGlideTrialStateReal();}
void setRequest(RequestedMode,const String&,bool=false,bool=false,BmwModeIntent::Kind=BmwModeIntent::HOLD);
static bool bmwHandleEvConfirmation(uint32_t);
static bool bmwHandleWarmup(uint32_t);
static bool bmwReconcileOrdinaryIntent(uint32_t);
static bool bmwSelectedSport(uint32_t);
'''
cases=r'''
static void drive(float v,uint16_t rpm,uint8_t mode,float pedal=0,uint16_t accel=0x7f00,uint32_t dt=400){
 testNow+=dt;car.speed=v;car.rpmRaw=rpm;
 if(realGlide && rpm>100)bmwObs.fuelTotalUl+=(uint64_t)(v*dt/3600000.0*mockFuelL100/100.0*1e6);
 car.acceleratorPedalCandidatePct=pedal;longAccelRaw=accel;
 lastPedalOk=lastLongAccelOk=lastRpmOk=lastSpeedOk=lastOdoOk=lastSocOk=testNow;
 bmwObs.coolant.lastMs=bmwObs.ambient.lastMs=testNow;lin08LastValidMs=testNow;lin08LastReplyUs=esp_timer_get_time();
 ++lin08RxSerial;lin08NeutralRun.observe(true,true);
 feedback.observe(mode,testNow);
 if(!lin08CommandActive && lin08Verify.result==BmwLinModeVerify::TX)
   lin08Verify.completed(testNow,feedback,lin08Injected-tx0);
 lin08Verify.poll(testNow,feedback,lin08RxSerial);
 runDecisionEngine();
 autoLinTick();
}
static void finish(unsigned n){lin08Injected+=n;lin08CommandActive=false;}
static void setup(uint8_t mode, float speed,uint16_t rpm){
 testNow+=10000;feedback=BmwLinModeFeedback();lin08Verify=BmwLinModeVerify();lin08NeutralRun.clear();
 lin08CommandActive=false;lin08PhysicalLast.data[2]=0;lin08PhysicalPressSerial=0;
 lin08RxSerial++;lin08Injected=0;requests=0;autoLinTransmitted=autoLinFailures=0;
 bmwBootSync.pending=false;vehicleSession=SESSION_AWAKE;
 car.soc=40;car.speed=speed;car.rpmRaw=rpm;car.socValid=car.rpmValid=car.speedValid=car.odoValid=true;
 algo.request=mode==0x23?REQUEST_SPORT:REQUEST_EV;algo.normalEvHysteresis=algo.normalSportHysteresis=false;
 algo.vEv=12;algo.vSport=20;algo.trafficState=TRAFFIC_FLUID;algo.eSoc=1;
 bmwModeIntent.clear();bmwEvPrep.reset();bmwEvMotion.reset();bmwEvAfterReturn.reset();
 bmwSportEntry.reset();speedDowntrend.reset();driverAcceleration.reset();normalIceIntent.reset();launchIceIntent.reset();
 launchManeuver.reset();launchEvActive=launchThresholdPairActive=false;bmwWarmup.reset();stopTrafficRecovery.reset();bmwObs.coolant.c=95;bmwObs.ambient.c=3.5;algo.vSportNormal=20;
 glideTrialState=GLIDE_IDLE;evEconomyLatch=false;evEconomyNetEligible=false;wakeProcessingPending=false;
 realGlide=false;glideHistory.reset();evEconomyExitSinceMs=0;bmwObs.fuelTotalUl=0;bmwObs.fuelGaps=0;car.hvValid=true;car.hvPowerKw=-5;mockFuelL100=1;
 lin08StableCounter=8;autoLinStart();
 for(int i=0;i<9;i++)drive(speed,rpm,mode);
}
int main(){
 // A fully qualified ordinary EV request is blocked by physical LIN;
 // speed rebounds above V_EV but remains below V_SPORT. It must not TX.
 setup(0x23,15,1500);lin08StableCounter=0;
 for(int i=0;i<16;i++)drive(10,1500,0x23);
 assert(algo.request==REQUEST_EV && bmwModeIntent.qualified && requests==0);
 lin08StableCounter=8; drive(16,1500,0x23,25,33306);
 assert(requests==0 && algo.request==REQUEST_SPORT && !bmwModeIntent.qualified);
 for(int i=0;i<16;i++)drive(16,1500,0x23);assert(requests==0);
 // Mirror: V_SPORT falls back before first transmission, no stale start.
 setup(0x43,15,0);lin08StableCounter=0;
 for(int i=0;i<16;i++)drive(25,0,0x43);
 assert(algo.request==REQUEST_SPORT && bmwModeIntent.qualified && requests==0);
 lin08StableCounter=8;drive(18,0,0x43);
 assert(requests==0 && algo.request==REQUEST_EV);
 // Retry while the original threshold expires; no rearming from a stale request.
 for(bool sport:{false,true}){
   uint8_t mode=sport?0x43:0x23;uint16_t rpm=sport?0:1500;
   setup(mode,15,rpm);
   for(int i=0;i<16 && requests==0;i++)drive(sport?25:10,rpm,mode);
   assert(requests==1 && autoLinPending);finish(1);
   for(int i=0;i<10;i++)drive(sport?25:10,rpm,mode);
   assert(lin08Verify.failed() && requests==1);
   for(int i=0;i<15;i++)drive(sport?18:16,rpm,mode);
   assert(requests==1 && !autoLinPending && !bmwModeIntent.qualified);
 }
 // Actual early return: COMP already confirmed and real ICE still running.
 // Wait through 5 s opposite guard; brief neutral speed at > V_EV does
 // not undo SPORT. Expected first PID49 SPORT is not fresh (100 ms).
 setup(0x43,14,1500);
 bmwEvConfirmation.confirmedComfort(testNow,true,true);
 autoLinIceGuard.sentAuto(false,testNow);
 bmwAdaptiveEv.onAutoComfort(testNow,true,true);
 for(int i=0;i<4;i++)drive(15+i,1500,0x43,25,33306);
 assert(bmwEvConfirmation.state==BmwEvConfirmation::RETURN_SPORT);
 for(int i=0;i<10;i++)drive(18,1500,0x43);
 assert(requests==1 && autoLinPending && autoLinPendingWasEvReturn);
 finish(3);
 drive(19,1500,0x23,25,33306);
 assert(!feedback.fresh(testNow) && algo.request==REQUEST_SPORT && autoLinPending);
 drive(20,1500,0x23,25,33306);
 drive(21,1500,0x23,25,33306);
 drive(22,1500,0x23,25,33306);
 assert(!autoLinPending && autoLinTransmitted==1 && bmwEvAfterReturn.active);
 for(int i=0;i<20;i++)drive(24,1500,0x23);
 assert(requests==1 && bmwEvAfterReturn.active);
 // New decline may re-enter EV only after the full (adaptive) preparation.
 for(int i=0;i<4;i++)drive(16-i*2,1500,0x23);
 assert(requests==1);
 for(int i=0;i<24 && requests==1;i++)drive(9,1500,0x23);
 assert(requests==2 && lastMode==0x43);
 // If return conditions disappear during the guard, don't send it.
 setup(0x43,13,1500);bmwEvConfirmation.confirmedComfort(testNow,true,true);
 autoLinIceGuard.sentAuto(false,testNow);
 for(int i=0;i<4;i++)drive(14+i,1500,0x43,25,33306);
 assert(bmwEvConfirmation.state==BmwEvConfirmation::RETURN_SPORT);
 for(int i=0;i<12;i++)drive(i<4?12-i:9,1500,0x43);
 assert(requests==0 && bmwEvConfirmation.state==BmwEvConfirmation::WAIT_EV);
 // Original normal EV evidence must survive first unstable PID49 and a
 // changed decision classification after TX, all the way to adaptive feedback.
 setup(0x23,15,1500);autoLinKnown=true;autoLinRequested=REQUEST_SPORT;
 for(int i=0;i<16 && requests==0;i++)drive(10,1500,0x23);
 assert(requests==1 && autoLinPendingNormalEv && autoLinPendingWasAutoSport);
 finish(3);
 drive(11,1500,0x43,25,33306);
 assert(!feedback.fresh(testNow) && autoLinPending);
 drive(13,1500,0x43,25,33306);
 drive(15,1500,0x43,25,33306);
 assert(autoLinTransmitted==1 && bmwAdaptiveEv.evaluating);
 drive(17,1500,0x43,25,33306);
 drive(19,1500,0x43,25,33306);
 assert(bmwAdaptiveEv.earlyReversals==1 && bmwAdaptiveEv.caution>0);
 // If actual mode never changes, continuous qualified condition cannot
 // authorize more than 3 attempts; fresh condition episode enables again.
 setup(0x43,15,0);
 for(int i=0;i<16 && requests==0;i++)drive(25,0,0x43);
 for(int attempt=1;attempt<=3;attempt++){
   assert(requests==attempt && autoLinPending);finish(1);
   for(int i=0;i<16;i++)drive(25,0,0x43);
 }
 for(int i=0;i<100;i++)drive(25,0,0x43);
 assert(requests==3 && !autoLinPending && !strcmp(autoLinState,"RETRY_LIMIT"));
 drive(18,0,0x43);assert(requests==3);
 for(int i=0;i<16 && requests==3;i++)drive(25,0,0x43);
 assert(requests==4 && autoLinPending);
 // If ordinary TX is still active, invalidate at the output point.
 setup(0x43,15,0);
 for(int i=0;i<16 && requests==0;i++)drive(25,0,0x43);
 assert(lin08CommandActive && autoLinPending);drive(18,0,0x43);
 assert(!lin08CommandActive && autoLinPending && requests==1);
 for(int i=0;i<20;i++)drive(18,0,0x43);
 assert(requests==1 && !autoLinPending);
 // JAM arrives during an early SPORT pulse. Cancel remaining slots;
 // if the partial effect was SPORT, acknowledge it before allowing JAM EV.
 setup(0x43,13,1500);bmwEvConfirmation.confirmedComfort(testNow,true,true);
 for(int i=0;i<6 && requests==0;i++)drive(14+i,1500,0x43,25,33306);
 assert(requests==1 && autoLinPendingWasEvReturn);algo.trafficState=TRAFFIC_JAM;
 drive(18,1500,0x43);
 assert(!lin08CommandActive && autoLinPending && requests==1);
 drive(18,1500,0x23);drive(18,1500,0x23);drive(18,1500,0x23);
 assert(autoLinTransmitted==1 && !autoLinPending);
 drive(18,1500,0x23);assert(!bmwEvAfterReturn.active && requests==1);
 for(int i=0;i<15 && requests==1;i++)drive(18,1500,0x23);
 assert(requests==2 && lastMode==0x43);
 // High priority JAM and warmup stationary hold remain authoritative.
 setup(0x23,18,1500);algo.trafficState=TRAFFIC_JAM;drive(18,1500,0x23);
 assert(requests==1 && lastMode==0x43 && bmwModeIntent.kind==BmwModeIntent::JAM_EV);
 setup(0x43,10,1500);bmwObs.coolant.c=45;
 drive(0,1500,0x43);assert(requests==0 && bmwWarmup.holdStop);
 // Warmup launch crosses 15 then falls below while the first TX is blocked.
 setup(0x43,0,0);bmwObs.coolant.c=45;algo.trafficState=TRAFFIC_SLOW;drive(0,0,0x43);
 lin08StableCounter=0;drive(16,0,0x43);assert(bmwModeIntent.qualified && requests==0);
 lin08StableCounter=8;drive(10,0,0x43);assert(requests==0 && !bmwModeIntent.qualified);
 // Actual 24 Dec 20:21 context: 83 C, battery 100%, +49.9 SOC points,
 // ambient 3.5 C, a long stop whose pre-stop context was FLUID.
 setup(0x43,0,0);car.soc=100;algo.eSoc=49.9f;bmwObs.coolant.c=83;
 bmwAdaptiveEv.sportCaution=0;algo.vSportNormal=32;
 stopTrafficRecovery.capture(TRAFFIC_FLUID,-3.891f,.11f);
 algo.trafficState=TRAFFIC_STOP;drive(0,0,0x43);
 assert(fabs(algo.vSport-25.5f)<.01f && bmwWarmup.launch);
 algo.trafficState=TRAFFIC_FLUID;
 for(float v:{.812f,5.125f,9.312f,11.625f,14.172f,15.219f,15.422f,13.172f})
   {drive(v,0,0x43);assert(requests==0&&algo.request==REQUEST_EV);}
 // Reclassification during a frozen EV launch cannot lower its threshold.
 algo.trafficState=TRAFFIC_SLOW;drive(17,0,0x43);drive(25.4f,0,0x43);
 assert(requests==0&&fabs(algo.vSport-25.5f)<.01f);
 drive(25.5f,0,0x43);assert(requests==1&&lastMode==0x23);
 // If the request has not achieved SPORT and vehicle falls below threshold,
 // cancel outstanding slots and do not replay a stale SPORT pulse.
 drive(21,0,0x43);assert(!lin08CommandActive&&requests==1);
 // New launch in LENT or JAM retains 15 and the old warm-up behavior.
 for(auto state:{TRAFFIC_SLOW,TRAFFIC_JAM}){
   setup(0x43,0,0);car.soc=100;algo.eSoc=50;bmwObs.coolant.c=44;
   algo.trafficState=state;drive(0,0,0x43);
   assert(algo.vSport==15);drive(14.99f,0,0x43);assert(requests==0);
   drive(15,0,0x43);assert(requests==1&&lastMode==0x23);
 }
 // While moving without prior EV launch, WARMUP uses ordinary planned threshold;
 // it does not borrow the 255 km/h economy exception.
 setup(0x43,12,0);algo.vSportNormal=32;bmwObs.coolant.c=83;
 drive(15,0,0x43);assert(requests==0&&algo.vSport==32);
 drive(31.99f,0,0x43);assert(requests==0);drive(32,0,0x43);
 assert(requests==1&&lastMode==0x23);
 // ICE already running: unchanged hold at stop and through deceleration.
 setup(0x23,35,1500);bmwObs.coolant.c=83;drive(35,1500,0x23);
 drive(0,1500,0x23);assert(requests==0&&bmwWarmup.holdStop);
 drive(12,1500,0x23);assert(requests==0&&bmwWarmup.holding);
 // CAN invalid, no new output or stale confirmation.
 setup(0x43,15,0);car.speedValid=false;
 for(int i=0;i<20;i++)drive(25,0,0x43);
 assert(requests==0 && !bmwModeIntent.qualified);

 // NEW: original 18:15 early return holds SPORT indefinitely in 2.9.33.
 // Use the real glide functions AND real runDecisionEngine/AUTO-LIN.
 setup(0x23,55,2500);realGlide=true;bmwEvAfterReturn.arm();
 const uint32_t valleyStart=testNow;
 for(int i=0;i<37;++i){drive(55,2500,0x23);assert(requests==0&&glideTrialState==GLIDE_IDLE&&bmwEvAfterReturn.active);}
 for(int i=0;i<5 && !requests;++i)drive(55,2500,0x23);
 assert(testNow-valleyStart>=15000&&requests==1&&lastMode==0x43);
 assert(glideTrialState==GLIDE_EV_TRIAL&&bmwModeIntent.kind==BmwModeIntent::GLIDE_EV&&bmwEvAfterReturn.active);
 // TX has STARTED, but actual SPORT/PID49 is still confirmed.
 // The post-return guard must not overwrite/abort this independent trial.
 for(int i=0;i<2;++i){drive(55,2500,0x23);assert(algo.request==REQUEST_EV&&lin08CommandActive&&requests==1);}
 finish(3);
 for(int i=0;i<4;++i)drive(55,2200,0x43);
 assert(autoLinTransmitted==1&&!autoLinPending&&!bmwEvAfterReturn.active);
 for(int i=0;i<50&&glideTrialState==GLIDE_EV_TRIAL;++i)drive(55,0,0x43);
 assert(glideTrialState==GLIDE_IDLE&&evEconomyLatch&&evEconomyNetEligible&&requests==1);
 // The ordinary after-return rule wins if the independent fuel/speed
 // evidence is absent. Low HV alone is not downhill evidence in SPORT.
 setup(0x23,55,2500);realGlide=true;mockFuelL100=8;bmwEvAfterReturn.arm();
 for(int i=0;i<100;++i)drive(55,2500,0x23);
 assert(requests==0&&bmwEvAfterReturn.active&&glideTrialState==GLIDE_IDLE);
 // Fresh real SPORT observations at urban crawl, cold/JAM and physical
 // priority never promote the new exception.
 setup(0x23,18,1500);realGlide=true;bmwEvAfterReturn.arm();
 for(int i=0;i<100;++i)drive(18,1500,0x23);
 assert(requests==0&&glideTrialState==GLIDE_IDLE);
 setup(0x23,55,2500);realGlide=true;bmwEvAfterReturn.arm();algo.trafficState=TRAFFIC_JAM;
 for(int i=0;i<100;++i)drive(55,2500,0x23);
 assert(requests==0&&glideTrialState==GLIDE_IDLE);
 setup(0x23,55,2500);realGlide=true;bmwEvAfterReturn.arm();bmwObs.coolant.c=45;
 for(int i=0;i<100;++i)drive(55,2500,0x23);
 assert(requests==0&&glideTrialState==GLIDE_IDLE&&bmwWarmup.holding);
 // A failed independent trial may not release the urban protection;
 // no retry before the original 60 s cooldown, even with eligible speed.
 setup(0x23,55,2500);realGlide=true;bmwEvAfterReturn.arm();
 lin08StableCounter=0;
 for(int i=0;i<100 && glideTrialState!=GLIDE_EV_TRIAL;++i)drive(55,2500,0x23);
 assert(glideTrialState==GLIDE_EV_TRIAL&&requests==0&&bmwEvAfterReturn.active);
 for(int i=0;i<60;++i)drive(55,2500,0x23);
 assert(glideTrialState==GLIDE_COOLDOWN&&requests==0&&bmwEvAfterReturn.active&&algo.request==REQUEST_SPORT);
 puts("PASS integrated actual sketch: urban regressions, PID49, post-return valley entry, trial survival, failure/cooldown, JAM, WARMUP, invalid CAN");
}
'''
with tempfile.TemporaryDirectory() as tmp:
    path=Path(tmp)/'integrated.cpp'
    constants=ino[ino.index('static constexpr float GLIDE_FUEL_MAX_L100'):ino.index('// Traffic classification / stop detection.')]
    observations=ino[ino.index('void updateGlideObservations() {'):ino.index('// -------------------------- Propulsion-demand adapter')].replace('void updateGlideObservations() {','void updateGlideObservationsReal() {',1)
    trial=ino[ino.index('void updateGlideTrialState() {'):ino.index('// -------------------------- Energy manager')].replace('void updateGlideTrialState() {','void updateGlideTrialStateReal() {',1)
    feedback=ino[ino.index('uint8_t bmwModeConfirmedForGlide() {'):ino.index('// Manual MQTT controls')]
    path.write_text(base+stub+launch+constants+feedback+observations+trial+dec+bridge+cases)
    exe=Path(tmp)/'integrated'
    subprocess.run(['g++','-std=c++17','-I',str(root/'tests'),str(path),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
