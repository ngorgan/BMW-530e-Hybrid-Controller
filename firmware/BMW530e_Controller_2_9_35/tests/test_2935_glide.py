"""Compile the real glide functions and real PID49 feedback, with mock inputs."""
from pathlib import Path
import tempfile, subprocess
root=Path(__file__).resolve().parents[1]
ino=(root/'BMW530e_Controller_2_9_35.ino').read_text()
a=ino.index('void updateGlideObservations() {')
b=ino.index('// -------------------------- Propulsion-demand adapter',a)
c=ino.index('void updateGlideTrialState() {')
d=ino.index('// -------------------------- Energy manager',c)
e=ino.index('uint8_t bmwModeConfirmedForGlide() {')
f=ino.index('// Manual MQTT controls',e)
constants=ino[ino.index('static constexpr float GLIDE_FUEL_MAX_L100'):ino.index('// Traffic classification / stop detection.')]
prefix=r'''
#include <cassert>
#include <cmath>
#include <string>
#include <iostream>
#include "BMW_GlideLogic.h"
#include "BMW_LinModeFeedback.h"
#include "BMW_ModeIntent.h"
using String=std::string;
// String constructor needed for the real reason counter.
class TestString : public std::string {
public:
 using std::string::string;
 TestString(const std::string& s):std::string(s){}
 TestString():std::string(){}
 explicit TestString(uint32_t n):std::string(std::to_string(n)){}
};
#define String TestString
enum RequestedMode {REQUEST_EV,REQUEST_SPORT};
enum Session {SESSION_SLEEP,SESSION_AWAKE};
enum TrafficState {TRAFFIC_FLUID,TRAFFIC_SLOW,TRAFFIC_JAM,TRAFFIC_STOP};
enum GlideTrialState {GLIDE_IDLE,GLIDE_EV_TRIAL,GLIDE_COOLDOWN};
uint32_t t=0;
uint32_t millis(){return t;}
Session vehicleSession=SESSION_AWAKE;
struct {bool speedValid=true,rpmValid=true,hvValid=true;float speed=70,hvPowerKw=0;} car;
struct {bool iceOn=true;RequestedMode request=REQUEST_SPORT;TrafficState trafficState=TRAFFIC_FLUID;String reason;} algo;
struct {uint64_t fuelTotalUl=0;uint32_t fuelGaps=0;bool valid=true;bool fuelFresh(uint32_t){return valid;}} bmwObs;
bool autoLinEnabled=true,autoLinPending=false,autoLinKnown=false,lin08CommandActive=false,
 autoLinPostPress=false,autoLinPhysicalHeld=false,remoteLinInFlightActive=false,lin08ManualActive=false;
struct {bool active=false;} autoLinRecovery;
struct {bool inhibited=false;} autoLinSocGate;
struct {uint8_t data[3]={};} lin08PhysicalLast;
BmwLinModeFeedback feedback;
BmwLinModeFeedback lin3FeedbackSnapshot(){return feedback;}
BmwLinModeVerify lin08Verify;
BmwGlideHistory glideHistory;
GlideTrialState glideTrialState=GLIDE_IDLE;
uint32_t glideTrialStartedMs=0,glideCooldownUntilMs=0,evEconomyExitSinceMs=0;
String glideStatus;
bool evEconomyLatch=false,evEconomyNetEligible=false;
struct{void reset(){}} bmwSportEntry,bmwEvPrep;
void setRequest(RequestedMode r,const String& why,bool,bool,BmwModeIntent::Kind){
 algo.request=r;algo.reason=why;
}
uint8_t bmwModeConfirmedForGlide();
'''
cases=r'''
static void sample(uint8_t mode,bool ice,float kv,uint32_t step=1000){
 t+=step;feedback.observe(mode,t-120);feedback.observe(mode,t);
 algo.iceOn=ice;car.hvPowerKw=kv;
 if(ice)bmwObs.fuelTotalUl+=200; // about 1 L/100 km at 70 km/h
 updateGlideObservations();updateEvEconomyLatch();updateGlideTrialState();
}
int main(){
 // A real failed, zero-frame COMFORT transaction did not change actual SPORT.
 feedback.observe(0x23,1000);feedback.observe(0x23,1200);t=1200;
 lin08Verify.begin(0x43,feedback);assert(bmwModeConfirmedForGlide()==0);
 lin08Verify.completed(t,feedback,0);
 for(int i=0;i<4;i++){t+=1000;feedback.observe(0x23,t);lin08Verify.poll(t,feedback,0);}
 assert(lin08Verify.result==BmwLinModeVerify::UNCHANGED);
 assert(!autoLinKnown && bmwModeConfirmedForGlide()==0x23);
 autoLinEnabled=false;assert(!bmwModeConfirmedForGlide());autoLinEnabled=true;
 autoLinPending=true;assert(!bmwModeConfirmedForGlide());autoLinPending=false;
 lin08PhysicalLast.data[2]=32;assert(!bmwModeConfirmedForGlide());lin08PhysicalLast.data[2]=0;
 autoLinPostPress=true;assert(!bmwModeConfirmedForGlide());autoLinPostPress=false;
 autoLinRecovery.active=true;assert(!bmwModeConfirmedForGlide());autoLinRecovery.active=false;
 lin08CommandActive=true;assert(!bmwModeConfirmedForGlide());lin08CommandActive=false;
 t+=1300;assert(!bmwModeConfirmedForGlide()); // stale, never infer from RPM
 // Fifteen uninterrupted seconds of actual SPORT+ICE, no AUTO history needed.
 for(int i=0;i<15;i++){sample(0x23,true,-3);assert(glideTrialState==GLIDE_IDLE);}
 sample(0x23,true,-3);assert(glideTrialState==GLIDE_EV_TRIAL && algo.request==REQUEST_EV);
 // Confirm actual COMFORT with genuine ICE stop. Alternating +/- 8 kW gives
 // net ~0 but gross ~5.7 kWh/100 km. Net alternative accepts the real descent.
 for(int i=0;i<16;i++)sample(0x43,false,i%2?8:-8);
 assert(glideTrialState==GLIDE_IDLE && evEconomyLatch && evEconomyNetEligible);
 for(int i=0;i<12;i++)sample(0x43,false,i%2?8:-8);
 assert(evEconomyLatch && evEconomyNetEligible);
 // Sustained real load is not hidden by historic regen. Nine-second exit
 // confirmation (after the seven-second rolling window becomes expensive).
 for(int i=0;i<23;i++)sample(0x43,false,12);
 assert(!evEconomyLatch && !evEconomyNetEligible);
 // Ordinary urban EV, no prior verified valley trial: gross only.
 glideHistory.reset();glideTrialState=GLIDE_IDLE;algo.request=REQUEST_EV;
 for(int i=0;i<16;i++)sample(0x43,false,i%2?8:-8);
 assert(!evEconomyLatch && !evEconomyNetEligible);
 // Invalid data clears economy and evidence completely.
 evEconomyLatch=evEconomyNetEligible=true;car.hvValid=false;updateGlideObservations();
 assert(!evEconomyLatch && !evEconomyNetEligible && glideHistory.count==0);
 // Net cannot be borrowed from ICE or mixed propulsion, or an unconfirmed
 // COMFORT mode. Heavy positive draw cannot be hidden behind regeneration.
 BmwGlideHistory h;BmwGlideWindow w;
 for(int i=0;i<=7;i++)h.push(i*1000,70,i%2?30:-30,0,0,false,false,true);
 assert(h.window(7000,7000,w) && w.netKwh100<3 && w.evKwh100>15);
 assert(!BmwGlideHistory::evEconomical(w,3,true));
 h.reset();
 for(int i=0;i<=7;i++)h.push(i*1000,70,i%2?8:-8,0,0,i==3,false,true);
 assert(h.window(7000,7000,w) && !BmwGlideHistory::evEconomical(w,3,true));
 h.reset();
 for(int i=0;i<=7;i++){h.push(i*1000,70,i%2?8:-8,0,0,false,false,true);
  if(i==6)h.push(i*1000+100,70,0,0,0,false,false,false);}
 assert(h.window(7000,7000,w) && !w.allComfortEv && !BmwGlideHistory::evEconomical(w,3,true));
 h.reset();
 for(int i=0;i<=15;i++){h.push(i*1000,70,0,0,0,true,true);
  if(i==14)h.push(14100,70,0,0,0,true,false);}
 assert(!h.sportIceObservedFor(15000,15000));

 // A previously successful valley trial, with continuous genuine COMFORT,
 // can preserve the economy decision through the 18:37:58 bend.
 auto successfulValley=[](){
   car.hvValid=true;car.speed=55;algo.trafficState=TRAFFIC_FLUID;
   glideHistory.reset();glideTrialState=GLIDE_IDLE;algo.request=REQUEST_SPORT;
   evEconomyLatch=evEconomyNetEligible=false;evEconomyExitSinceMs=0;
   for(int i=0;i<16;++i)sample(0x23,true,-3);
   assert(glideTrialState==GLIDE_EV_TRIAL);
   for(int i=0;i<16;++i)sample(0x43,false,-5);
   assert(evEconomyLatch && evEconomyNetEligible);
 };
 successfulValley();
 for(float v:{24.f,19.5f,18.f,15.8f,16.5f,19.f,21.f,27.f,42.f,55.f}){
   car.speed=v;sample(0x43,false,-3);
   assert(evEconomyLatch && evEconomyNetEligible);
 }
 // Low speed cannot continue indefinitely, even with zero consumption.
 successfulValley();car.speed=18;
 for(int i=0;i<8;i++){sample(0x43,false,0);assert(evEconomyLatch);}
 sample(0x43,false,0);assert(!evEconomyLatch&&!evEconomyNetEligible);
 // Below 15, ICE, manual priority, invalid HV, traffic jam all revoke
 // the relaxed path immediately; no fresh valley entry at 18 km/h.
 successfulValley();car.speed=14.9;sample(0x43,false,-5);assert(!evEconomyLatch);
 successfulValley();car.speed=18;sample(0x43,true,-5);assert(!evEconomyLatch);
 successfulValley();car.speed=18;lin08PhysicalLast.data[2]=32;
 sample(0x43,false,-5);assert(!evEconomyLatch);lin08PhysicalLast.data[2]=0;
 successfulValley();car.speed=18;car.hvValid=false;updateGlideObservations();updateEvEconomyLatch();
 assert(!evEconomyLatch&&glideHistory.count==0);
 successfulValley();car.speed=18;algo.trafficState=TRAFFIC_JAM;
 sample(0x43,false,-5);assert(!evEconomyLatch);algo.trafficState=TRAFFIC_FLUID;
 // Ordinary EV latch (including manually selected COMFORT) is unchanged.
 glideHistory.reset();glideTrialState=GLIDE_IDLE;algo.request=REQUEST_EV;
 car.speed=50;for(int i=0;i<16;++i)sample(0x43,false,-3);
 assert(evEconomyLatch&&!evEconomyNetEligible);
 car.speed=18;sample(0x43,false,-3);assert(!evEconomyLatch);
 // Strict 15s valley entry still rejects low speeds including an unsampled
 // brief dip; only the continuing-window evidence can stay continuous.
 h.reset();
 for(int i=0;i<=15;++i){h.push(i*1000,50,0,0,0,true,true);
  if(i==14)h.push(14100,18,0,0,0,true,true);}
 assert(!h.sportIceObservedFor(15000,15000));
 h.reset();
 for(int i=0;i<=7;++i){h.push(i*1000,50,0,0,0,false,false,true);
  if(i==6)h.push(6100,18,0,0,0,false,false,true);}
 assert(h.window(7000,7000,w)&&!w.allComfortEv);
 assert(h.window(7000,7000,w,BMW_GLIDE_CONTINUE_MIN_KMH)&&w.allComfortEv);
 std::cout<<"PASS 2.9.35 real glide functions: cancelled TX, fresh PID49, 15 s, actual COMFORT/RPM, net-only trial/hold, urban unchanged, heavy draw, gaps and invalid CAN\n";
}
'''
with tempfile.TemporaryDirectory() as tmp:
    path=Path(tmp)/'glide.cpp';exe=Path(tmp)/'glide'
    path.write_text(prefix+constants+ino[e:f]+ino[a:b]+ino[c:d]+cases)
    subprocess.run(['g++','-std=c++17','-I',str(root),str(path),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
