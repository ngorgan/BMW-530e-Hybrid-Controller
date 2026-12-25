// Host-side deterministic tests for BMW_AutoLin.h. No hardware or LIN TX.
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iostream>
#include <string>
#include <unordered_map>
using std::isfinite;
static uint32_t testNow=100000;
static uint32_t millis(){return testNow;}
static uint64_t esp_timer_get_time(){return (uint64_t)testNow*1000;}
enum RequestedMode{REQUEST_EV,REQUEST_SPORT};
enum VehicleSessionState{SESSION_UNKNOWN,SESSION_AWAKE,SESSION_SLEEP};
static VehicleSessionState vehicleSession=SESSION_AWAKE;
static bool wakeProcessingPending=false;
struct {bool speedValid=true,socValid=true,odoValid=true,rpmValid=true; float speed=0,soc=40; uint16_t rpmRaw=0; } car;
struct {RequestedMode request=REQUEST_EV;bool normalEvHysteresis=true,normalSportHysteresis=false;float vEv=12,vSport=20;} algo;
static bool evEconomyLatch=false;
static bool otaPendingVerify=false,otaUploadInProgress=false,otaHandleOpen=false,remoteOtaBusy=false,remoteLinResetPending=false;
static uint32_t otaRestartAtMs=0;
static bool lin2Active=true,lin3Ready=true,lin3HwReady=true,linTraceActive=false,remoteLinInFlightActive=false;
static uint32_t linTraceCount=0;
static uint32_t linTraceBuffered(){return linTraceCount;}
static uint32_t lin08LastReplyUs=0;
static uint32_t lin08RxSerial=1,lin08Injected=0,lin08LastValidMs=100000;
static uint32_t lin08PhysicalPressSerial=0,lin08VerifyPhysical0=0,tx0=0;
static bool lin08ManualActive=false;
#include "../BMW_LinModeFeedback.h"
static BmwLinModeFeedback feedback;
static BmwLinModeVerify lin08Verify;
static BmwLinNeutralRun lin08NeutralRun;
static BmwLinModeFeedback lin3FeedbackSnapshot(){return feedback;}
// Legacy auto-LIN regression runs with already-synchronized boot context.
// The dedicated 2.7.27 boot test validates the new output-suppression gate.
struct BootSyncMock {bool pending=false;};
static BootSyncMock bmwBootSync;
static uint32_t lin3BridgeFaults=0,lin08WatchdogTrips=0;
// Additional validated LIN and CAN observations used by Shadow 2.7.31 recovery.
static uint32_t lastRpmOk=100000, lin08WatchdogStage=0,lin08WatchdogGateAgeUs=0;
static constexpr uint32_t FRESH_RPM_MS=500;
static constexpr uint32_t FRESH_SPEED_MS=800,FRESH_SOC_MS=5000,FRESH_ODO_MS=120000;
static uint32_t lastSpeedOk=100000,lastSocOk=100000,lastOdoOk=100000;
static bool lin3BridgeRecoveryPending=false,lin2OverrideBusy=false,lin3SuppressForward=false;
static uint8_t lin3TimerStage=0;
static bool lin08CommandActive=false;
static uint8_t lin08StableCounter=8,lin2LastBreakMaster=1;
static uint32_t lin1Baud=19200;
struct {uint8_t data[8]{};} lin08PhysicalLast;
#include "../BMW_Lin08Protocol.h"
static uint8_t lastMode=0;static int requests=0;
static const char* lin08Request(uint8_t mode,const BmwLinModeFeedback* expected=nullptr){
  if(lin08CommandActive || lin08Verify.pending())return "busy";
  if(!feedback.fresh(testNow))return "NO_FRESH_PID49";
  if(feedback.mode==mode)return "BMW_ALREADY_SELECTED";
  if(expected && (expected->mode!=feedback.mode || expected->changes!=feedback.changes))return "PID49_CHANGED";
  const char* e=lin08Verify.retryBlock(testNow,feedback,lin08RxSerial,lin08NeutralRun.count);if(e)return e;
  lin08CommandActive=true;lastMode=mode;requests++;tx0=lin08Injected;
  lin08VerifyPhysical0=lin08PhysicalPressSerial;lin08Verify.begin(mode,feedback);
  return nullptr;
}
static void lin08Cancel(uint8_t){lin08CommandActive=false;}
#define HTTP_POST 1
struct FakeServer {
  std::unordered_map<std::string,std::function<void()>> handlers;
  int status=0;std::string message;
  void on(const char *name,int, std::function<void()> f){handlers[name]=f;}
  void send(int code,const char*,const char *s){status=code;message=s;}
  void call(const char *name){handlers.at(name)();}
} server;
// Host-only compatibility: Arduino provides strlcpy(), Ubuntu glibc may not.
static size_t shadow_test_strlcpy(char* dest, const char* src, size_t cap){
  const size_t n = strlen(src);
  if(cap){const size_t take = n < cap - 1 ? n : cap - 1; memcpy(dest,src,take);dest[take]='\0';}
  return n;
}
#define strlcpy shadow_test_strlcpy
#include "../BMW_AdaptiveEv.h"
static BmwAdaptiveEv bmwAdaptiveEv;
#include "../BMW_Warmup.h"
static BmwWarmup bmwWarmup;
#include "../BMW_ModeIntent.h"
#include "../BMW_EvTransition.h"
static BmwModeIntent bmwModeIntent;
static BmwEvMotion bmwEvMotion;
static BmwEvAfterReturn bmwEvAfterReturn;
static bool launchThresholdPairActive=false;
#include "../BMW_AutoLin.h"
#undef strlcpy
// Synthetic master reports every 400 ms, with a genuine independent selected mode.
static void tickAt(uint32_t time,uint8_t mode=0x43,bool report=true,bool qualified=true){
  bmwModeIntent.kind=BmwModeIntent::HOLD;bmwModeIntent.qualified=qualified;
  testNow=time;lin08LastValidMs=time;lin08LastReplyUs=(uint32_t)esp_timer_get_time();lastRpmOk=time;
  lastSpeedOk=lastSocOk=lastOdoOk=time;
  if(report)feedback.observe(mode,time);
  if(!lin08CommandActive && lin08Verify.result==BmwLinModeVerify::TX)
    lin08Verify.completed(time,feedback,lin08Injected-tx0);
  lin08Verify.poll(time,feedback,lin08RxSerial);
  autoLinTick();
}
static void finish(unsigned n){lin08Injected+=n;lin08CommandActive=false;}
static void setupCase(uint8_t actual=0x43,RequestedMode desired=REQUEST_SPORT,bool running=false){
  lin08StableCounter=8;
  wakeProcessingPending=false;
  bmwWarmup.reset();bmwModeIntent.clear();bmwEvAfterReturn.reset();
  testNow+=10000;feedback=BmwLinModeFeedback();lin08Verify=BmwLinModeVerify();lin08NeutralRun.clear();
  lin08CommandActive=false;lin08PhysicalLast.data[2]=0;lin08PhysicalPressSerial=0;
  lin08RxSerial++;lin08Injected=0;requests=0;autoLinTransmitted=autoLinFailures=0;
  bmwBootSync.pending=false;vehicleSession=SESSION_AWAKE;car.soc=40;car.speed=25;car.rpmRaw=running?1500:0;
  car.socValid=car.rpmValid=car.speedValid=car.odoValid=true;algo.request=desired;algo.normalSportHysteresis=false;
  autoLinStart();const auto begin=testNow;
  for(uint32_t t=begin;t<=begin+3200;t+=400)tickAt(t,actual);
}
int main(){
  setupCase();assert(requests==1 && autoLinPending && lastMode==0x23);
  finish(3);uint32_t t=testNow;
  tickAt(t+400);tickAt(t+800);assert(autoLinPending && autoLinTransmitted==0 && requests==1);
  tickAt(t+1200,0x23);tickAt(t+1600,0x23);
  assert(autoLinTransmitted==1 && autoLinKnown && !autoLinPending);
  for(uint32_t i=2000;i<=8000;i+=400)tickAt(t+i,0x23);
  assert(requests==1); // no repeated SPORT, even after local acknowledgement expires
  autoLinKnown=false;tickAt(t+8400,0x23);assert(requests==1);

  // Every tick here models at least one new coherent neutral physical frame.
  auto neutralTick=[](uint32_t t,uint8_t mode=0x43,bool report=true){
    ++lin08RxSerial;lin08NeutralRun.observe(true,true);tickAt(t,mode,report);
  };
  // The new explicit user contract supersedes the old unlimited retry test.
  // Three attempts in a single uninterrupted mismatch, no periodic rearm.
  setupCase(0x43,REQUEST_SPORT,true);assert(requests==1);
  for(int attempt=1;attempt<=3;++attempt){
    finish(1);t=testNow;
    for(uint32_t i=400;i<=3600;i+=400)neutralTick(t+i);
    assert(requests==attempt && !autoLinPending && autoLinTransmitted==0);
    uint32_t f=lin08Verify.failureMs;
    assert(lin08Verify.failed());
    neutralTick(f+400);neutralTick(f+800);assert(requests==attempt);
    neutralTick(f+1200);
    if(attempt<3)assert(requests==attempt+1 && autoLinPending && autoLinEnabled);
    else assert(requests==3 && !autoLinPending && !strcmp(autoLinState,"RETRY_LIMIT"));
  }
  t=testNow;
  for(uint32_t i=400;i<=60000;i+=400)neutralTick(t+i);
  assert(requests==3 && autoLinEnabled && !autoLinPending);
  // Genuine expiration and new authorization begin a fresh episode.
  ++lin08RxSerial;tickAt(testNow+400,0x43,true,false);
  assert(requests==3 && autoLinMismatchAttempts==0);
  neutralTick(testNow+400);assert(requests==4 && autoLinPending);
  finish(3);t=testNow;neutralTick(t+400);neutralTick(t+800,0x23);neutralTick(t+1200,0x23);
  assert(autoLinTransmitted==1 && requests==4 && !autoLinPending);
  for(uint32_t i=1600;i<=12000;i+=400)neutralTick(t+i,0x23);
  assert(requests==4);

  // Missing reports never authorize retries. After gap, require new stable
  // observations and three neutral frames, then recover without a new intent.
  setupCase();finish(1);t=testNow;neutralTick(t+400);
  for(uint32_t i=800;i<=6000;i+=400)neutralTick(t+i,0x43,false);
  assert(requests==1 && autoLinPending && autoLinTransmitted==0);
  for(uint32_t i=6400;i<=7200;i+=400)neutralTick(t+i);
  assert(requests==1 && !autoLinPending && lin08Verify.result==BmwLinModeVerify::CONFLICT);
  uint32_t fail=lin08Verify.failureMs;
  neutralTick(fail+400);neutralTick(fail+800);
  assert(requests==1);neutralTick(fail+1200);assert(requests==2 && autoLinPending);

  // Target appears briefly and vanishes: a conflict is not permission to
  // repeat blindly, but may be recovered with new stable feedback.
  setupCase();finish(1);t=testNow;neutralTick(t+400);neutralTick(t+800,0x23);
  for(uint32_t i=1200;i<=3600;i+=400)neutralTick(t+i,0x43);
  assert(requests==1 && lin08Verify.result==BmwLinModeVerify::CONFLICT);
  fail=lin08Verify.failureMs;
  neutralTick(fail+400,0x23);neutralTick(fail+800,0x23);
  neutralTick(fail+1200,0x23);assert(requests==1 && !autoLinPending);

  // Reversal during TX: cancel remaining substitutions, verify any partial
  // effect and never replay the obsolete target.
  setupCase();assert(requests==1 && lin08CommandActive);
  algo.request=REQUEST_EV;tickAt(testNow+400,0x43);
  assert(!lin08CommandActive && autoLinPending && requests==1);
  t=testNow;
  for(uint32_t i=400;i<=8000;i+=400)neutralTick(t+i,0x43);
  assert(requests==1 && !autoLinPending && autoLinEnabled);

  // Actual incident: SPORT remains selected, COMFORT requested for >57 s.
  // A partial sequence and PID49 gap must not latch the executor in standby.
  setupCase(0x23,REQUEST_EV,true);finish(1);t=testNow;neutralTick(t+400,0x23);
  for(uint32_t i=800;i<=6000;i+=400)neutralTick(t+i,0x23,false);
  for(uint32_t i=6400;i<=8400;i+=400)neutralTick(t+i,0x23);
  assert(requests==2 && lastMode==0x43 && autoLinEnabled);
  finish(3);t=testNow;neutralTick(t+400,0x23);neutralTick(t+800,0x43);neutralTick(t+1200,0x43);
  assert(autoLinTransmitted==1 && requests==2);

  // Already in SPORT: no pulse regardless of RPM, known flag or boot memory.
  setupCase(0x23,REQUEST_SPORT,false);assert(requests==0);
  tickAt(testNow+400,0x23);assert(!strcmp(autoLinState,"SPORT_HOLD"));

  // Ordinary physical input never latches authority. No confirmation of
  // the driver's requested mode is required: after neutral and fresh PID49,
  // the current algorithm request can execute even if BMW remained in COMFORT.
  setupCase(0x43,REQUEST_EV);assert(autoLinEnabled && requests==0);
  ++lin08RxSerial;tickAt(testNow+80,0x43);
  lin08PhysicalLast.data[2]=BMW_LIN08_SPORT_A;++lin08RxSerial;++lin08PhysicalPressSerial;
  tickAt(testNow+80,0x43);
  lin08PhysicalLast.data[2]=BMW_LIN08_SPORT_B;++lin08RxSerial;++lin08PhysicalPressSerial;
  tickAt(testNow+80,0x43);assert(autoLinEnabled && requests==0);
  lin08PhysicalLast.data[2]=0;++lin08RxSerial;tickAt(testNow+80,0x43);
  algo.request=REQUEST_SPORT;
  tickAt(testNow+80,0x43);assert(autoLinEnabled && requests==1);

  // No output when feedback is stale, regardless of demand.
  setupCase(0x43,REQUEST_EV);assert(requests==0);algo.request=REQUEST_SPORT;
  tickAt(testNow+2000,0x43,false);assert(requests==0);
  // 2.9.3: bad physical PID08 cannot generate false WAIT_LIN if BMW
  // already selected the required mode. It must still prohibit TX on mismatch.
  setupCase(0x23,REQUEST_SPORT);lin08StableCounter=1;
  tickAt(testNow+400,0x23);assert(requests==0 && !strcmp(autoLinState,"SPORT_HOLD"));
  setupCase(0x43,REQUEST_EV);lin08StableCounter=0;
  tickAt(testNow+400,0x43);assert(requests==0 && !strcmp(autoLinState,"MONITOR"));
  algo.request=REQUEST_SPORT;
  linWaitDiag=BmwLinWaitDiagnostics();
  tickAt(testNow+400,0x43);assert(requests==0 && !strcmp(autoLinState,"WAIT_LIN"));
  assert(linWaitDiag.mask==32 && linWaitDiag.episodes==1);
  tickAt(testNow+400,0x43);assert(requests==0 && linWaitDiag.elapsed(testNow)==400);
  lin08StableCounter=3;
  tickAt(testNow+400,0x43);assert(requests==1 && autoLinPending && !linWaitDiag.active);
  assert(linWaitDiag.elapsed(testNow)==800);
  lin08StableCounter=8;
  // No fresh feedback must not be reported as a physical PID08 wait.
  setupCase(0x43,REQUEST_EV);algo.request=REQUEST_SPORT;lin08StableCounter=0;
  tickAt(testNow+2000,0x43,false);assert(requests==0 && !strcmp(autoLinState,"WAIT_PID49"));
  lin08StableCounter=8;
  // Feedback-only ECO is a normal mode mismatch, including at startup.
  setupCase(0x63,REQUEST_SPORT);
  assert(autoLinEnabled && requests==1 && lastMode==0x23);
  setupCase(0x63,REQUEST_EV);
  assert(autoLinEnabled && requests==1 && lastMode==0x43);
  // No automatic output until fresh initial RPM has been observed.
  setupCase(0x43,REQUEST_EV);bmwBootSync.pending=true;algo.request=REQUEST_SPORT;
  tickAt(testNow+400,0x63);tickAt(testNow+400,0x63);
  assert(requests==0 && !strcmp(autoLinState,"MONITOR_BOOT"));
  bmwBootSync.pending=false;tickAt(testNow+400,0x63);
  assert(requests==1 && lastMode==0x23);
  // Bridge-only is toggled by the exact physical gesture, including without
  // CAN or PID49. It blocks ALL virtual origins; the next gesture restores AUTO.
  auto frame=[](uint8_t d2,uint8_t mode=0x43){
    lin08PhysicalLast.data[2]=d2;++lin08RxSerial;
    if(d2)++lin08PhysicalPressSerial;
    tickAt(testNow+80,mode);
  };
  auto gesture=[&](){
    frame(0);frame(BMW_LIN08_SPORT_A);frame(BMW_LIN08_SPORT_B);frame(0);
    frame(BMW_LIN08_COMFORT_A);frame(BMW_LIN08_COMFORT_B);frame(0);
    frame(BMW_LIN08_ECO_A);frame(BMW_LIN08_ECO_B);frame(0);
  };
  setupCase(0x43,REQUEST_EV);frame(0);frame(BMW_LIN08_ECO_A);frame(BMW_LIN08_ECO_B);frame(0);
  assert(autoLinEnabled && autoLinGesture.completed==0);
  gesture();assert(!autoLinEnabled && autoLinGesture.completed==1 && autoLinVirtualBlocked());
  algo.request=REQUEST_SPORT;t=testNow;
  for(uint32_t i=400;i<=10000;i+=400)tickAt(t+i,0x43);
  assert(requests==0 && !strcmp(autoLinState,"BRIDGE_ONLY"));
  autoLinRegisterRoutes();server.call("/auto/start");assert(server.status==409 && !autoLinEnabled);
  autoLinCancelTx("test CANCEL");assert(!autoLinEnabled);
  vehicleSession=SESSION_SLEEP;autoLinSessionSleep(testNow);
  vehicleSession=SESSION_AWAKE;autoLinSessionWake(testNow);assert(!autoLinEnabled);
  car.speedValid=car.socValid=false;gesture();assert(autoLinEnabled && autoLinGesture.completed==2);
  assert(requests==0); // enabled is not authorization to transmit invalid CAN
  car.speedValid=car.socValid=true;t=testNow;
  for(uint32_t i=400;i<=4000;i+=400)tickAt(t+i,0x43);
  assert(requests==1);
  setupCase(0x43,REQUEST_EV);server.call("/auto/stop");assert(server.status==409 && autoLinEnabled);
  autoLinCancelTx("test CANCEL");assert(autoLinEnabled);
  // LOW_SOC remains an independent technical gate, not a standby latch.
  car.soc=5;tickAt(testNow+400,0x43);
  assert(autoLinSocGate.inhibited && autoLinEnabled && requests==0);
  car.soc=8;tickAt(testNow+400,0x43);assert(autoLinRecovery.active);
  algo.request=REQUEST_SPORT;car.socValid=false;tickAt(testNow+400,0x43);
  assert(!autoLinRecovery.healthyStarted && !strcmp(autoLinState,"WAIT_SOC") && requests==0);
  car.socValid=true;t=testNow;
  for(uint32_t i=400;i<=3200;i+=400)tickAt(t+i,0x43);
  assert(autoLinRecovery.active && requests==0);
  tickAt(t+3600,0x43);assert(!autoLinRecovery.active && requests==0);
  tickAt(t+4000,0x43);assert(requests==1);
  // Unqualified value does not latch LOW_SOC or allow a pending AUTO pulse.
  setupCase();assert(autoLinPending);car.soc=0;car.socValid=false;
  tickAt(testNow+400,0x43);assert(!autoLinPending && !lin08CommandActive && !autoLinSocGate.inhibited && !strcmp(autoLinState,"WAIT_SOC"));
  // 2.9.5: verified AUTO SPORT->COMFORT with real ICE starts WAIT_EV.
  setupCase(0x23,REQUEST_EV,true);assert(requests==1 && autoLinPending);
  finish(3);t=testNow;
  tickAt(t+400,0x23);tickAt(t+800,0x43);tickAt(t+1200,0x43);
  assert(autoLinTransmitted==1 && bmwEvConfirmation.state==BmwEvConfirmation::WAIT_EV);
  const uint32_t confirmedAt=autoLinLastSentMs;
  bmwEvConfirmation.observe(true,true,true,false);algo.request=REQUEST_SPORT;
  for(uint32_t i=400;i<5000;i+=400)tickAt(confirmedAt+i,0x43);
  assert(requests==1 && !autoLinPending); // original 5s opposite-mode guard
  tickAt(confirmedAt+5200,0x43);assert(requests==2 && autoLinPending && autoLinPendingWasEvReturn);
  finish(3);t=testNow;
  tickAt(t+400,0x43);tickAt(t+800,0x23);tickAt(t+1200,0x23);
  assert(autoLinTransmitted==2 && autoLinEvReturnConfirmed && bmwEvConfirmation.state==BmwEvConfirmation::IDLE);
  // No WAIT_EV if COMFORT already confirmed with zero RPM.
  setupCase(0x23,REQUEST_EV,false);finish(3);t=testNow;
  tickAt(t+400,0x23);tickAt(t+800,0x43);tickAt(t+1200,0x43);
  assert(autoLinTransmitted==1 && bmwEvConfirmation.state==BmwEvConfirmation::IDLE);
  // Manual input cancels transition state.
  bmwEvConfirmation.confirmedComfort(testNow,true,true);
  autoLinManualArm();assert(bmwEvConfirmation.state==BmwEvConfirmation::IDLE);
  // 2.9.11: a WARMUP SPORT preference never arms a new LIN SPORT
  // at a red light. Existing SPORT at a short stop requires no press.
  setupCase(0x43,REQUEST_EV,true);assert(requests==0);
  bmwWarmup.holding=true;car.speed=0;algo.request=REQUEST_SPORT;
  tickAt(testNow+400,0x43);
  assert(requests==0 && !strcmp(autoLinState,"WARMUP_WAIT_MOVE"));
  car.speed=20;tickAt(testNow+400,0x43);
  assert(requests==1 && lastMode==0x23);
  setupCase(0x23,REQUEST_SPORT,true);bmwWarmup.holding=true;car.speed=0;
  tickAt(testNow+400,0x23);assert(requests==0 && !strcmp(autoLinState,"SPORT_HOLD"));
  // 2.9.28: already running ICE at standstill, even in COMFORT,
  // must not cause either a SPORT or COMFORT press.
  setupCase(0x43,REQUEST_EV,true);car.speed=0;
  assert(bmwWarmup.observe(testNow,true,45,0,true)==BmwWarmup::HOLD_STOP);
  algo.request=REQUEST_SPORT;tickAt(testNow+400,0x43);
  assert(requests==0 && !strcmp(autoLinState,"WARMUP_HOLD_STOP"));
  setupCase(0x23,REQUEST_SPORT,true);car.speed=0;
  bmwWarmup.observe(testNow,true,45,0,true);algo.request=REQUEST_EV;
  tickAt(testNow+400,0x23);assert(requests==0 && !strcmp(autoLinState,"WARMUP_HOLD_STOP"));
  // A not-yet-completed SPORT at the new stop is cancelled, not replayed.
  setupCase(0x43,REQUEST_SPORT,true);assert(lin08CommandActive);
  car.speed=0;bmwWarmup.observe(testNow,true,45,0,true);
  tickAt(testNow+400,0x43);assert(!lin08CommandActive && autoLinPending && requests==1);
  // A real, confirmed ordinary automatic SPORT can start learning, not an
  // unconfirmed transmission, and feedback from its short EV reversal counts.
  setupCase(0x43,REQUEST_EV,false);algo.request=REQUEST_SPORT;algo.normalSportHysteresis=true;
  tickAt(testNow+400,0x43);assert(autoLinPending && !bmwAdaptiveEv.sportEvaluating);
  finish(3);t=testNow;tickAt(t+400,0x43);tickAt(t+800,0x23);tickAt(t+1200,0x23);
  assert(bmwAdaptiveEv.sportEvaluating);
  car.rpmRaw=1500;tickAt(t+1600,0x23);
  algo.request=REQUEST_EV;algo.normalEvHysteresis=true;car.speed=12;
  tickAt(t+2000,0x23);assert(bmwAdaptiveEv.sportCaution==1);
  // Individual ECO and SPORT presses never deactivate AUTO, including
  // during WARMUP, even if transient CAN/LIN errors follow the release.
  setupCase(0x43,REQUEST_SPORT);assert(autoLinPending && requests==1);
  frame(0);frame(BMW_LIN08_SPORT_A);frame(BMW_LIN08_SPORT_B);
  assert(autoLinEnabled && !autoLinPending && !lin08CommandActive);
  frame(0);car.speedValid=false;lin08StableCounter=0;
  tickAt(testNow+80,0x43);assert(autoLinEnabled);
  car.speedValid=true;lin08StableCounter=8;algo.request=REQUEST_EV;
  t=testNow;for(uint32_t i=400;i<=4000;i+=400)tickAt(t+i,0x43);
  assert(autoLinEnabled && autoLinGesture.completed==0);
  // Missing day clock no longer inhibits otherwise valid commands.
  setupCase(0x43,REQUEST_EV);wakeProcessingPending=true;algo.request=REQUEST_SPORT;
  tickAt(testNow+400,0x43);assert(requests==1 && autoLinEnabled);
  // On actual ESP boot, default authority is always enabled.
  setupCase(0x43,REQUEST_EV);gesture();assert(!autoLinEnabled);
  autoLinStart();assert(autoLinEnabled && autoLinGesture.completed==0);
  puts("PASS auto: PID49, safety guards, physical gesture, WARMUP, provisional day");
}
