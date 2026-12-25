#pragma once
// 2.7.4 / automatically-enabled LIN preference; no duration limit.
// Runs ONLY on Arduino loop thread, after CAN acquisition and decision engine.
// Uses the tested LIN08 response-slot substitution, not legacy LIN1 dummy bridge.
// 2.9.2: control from validated master PID49; UART completion alone is not success.
#include <string.h>
#include "BMW_LowSocGate.h"
#include "BMW_IceLinGuard.h"
#include "BMW_LinRecoveryGate.h"
#include "BMW_LinDiagnostics.h"
#include "BMW_EvTransition.h"
#include "BMW_DriverGesture.h"
static BmwDriverGesture autoLinGesture;
static BmwEvConfirmation bmwEvConfirmation;
static bool autoLinPendingWasEvReturn=false, autoLinEvReturnConfirmed=false;

static bool autoLinEnabled=false;          // Boot true; ONLY a qualified physical gesture toggles it.
static BmwLowSocGate autoLinSocGate; // No automatic PID08 presses at low HV SOC.
static BmwIceLinGuard autoLinIceGuard; // 5 s after real RPM transition / opposite AUTO-LIN press.
static BmwLinRecoveryGate autoLinRecovery; // LOW_SOC exit and transient LIN faults.
// Success means a fresh master report, not a local transmission.
static bool autoLinKnown=false;
// A bounded episode: one initial attempt and at most two retries. A new
// genuine decision/mode episode or physical/session boundary releases it.
static constexpr uint8_t AUTO_LIN_MAX_ATTEMPTS=3;
static uint8_t autoLinMismatchTarget=0,autoLinMismatchActual=0,autoLinMismatchAttempts=0;
static void autoLinResetMismatch(){
  autoLinMismatchTarget=autoLinMismatchActual=autoLinMismatchAttempts=0;
}
static bool autoLinPending=false;
static bool autoLinPendingWasAutoSport=false;
static bool autoLinPendingNormalSport=false, autoLinPendingNormalEv=false;
static RequestedMode autoLinRequested=REQUEST_EV;
static RequestedMode autoLinPendingMode=REQUEST_EV;
static uint32_t autoLinArmMs=0, autoLinLastManualMs=0;
static uint32_t autoLinLastSentMs=0, autoLinIssuedAtMs=0;
static uint32_t autoLinLastPhysicalSerial=0;
// A new physical release needs one NEW mode report, not confirmation of the
// driver's requested mode. No deadline, no target and no repeated 3 s wait.
static bool autoLinPhysicalHeld=false,autoLinPostPress=false;
static uint32_t autoLinReleaseModeSerial=0;
static uint32_t autoLinTransmitted=0, autoLinFailures=0;
static uint32_t autoLinBridgeFaultBaseline=0, autoLinWatchdogBaseline=0;
static uint32_t autoLinLastDataGoodMs=0;
static char autoLinState[25]="STARTUP";
static char autoLinNote[92]="Pornire automata; astept LIN/CAN valid";
static constexpr uint32_t AUTO_LIN_TX_TIMEOUT_MS=3500UL;

static void autoLinSet(const char* state,const char* note){
  const bool waiting=!strcmp(state,"WAIT_LIN");
  if(waiting || linWaitDiag.active)linWaitDiag.set(millis(),waiting);
  strlcpy(autoLinState,state,sizeof(autoLinState));
  strlcpy(autoLinNote,note,sizeof(autoLinNote));
}
// Legacy service CANCEL ends the current transaction, never toggles authority.
static void autoLinCancelTx(const char* why){
  if(autoLinPending || lin08CommandActive)lin08Cancel(10);
  autoLinPending=false;autoLinKnown=false;bmwModeIntent.clear();
  bmwAdaptiveEv.cancel(); bmwEvConfirmation.reset(); autoLinEvReturnConfirmed=false;
  autoLinSet(autoLinEnabled?"CANCEL_TX":"BRIDGE_ONLY",why);
}

// Called exactly once during ESP boot. No remote or local manual arm needed.
static void autoLinStart(){
  const uint32_t now=millis();
  autoLinEnabled=true;
  bmwModeIntent.clear();bmwEvAfterReturn.reset();
  autoLinGesture=BmwDriverGesture();
  autoLinPhysicalHeld=autoLinPostPress=false;
  autoLinLastPhysicalSerial=lin08RxSerial;
  autoLinResetMismatch();
  autoLinSocGate = BmwLowSocGate(); // Re-evaluate the first valid SOC after boot.
  autoLinIceGuard.reset(); // No stale ICE/LIN gate across an ESP restart.
  autoLinRecovery.reset();
  bmwAdaptiveEv.reset(); bmwEvConfirmation.reset(); autoLinEvReturnConfirmed=false; // No caution across ESP boot.
  autoLinPending=false;
  autoLinKnown=false;
  autoLinArmMs=now;
  autoLinLastManualMs=0; // No fictitious physical press at boot.
  autoLinLastSentMs=0;
  autoLinBridgeFaultBaseline=lin3BridgeFaults;
  autoLinWatchdogBaseline=lin08WatchdogTrips;
  autoLinLastDataGoodMs=now;
  autoLinSet("STARTUP","AUTO-LIN pornit automat; astept date si bridge valid");
}
static void autoLinSuspend(const char* state,const char* note,uint32_t now);
// Sleep/wake discard partial gestures, never toggle a deliberate bridge-only
// selection while ESP remains powered. A real ESP boot starts AUTO enabled.
static void autoLinSessionSleep(uint32_t now){
  autoLinGesture.clear();autoLinLastPhysicalSerial=lin08RxSerial;
  autoLinPhysicalHeld=autoLinPostPress=false;
  autoLinResetMismatch();
  autoLinSuspend(autoLinEnabled?"WAIT_SLEEP":"BRIDGE_ONLY","Sesiune in repaus; autoritate pastrata",now);
}
static void autoLinSessionWake(uint32_t now){
  autoLinGesture.clear();autoLinLastPhysicalSerial=lin08RxSerial;
  autoLinPhysicalHeld=autoLinPostPress=false;
  autoLinResetMismatch();
  autoLinLastManualMs=0;
  autoLinSuspend(autoLinEnabled?"STABILIZING":"BRIDGE_ONLY",
    autoLinEnabled?"WAKE CAN: astept date stabile":"Bridge only: astept gest fizic",now);
}
// A one-shot MQTT mode request has priority over a pending automatic press.
// It must never change autoLinEnabled or create a persistent OFF state.
static void autoLinManualArm(){
  bmwModeIntent.clear();bmwEvAfterReturn.reset();
  bmwAdaptiveEv.cancel(); bmwEvConfirmation.reset(); autoLinEvReturnConfirmed=false;
  if(autoLinPending){
    lin08Cancel(11);
    autoLinPending=false;
    autoLinKnown=false;
  }
}
// Called only after fresh PID49 confirms the requested MQTT preference.
static void autoLinManualSent(RequestedMode sent){
  bmwAdaptiveEv.cancel(); bmwEvConfirmation.reset(); autoLinEvReturnConfirmed=false;
  autoLinRequested=sent;
  autoLinKnown=true;
  autoLinPending=false;
  autoLinLastSentMs=millis();
  autoLinSet("MANUAL_TX","Mod BMW confirmat PID49; AUTO ramane activ");
}
// Transient loss of CAN, sleep, or OTA must not require a person to re-arm.
// Never inject while blocked; discard an incomplete virtual press safely.
static void autoLinSuspend(const char* state,const char* note,uint32_t now){
  bmwModeIntent.clear();
  if(autoLinRecovery.active)autoLinRecovery.tick(now,false); // invalidates prior health window
  bmwAdaptiveEv.cancel(); bmwEvConfirmation.reset(); autoLinEvReturnConfirmed=false;
  if(autoLinPending){lin08Cancel(12);autoLinPending=false;}
  autoLinKnown=false;
  autoLinArmMs=now; // Re-stabilize after the LAST invalid CAN/OTA/sleep tick.
  autoLinSet(state,note);
}
// Only verified, current CAN and physical LIN observations may release recovery.
// PID49 reports the selected mode family; it does not identify SPORT Individual.
// Never infer mode from RPM or replay a request predating a safety interruption.
static bool autoLinSyncHealthy(uint32_t now) {
  return vehicleSession==SESSION_AWAKE && car.speedValid && car.socValid &&
    car.odoValid && car.rpmValid && isfinite(car.speed) && isfinite(car.soc) &&
    lastRpmOk && (uint32_t)(now-lastRpmOk)<=FRESH_RPM_MS &&
    !otaPendingVerify && !otaUploadInProgress && !otaHandleOpen &&
    !remoteOtaBusy && !remoteLinResetPending && !otaRestartAtMs &&
    !remoteLinInFlightActive && !lin08ManualActive && !linTraceActive && !linTraceBuffered() &&
    autoLinEnabled && lin08PhysicalLast.data[2]==0 &&
    lin2Active && lin3Ready && lin3HwReady && lin1Baud==19200 &&
    lin2LastBreakMaster==1 && lin08StableCounter>=3 &&
    lin08LastValidMs && (uint32_t)(now-lin08LastValidMs)<=170UL &&
    !lin3BridgeRecoveryPending && !lin2OverrideBusy && !lin3SuppressForward &&
    lin3TimerStage==0 && !lin08CommandActive;
}

static void autoLinFaultRecover(uint32_t now) {
  bmwModeIntent.clear();bmwEvAfterReturn.decel=false;
  // Preserve the OEM bridge recovery from lin08Tick()/lin3Tick()/lin2BridgeTick().
  // Cancel only FUTURE virtual substitutions; never force a bus line or UART.
  bmwAdaptiveEv.cancel(); bmwEvConfirmation.reset(); autoLinEvReturnConfirmed=false;
  if(autoLinPending || lin08CommandActive)lin08Cancel(13);
  autoLinPending=false;
  autoLinKnown=false;
  ++autoLinFailures;
  autoLinLastSentMs=now; // Diagnostics, not an artificial mode cooldown.
  autoLinArmMs=now;
  // Advance the observation baseline exactly once for this fault episode.
  autoLinBridgeFaultBaseline=lin3BridgeFaults;
  autoLinWatchdogBaseline=lin08WatchdogTrips;
  autoLinRecovery.startFault(now);
  autoLinSet("RECOVER_LIN","Defect LIN: comanda abandonata; astept bridge/CAN/PID08 stabile");
}

// All virtual press origins, including service HTTP/MQTT, obey bridge-only
// and the immediate physical button. Neither creates a timed handoff latch.
static bool autoLinPostPressReady(){
  if(!autoLinPostPress)return true;
  const BmwLinModeFeedback f=lin3FeedbackSnapshot();
  if(f.fresh(millis()) && f.serial!=autoLinReleaseModeSerial){autoLinPostPress=false;return true;}
  return false;
}
static bool autoLinVirtualBlocked(){
  return !autoLinEnabled || lin08PhysicalLast.data[2]!=0 || !autoLinPostPressReady();
}
static void autoLinPhysicalTick(uint32_t now){
  const uint32_t us=(uint32_t)esp_timer_get_time();
  const uint32_t serial=lin08RxSerial;
  if(serial==autoLinLastPhysicalSerial){
    if(!lin08StableCounter || !lin2Active || !lin3Ready || !lin3HwReady)autoLinGesture.clear();
    else autoLinGesture.expire(us);
    return;
  }
  autoLinLastPhysicalSerial=serial;
  const uint8_t d2=lin08PhysicalLast.data[2];
  // Decode/life-counter continuity only; CAN, NTP and PID49 cannot create a gesture.
  const bool coherent=lin08StableCounter>=2 && lin2Active && lin3Ready && lin3HwReady;
  const bool toggle=autoLinGesture.observe(serial,lin08LastReplyUs,d2,coherent);
  if(d2){
    autoLinPhysicalHeld=true;
    autoLinLastManualMs=now;
    bmwModeIntent.clear();bmwEvAfterReturn.reset();
    bmwAdaptiveEv.cancel();bmwEvConfirmation.reset();autoLinEvReturnConfirmed=false;
    autoLinResetMismatch();autoLinKnown=false;
    if(autoLinPending || lin08CommandActive)lin08Cancel(14);
    autoLinPending=false;
  }else if(autoLinPhysicalHeld){
    autoLinPhysicalHeld=false;autoLinPostPress=true;
    autoLinReleaseModeSerial=lin3FeedbackSnapshot().serial;
  }
  if(toggle){
    autoLinEnabled=!autoLinEnabled;
    autoLinResetMismatch();autoLinKnown=false;
    autoLinSet(autoLinEnabled?"GESTURE_AUTO":"BRIDGE_ONLY",
      autoLinEnabled?"Gest fizic S-C-E: AUTO activ":"Gest fizic S-C-E: doar punte fizica");
  }
}

static void autoLinTick(){
  const uint32_t now=millis();
  autoLinPhysicalTick(now);
  const BmwLinModeFeedback feedback=lin3FeedbackSnapshot();
  const bool modeFresh=feedback.fresh(now);
  // Same predicate as the decision engine, evaluated at the output point
  // (initial arm AND retry). No stored mismatch authorizes a transmission.
  const bool intentQualified=bmwModeIntent.qualified &&
      (!bmwModeIntent.normal() || bmwModeIntent.normalStillNeeded(
        car.speed,algo.vEv,algo.vSport,bmwEvMotion.rising)) &&
      (bmwModeIntent.kind!=BmwModeIntent::ECO_COMFORT || feedback.mode==0x63);
  // PID49 is mode feedback only, never driver authority.
  if(modeFresh && autoLinKnown && feedback.mode!=(autoLinRequested==REQUEST_SPORT?0x23:0x43))
    autoLinKnown=false;
  // This observation runs even if AUTO is off, LOW_SOC inhibits output,
  // or the driver selected ECO. It observes real ICE, not a button mode.
  autoLinIceGuard.observe(vehicleSession==SESSION_AWAKE, car.rpmValid,
                          car.rpmRaw, now);
  // Learn only from consecutive, valid CAN while AUTO has authority. A
  // reversed *decision* counts even if the physical 5 s ICE guard still
  // delays the subsequent SPORT injection. No influence on EV->SPORT.
  const bool learningValid = autoLinEnabled && !bmwWarmup.active && !bmwWarmup.armed && !wakeProcessingPending &&
      vehicleSession==SESSION_AWAKE && car.speedValid && car.rpmValid &&
      car.socValid && car.odoValid && car.soc>5.0f &&
      !autoLinSocGate.inhibited &&
      lin08PhysicalLast.data[2]==0 && !otaPendingVerify &&
      !otaUploadInProgress && !otaHandleOpen && !remoteOtaBusy &&
      !remoteLinResetPending && !otaRestartAtMs &&
      !remoteLinInFlightActive && !lin08ManualActive && !linTraceActive && !linTraceBuffered() &&
      !autoLinRecovery.active && (modeFresh ||
        (autoLinPending && feedback.run && (uint32_t)(now-feedback.lastMs)<=BmwLinModeFeedback::FRESH_MS &&
         (feedback.mode==lin08Verify.target || feedback.mode==lin08Verify.before)));
  bmwAdaptiveEv.observe(now,learningValid,car.rpmRaw>100U,
                        car.speed,intentQualified && algo.request==REQUEST_SPORT);
  bmwAdaptiveEv.observeSport(now,learningValid,car.rpmRaw>100U,car.speed,
      !(intentQualified && algo.request==REQUEST_EV),algo.normalEvHysteresis || car.speed<=0.5f);
  if(!autoLinEnabled){
    autoLinSocGate.observe(car.socValid,car.soc);
    autoLinSet("BRIDGE_ONLY","Doar punte; gest fizic S-C-E pentru AUTO");return;
  }
  if(otaPendingVerify || otaUploadInProgress || otaHandleOpen ||
     remoteOtaBusy || remoteLinResetPending || otaRestartAtMs){
    autoLinSuspend("WAIT_OTA","OTA/reset in curs: nicio comanda LIN",now);return;
  }
  if(vehicleSession==SESSION_SLEEP){
    autoLinResetMismatch(); // new session, still wait for fresh feedback
    autoLinSuspend("WAIT_SLEEP","Masina in repaus: reiau automat la trezire",now);return;
  }
  // No WAIT_DAY inhibit: while the clock is missing the energy planner
  // uses provisional post-wake urban distance; counters remain untouched.
  if(lin3BridgeFaults!=autoLinBridgeFaultBaseline ||
     lin08WatchdogTrips!=autoLinWatchdogBaseline){
    autoLinFaultRecover(now);return;
  }
  // A transient or unqualified SOC never updates the LOW_SOC hysteresis.
  // Cancel future automatic substitutions immediately, without touching
  // physical forwarding or manual requests. Preserve any recovery gate.
  if(!car.socValid || !isfinite(car.soc)){
    autoLinSuspend("WAIT_SOC","Astept SOC CAN stabil; fara injectie automata",now);
    return;
  }
  // LOW_SOC is an OUTPUT gate, not a suspension of the decision engine.
  // If an automatic LIN08 pulse is pending, cancel further substitution;
  // preserve the physical LIN bridge and all read-only CAN/traffic analyses.
  const bool wasLowSoc=autoLinSocGate.inhibited;
  autoLinSocGate.observe(car.socValid, car.soc);
  if (autoLinSocGate.inhibited) {
    bmwModeIntent.clear();
    bmwEvConfirmation.reset(); autoLinEvReturnConfirmed=false;
    if(autoLinRecovery.active)autoLinRecovery.tick(now,false);
    if (autoLinPending) {
      lin08Cancel(15);
      autoLinPending=false;
    }
    // No old pending/previous request may be replayed on >=8% recovery.
    autoLinKnown=false;
    autoLinSet("LOW_SOC","SOC <=5%: AUTO-LIN inhibat; reluare la >=8%; analiza continua");
    return;
  }
  if(wasLowSoc) {
    // The request engine kept running; its decision is re-evaluated AFTER
    // three seconds of fresh CAN and physical, neutral LIN (not immediately
    // on the first 8% sample). Never restore a pre-LOW_SOC assumption.
    if(autoLinPending || lin08CommandActive)lin08Cancel(16);
    autoLinPending=false;
    autoLinKnown=false;
    autoLinArmMs=now;
    if(!autoLinRecovery.active)autoLinRecovery.startLowSocExit();
    autoLinSet("SOC_SYNC","SOC >=8%: resincronizez CAN/PID08 inainte de comanda");
  }
  if(autoLinRecovery.active) {
    if(!autoLinRecovery.tick(now, autoLinSyncHealthy(now))) {
      autoLinSet(autoLinRecovery.faultRecovery?"RECOVER_LIN":"SOC_SYNC",
          "Astept CAN si PID08 neutru stabile; nicio injectie automata");
      return;
    }
    // State is re-evaluated on the NEXT loop; no old pending request replay.
    autoLinArmMs=now-3000UL; // the physical/decision context was stabilized above
    autoLinSet("MONITOR","CAN/LIN resincronizate; reevaluez cererea actuala");
    return;
  }
  // An armed press is cancelled if the vehicle/speed source becomes uncertain.
  // Never keep substituting a panel response when vehicle context is lost.
  if(autoLinPending &&
     (vehicleSession!=SESSION_AWAKE || !car.speedValid || !car.socValid || !car.odoValid || !car.rpmValid ||
      !isfinite(car.speed) || !isfinite(car.soc))){
    autoLinSuspend("WAIT_CAN","Date CAN pierdute in timpul LIN; reiau cand sunt valide",now);return;
  }
  // Every full/partial/zero-frame attempt is verified from post-TX PID49.
  if(autoLinPending){
    if(lin08Verify.result==BmwLinModeVerify::TX &&
       (!intentQualified || algo.request!=autoLinPendingMode || bmwWarmup.holdStop)){
      if(lin08CommandActive)lin08Cancel(25); // obsolete request; verify any partial effect
      autoLinSet("WAIT_PID49","Cerere schimbata; opresc restul TX, verific efectul");
      return;
    }
    if(lin08Verify.result==BmwLinModeVerify::CONFIRMED && modeFresh &&
       feedback.mode==(autoLinPendingMode==REQUEST_SPORT?0x23:0x43)){
      const bool wasAutoSport=autoLinPendingWasAutoSport && lin08Verify.before==0x23;
      autoLinPending=false;
      autoLinKnown=true;
      autoLinRequested=autoLinPendingMode;
      autoLinLastSentMs=now;
      // Classify learning by the origin latched at ARM, never by a later
      // request's flags. Physical confirmation still counts if the intent
      // expired in the meantime; no fictitious confirmation/counter-command.
      if(autoLinRequested==REQUEST_EV){
        bmwEvAfterReturn.reset();launchThresholdPairActive=false;
        bmwEvConfirmation.confirmedComfort(now,lin08Verify.before==0x23,
                                           car.rpmValid && car.rpmRaw!=0U);
        bmwAdaptiveEv.onAutoComfort(now,
          learningValid && wasAutoSport && autoLinPendingNormalEv,car.rpmRaw>100U);
      }else {
        bmwAdaptiveEv.onAutoSport(now,learningValid && autoLinPendingNormalSport,car.rpmRaw>100U);
        autoLinEvReturnConfirmed=autoLinPendingWasEvReturn;
        bmwEvConfirmation.reset();
      }
      autoLinIceGuard.sentAuto(autoLinRequested==REQUEST_SPORT,now);
      ++autoLinTransmitted; // verified mode, not number of UART slots
      autoLinResetMismatch();
      autoLinSet("BMW_CONFIRMED","PID49 master confirma modul solicitat");
    }else if(lin08Verify.failed()){
      autoLinPending=false;autoLinKnown=false;++autoLinFailures;
      autoLinSet("RETRY_SYNC","TX neconfirmat; astept 1 s si PID08/PID49 noi si stabile");
    }else if(lin08Verify.result==BmwLinModeVerify::CONFIRMED && modeFresh){
      // A newer report has already changed the mode again. Do not replay a
      // stale command or bypass the recovery window on this conflict.
      lin08Verify.failure(BmwLinModeVerify::CONFLICT,now,feedback,lin08RxSerial);
      autoLinPending=false;autoLinKnown=false;++autoLinFailures;
      autoLinSet("RETRY_SYNC","Mod schimbat dupa confirmare; reevaluez dupa resincronizare");
    }else if(lin08Verify.result==BmwLinModeVerify::TX){
      if((uint32_t)(now-autoLinIssuedAtMs)>AUTO_LIN_TX_TIMEOUT_MS)lin08Cancel(17);
      autoLinSet("LIN_ARMED","Transmit secventa LIN08; astept terminarea fizica");
    }else{
      autoLinSet("WAIT_PID49","TX terminat/incomplet; astept confirmare PID49 noua");
    }
    return;
  }

  // Never inject based on stale CAN or missing physical LIN baseline.
  if(vehicleSession!=SESSION_AWAKE || !car.speedValid || !car.socValid ||
     !car.odoValid || !car.rpmValid ||
     !isfinite(car.speed) || !isfinite(car.soc)){
    if((uint32_t)(now-autoLinLastDataGoodMs)>3000UL){
      autoLinSuspend("WAIT_CAN","CAN incomplet peste 3 s: reiau automat la revenire",now);return;
    }
    autoLinSet("WAIT_CAN","CAN incomplet/invechit: fara comanda LIN");return;
  }
  autoLinLastDataGoodMs=now;
  // Protect the live physical press only; no pause or PID49 handoff after release.
  if(lin08PhysicalLast.data[2]!=0){autoLinSet("PHYSICAL_PRESS","Buton fizic in curs; puntea are prioritate");return;}
  if(linTraceActive || linTraceBuffered() || remoteLinInFlightActive || lin08ManualActive){
    autoLinSet("MANUAL_OR_TRACE","Test LIN manual/captura activa; auto suspendat");return;
  }
  // Snapshot exactly the existing injection gate. Do not report a blocked
  // injection until PID49 proves a mode change is needed.
  const uint32_t lastValid=lin08LastValidMs;
  const uint32_t linBlockMask=(!lin2Active?1U:0U) | (!lin3Ready?2U:0U) |
    (!lin3HwReady?4U:0U) | (lin1Baud!=19200?8U:0U) |
    (lin2LastBreakMaster!=1?16U:0U) | (lin08StableCounter<3?32U:0U) |
    (!lastValid?64U:0U) | (lastValid && (uint32_t)(now-lastValid)>170UL?128U:0U);
  // Existing 3-second stabilization after ESP boot / transient connection loss.
  if((uint32_t)(now-autoLinArmMs)<3000UL){
    autoLinSet("STABILIZING","Stabilizare 3 secunde fara interventie");return;
  }
  RequestedMode desired=algo.request;
  // Only wait for the initial fresh RPM observation, not for an arbitrary
  // change of request. Compare current algorithm intent to fresh PID49.
  if(bmwBootSync.pending){
    autoLinSet("MONITOR_BOOT", "Astept prima observatie RPM CAN valida");
    return;
  }
  if(bmwWarmup.holdStop){
    autoLinSet("WARMUP_HOLD_STOP","ICE pornit la oprire: fara comanda SPORT/COMFORT");return;
  }
  const uint8_t mode=desired==REQUEST_SPORT?0x23:0x43;
  if(lin08Verify.pending() || !modeFresh || !autoLinPostPressReady()){
    autoLinSet("WAIT_PID49","Fara feedback master proaspat / comanda anterioara neverificata");
    return;
  }
  if(feedback.mode==mode){
    autoLinResetMismatch();
    // Genuine mode report, but do not manufacture a new AUTO TX or learning event.
    if(desired==REQUEST_EV && bmwEvConfirmation.state==BmwEvConfirmation::WAIT_EV)
      autoLinSet("WAIT_EV_CONFIRM","COMFORT confirmat PID49; ICE nu a ajuns la RPM zero");
    else autoLinSet(desired==REQUEST_SPORT?"SPORT_HOLD":"MONITOR",
      "PID49 confirma deja familia de mod solicitata; fara apasare repetata");
    return;
  }
  if(!intentQualified){
    // A stable mismatch without current eligibility is NOT a command.
    // Once its condition genuinely expired, a later decision must confirm anew.
    autoLinResetMismatch();
    autoLinSet("WAIT_DECISION","Pragul/conditiile nu mai justifica TX; reevaluez");
    return;
  }
  // WARMUP may HOLD an already selected SPORT at a short red light,
  // but must never inject a new SPORT command at standstill.
  if(bmwWarmup.holding && desired==REQUEST_SPORT && car.speed<=BmwWarmup::STOP_SPEED_KMH){
    autoLinSet("WARMUP_WAIT_MOVE","WARMUP: fara comanda SPORT la stationare");return;
  }
  // A fresh feedback mode, not autoLinKnown/previous intent, decides output.
  if(autoLinMismatchTarget!=mode || autoLinMismatchActual!=feedback.mode){
    autoLinResetMismatch();
    autoLinMismatchTarget=mode;autoLinMismatchActual=feedback.mode;
  }
  if(autoLinMismatchAttempts>=AUTO_LIN_MAX_ATTEMPTS){
    autoLinSet("RETRY_LIMIT","3 incercari in acelasi episod; astept o conditie noua");
    return;
  }
  // 2.7.16: decision/traffic analysis never pauses. Only AUTO-LIN output
  // waits for 5 s after an observed ICE ON/OFF transition or a successful
  // previous opposite-mode automatic press. Recheck CURRENT algo.request each
  // tick; never queue a stale mode for later transmission.
  if(autoLinIceGuard.waitForIce(now)){
    autoLinSet("WAIT_ICE", "Astept 5 s de la schimbarea reala ICE ON/OFF (CAN RPM)");
    return;
  }
  if(autoLinIceGuard.waitForOppositeAuto(desired==REQUEST_SPORT,now)){
    autoLinSet("WAIT_MODE", "Astept 5 s intre comenzile LIN automate diferite");
    return;
  }

  if(linBlockMask){
    linWaitDiag.gate(linBlockMask);
    autoLinSet("WAIT_LIN","Mod diferit confirmat PID49; bridge/PID08 nevalidat");return;
  }
  // The shared verifier snapshots feedback and local TX count before arming.
  const char* error=lin08Request(mode,&feedback);
  if(error){
    // Transient schedule conflicts are not interpreted as permission to retry
    // aggressively. Keep the physical bridge untouched; try in a later tick.
    if(!strcmp(error,"RETRY_DELAY") || !strcmp(error,"RETRY_PID49") ||
       !strcmp(error,"RETRY_PID08")){
      autoLinSet("RETRY_SYNC",error);
    }else if(!strcmp(error,"BMW_ALREADY_SELECTED") || !strcmp(error,"PID49_CHANGED") ||
             !strcmp(error,"NO_FRESH_PID49") || !strcmp(error,"WAIT_BMW_FEEDBACK")){
      autoLinSet("WAIT_PID49",error); // re-evaluate changed feedback next tick
    }else {linWaitDiag.armError();autoLinSet("WAIT_LIN",error);}
    return;
  }
  if(autoLinMismatchAttempts<UINT8_MAX)++autoLinMismatchAttempts;
  autoLinPendingWasAutoSport=autoLinKnown && autoLinRequested==REQUEST_SPORT;
  autoLinPendingNormalEv=desired==REQUEST_EV && algo.normalEvHysteresis && learningValid;
  autoLinPendingNormalSport=desired==REQUEST_SPORT && algo.normalSportHysteresis &&
      learningValid && !evEconomyLatch && car.rpmRaw<=100U;
  autoLinPendingWasEvReturn=desired==REQUEST_SPORT && bmwEvConfirmation.state==BmwEvConfirmation::RETURN_SPORT;
  autoLinPendingMode=desired;
  autoLinIssuedAtMs=now;
  autoLinPending=true;
  autoLinSet("LIN_ARMED",desired==REQUEST_SPORT?
    "Algoritm SPORT -> LIN08 0x23 armat; astept TX complet":
    "Algoritm EV -> LIN08 0x43 armat; astept TX complet");
}

static void autoLinRegisterRoutes(){
  server.on("/auto/start",HTTP_POST,[](){
    server.send(autoLinEnabled?200:409,"text/plain; charset=utf-8",autoLinEnabled?
      "AUTO activ":"BRIDGE_ONLY: activare numai prin gest fizic SPORT-COMFORT-ECO");
  });
  server.on("/auto/stop",HTTP_POST,[](){
    server.send(409,"text/plain; charset=utf-8","Oprire AUTO numai prin gest fizic SPORT-COMFORT-ECO; fara schimbare");
  });
}
