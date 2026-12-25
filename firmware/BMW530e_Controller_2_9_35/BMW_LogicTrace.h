#pragma once
// One combined observation chronology. No CAN/LIN actuation, no filesystem I/O.
// During CAN60: every ~100ms; otherwise every 1s plus immediate state changes.
// Independent fixed-size queue, overflow observable. Existing MQTT telemetry
// topic avoids adding another ACL entry.
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
struct LogicTraceRow {
  uint32_t ms,run,seq,offsetMs,dropped;
  uint32_t lin08DiagRow[40];
  uint32_t linTiming[BmwLinTiming::WORDS];
  int32_t dayKey; // captured with the row, not read at MQTT publish time
  uint32_t speedAgeMs,socAgeMs,odoAgeMs,hvAgeMs,canAgeMs;
  uint32_t rxSoc,rxOdo,rxRpm,rxHv,rxFine,rxCanDuringCapture;
  uint32_t linAttempt,linCompleted,linAbort,linWatchdog,linError,linStage;
  uint32_t linWatchdogStage,linWatchdogGateAgeUs;
  uint32_t autoTx,autoFails,modeAgeMs,modeSerial,verifyFrames;
  uint8_t modeFresh,modeReported,verifyState,verifyTarget,verifyBefore,autoAttempts;
  uint8_t intentKind,intentQualified,adaptiveEvLevel,adaptiveSportLevel,evReturnState,afterReturn;
  uint8_t glideState,glideLatch,glideNet,glideSportReady;
  uint8_t planActive,planZone,planCount,planPending;
  uint16_t planStartMinute;
  float planBaseKm,planBudgetKm,planEffectiveKm,planChargePoints,planStartSoc;
  uint16_t adaptiveEvEarly,adaptiveEvUseful,adaptiveSportEarly,adaptiveSportUseful;
  // CAN observables: ambient/coolant used by WARMUP; fuel drives valley logic.
  float obsAmbientC,obsCoolantC,obsOilC,obsFuelLph10s;
  uint32_t obsFuelTotalMl1000,obsFuelAnomalies,obsFuelGaps;
  uint32_t fuelDayUl,fuelDayDistanceUnits;
  uint8_t fuelDayActive;
  int obsAmbientRaw,obsCoolantRaw,obsOilRaw,obsFuelRaw;
  uint8_t autoEnabled,autoEco,driverD2,driverTarget,driverState;
  uint32_t driverPressFrames,driverPauseMs,driverLastPressAge,driverCompleted;
  uint8_t ecoSource,ecoLastSource,ecoLastRelease,ecoTriggerD2,ecoTriggerMode,ecoStabilizing;
  uint32_t ecoActivations,ecoReleases,ecoTriggerMs,ecoTriggerSerial,ecoPauseMs;
  char autoState[25],autoNote[92];
  float speed,soc,odo,rpm,hvKw,cycle,urbanCycle,eSoc,socTarget,vSport,vEv,cTraffic;
  float vSportCalculated,vSportFrozen;
  uint32_t thresholdRefreshes;
  uint8_t thresholdReason,thresholdPending;
  float torque1Nm,torque2Nm;
  float pedalCandidatePct;
  uint16_t longitudinalAccelRaw; // 0x199 raw, no assumed m/s2 scale
  uint32_t driverAccelPositiveMs; // time of continuous acceleration evidence
  uint8_t driverAccelConfirmed; // 5 s completed, independent of SOC
  uint8_t launchGate;
  uint32_t launchHoldCount,launchCancelCount,launchResumeCount;
  int8_t gearCan;
  uint8_t validMask,session,decisionReady,gpsAttempts,gpsResult,gpsValid,recording;
  char request[16],traffic[20],reason[110],clockSource[22];
  uint8_t gpsZeroSeen;
};
static QueueHandle_t logicTraceQueue=nullptr;
static uint32_t logicTraceSeq=0,logicTraceDrops=0,logicTraceLastMs=0,logicTraceLastPeriodicMs=0;
static uint32_t logicPrevLin08End=0,logicPrevTimingRevision=0;
static int32_t logicPrevDayKey=INT32_MIN;
static uint8_t logicPrevValid=0xff,logicPrevSession=255,logicPrevGps=255;
static uint32_t logicPrevAttempt=0,logicPrevLinTx=0,logicPrevLinAbort=0;
static char logicPrevReason[110]={},logicPrevReq[16]={},logicPrevTraffic[20]={},logicPrevClock[22]={};
static char logicPrevAutoState[25]={},logicPrevAutoNote[92]={};
static uint8_t logicPrevAutoEnabled=255,logicPrevVerify=255,logicPrevMode=255,logicPrevModeFresh=255;
static uint8_t logicPrevLaunchGate=255;
static uint8_t logicPrevDriverD2=255,logicPrevDriverState=255;
static uint32_t logicPrevDriverPress=0,logicPrevGestureCompleted=0;
static uint32_t logicPrevLaunchHold=0,logicPrevLaunchCancel=0,logicPrevLaunchResume=0;
static bool logicPrevGpsZeroSeen=false;
// 16 entries: 4,608 B vs 27,648 B in RACE2. Missed records are counted.
static void logicTraceSetup(){logicTraceQueue=xQueueCreate(16,sizeof(LogicTraceRow));}
static inline uint32_t logicTraceAge(uint32_t now,uint32_t last){return last?now-last:UINT32_MAX;}
static void logicTraceMainTick(){
  if(!logicTraceQueue)return;
  const uint32_t now=millis();
  // Capture an authority toggle even if the state label is immediately replaced.
  const bool handoffEnd=(uint8_t)autoLinEnabled!=logicPrevAutoEnabled;
  const bool lin08Ended=lin08DiagEndSerial!=logicPrevLin08End;
  if(!handoffEnd && !lin08Ended && (uint32_t)(now-logicTraceLastMs)<100U)return;
  logicTraceLastMs=now;
  uint8_t valid=(car.speedValid?1:0)|(car.socValid?2:0)|(car.odoValid?4:0)|
    (car.rpmValid?8:0)|(car.hvValid?16:0)|(car.hvCurrentValid?32:0);
  const BmwLinModeFeedback feedback=lin3FeedbackSnapshot();
  const uint8_t fresh=feedback.fresh(now)?1:0;
  const String req=requestName(),traf=trafficStateName();
  const int32_t dayKey=bmwDayStats.currentKey;
  bool changed=bmwLinTiming.revision!=logicPrevTimingRevision || lin08Ended || dayKey!=logicPrevDayKey || valid!=logicPrevValid || (uint8_t)vehicleSession!=logicPrevSession ||
    bmwStartGpsResult!=logicPrevGps || bmwTimeProbeAttempts!=logicPrevAttempt ||
    bmwGpsZeroSpeedSeen!=logicPrevGpsZeroSeen ||
    strncmp(logicPrevClock,bmwClockSource,sizeof(logicPrevClock)-1)!=0 ||
    lin08Attempts!=logicPrevLinTx || lin08Abort!=logicPrevLinAbort ||
    (uint8_t)autoLinEnabled!=logicPrevAutoEnabled ||
    lin08PhysicalLast.data[2]!=logicPrevDriverD2 ||
    autoLinGesture.stage!=logicPrevDriverState ||
    lin08PhysicalPressSerial!=logicPrevDriverPress ||
    autoLinGesture.completed!=logicPrevGestureCompleted ||
    (uint8_t)lin08Verify.result!=logicPrevVerify || feedback.mode!=logicPrevMode || fresh!=logicPrevModeFresh ||
    (uint8_t)launchManeuver.gate!=logicPrevLaunchGate ||
    launchManeuver.holdCount!=logicPrevLaunchHold ||
    launchManeuver.cancelCount!=logicPrevLaunchCancel ||
    launchManeuver.resumeCount!=logicPrevLaunchResume ||
    strncmp(logicPrevAutoState,autoLinState,sizeof(logicPrevAutoState)-1)!=0 ||
    strncmp(logicPrevAutoNote,autoLinNote,sizeof(logicPrevAutoNote)-1)!=0 ||
    strncmp(logicPrevReason,algo.reason.c_str(),sizeof(logicPrevReason)-1)!=0 ||
    strncmp(logicPrevReq,req.c_str(),sizeof(logicPrevReq)-1)!=0 ||
    strncmp(logicPrevTraffic,traf.c_str(),sizeof(logicPrevTraffic)-1)!=0;
  logicPrevDayKey=dayKey;logicPrevValid=valid;logicPrevSession=(uint8_t)vehicleSession;
  logicPrevGps=bmwStartGpsResult;logicPrevAttempt=bmwTimeProbeAttempts;
  logicPrevGpsZeroSeen=bmwGpsZeroSpeedSeen;
  netCopyUtf8(logicPrevClock,sizeof(logicPrevClock),String(bmwClockSource));
  logicPrevLinTx=lin08Attempts;logicPrevLinAbort=lin08Abort;
  logicPrevAutoEnabled=(uint8_t)autoLinEnabled;
  logicPrevDriverD2=lin08PhysicalLast.data[2];
  logicPrevDriverState=autoLinGesture.stage;
  logicPrevDriverPress=lin08PhysicalPressSerial;
  logicPrevGestureCompleted=autoLinGesture.completed;
  logicPrevVerify=(uint8_t)lin08Verify.result;logicPrevMode=feedback.mode;logicPrevModeFresh=fresh;
  logicPrevLaunchGate=(uint8_t)launchManeuver.gate;
  logicPrevLaunchHold=launchManeuver.holdCount;
  logicPrevLaunchCancel=launchManeuver.cancelCount;
  logicPrevLaunchResume=launchManeuver.resumeCount;
  strlcpy(logicPrevAutoState,autoLinState,sizeof(logicPrevAutoState));
  strlcpy(logicPrevAutoNote,autoLinNote,sizeof(logicPrevAutoNote));
  netCopyUtf8(logicPrevReason,sizeof(logicPrevReason),algo.reason);
  netCopyUtf8(logicPrevReq,sizeof(logicPrevReq),req);
  netCopyUtf8(logicPrevTraffic,sizeof(logicPrevTraffic),traf);
  // Outside CAN60 keep a continuous 1-Hz decision trace plus immediate changes.
  // Raw CAN remains available ONLY through explicit 60s captures.
  const bool periodic = (uint32_t)(now-logicTraceLastPeriodicMs)>=1000UL;
  if(!can10Active && !changed && !periodic)return;
  if(!can10Active)logicTraceLastPeriodicMs=now;
  LogicTraceRow r={};
  logicPrevLin08End=lin08DiagEndSerial;
  logicPrevTimingRevision=bmwLinTiming.revision;
  bmwLinTiming.snapshot(r.linTiming);
  r.lin08DiagRow[0]=lin08CounterMismatch;
  r.lin08DiagRow[1]=lin08Bad;
  r.lin08DiagRow[2]=lin08D5Mismatch;
  r.lin08DiagRow[3]=lin08StableCounter;
  r.lin08DiagRow[4]=lin08PhysicalPriority;
  r.lin08DiagRow[5]=lin08CommandPhase;
  r.lin08DiagRow[6]=lin08CommandRepeats;
  r.lin08DiagRow[7]=lin08LastStartLag;
  r.lin08DiagRow[8]=lin08Prepared;
  r.lin08DiagRow[9]=lin08Skipped;
  r.lin08DiagRow[10]=lin08CounterMisses;
  r.lin08DiagRow[11]=lin08Overruns;
  r.lin08DiagRow[12]=lin08CaptureOverwritten;
  r.lin08DiagRow[13]=lin08Diag.badEdges;
  r.lin08DiagRow[14]=lin08Diag.badDecode;
  r.lin08DiagRow[15]=lin08Diag.badCrc8;
  r.lin08DiagRow[16]=lin08Diag.badChecksum;
  r.lin08DiagRow[17]=lin08Diag.badCounter;
  r.lin08DiagRow[18]=lin08Diag.badInterval;
  r.lin08DiagRow[19]=lin08Diag.processMaxUs;
  r.lin08DiagRow[20]=lin08Diag.responseDelayMaxUs;
  r.lin08DiagRow[21]=lin08CommandActive;
  r.lin08DiagRow[22]=lin08PacketReady;
  r.lin08DiagRow[23]=lin08HeadCount;
  r.lin08DiagRow[24]=lin08Good;
  r.lin08DiagRow[25]=lin08NoPhysicalEdge;
  r.lin08DiagRow[26]=lin08BusRecovered;
  for(unsigned i=0;i<13;++i)r.lin08DiagRow[27+i]=lin08DiagEnd[i];
  r.ms=now;r.run=can10Active?can10Run:0;r.recording=can10Active?1:0;
  r.offsetMs=can10Active?now-can10StartMs:0;
  r.seq=++logicTraceSeq;r.dropped=logicTraceDrops;r.dayKey=dayKey;
  r.speedAgeMs=logicTraceAge(now,lastSpeedOk);
  r.socAgeMs=logicTraceAge(now,lastSocOk);
  r.odoAgeMs=logicTraceAge(now,lastOdoOk);
  r.hvAgeMs=logicTraceAge(now,lastHvOk);
  r.canAgeMs=logicTraceAge(now,lastAnyCanRx);
  r.rxSoc=rxSoc;r.rxOdo=rxOdo;r.rxRpm=rxRpmA5;r.rxHv=rxHv;
  r.rxFine=rxFine;r.rxCanDuringCapture=can10Seen;
  r.linAttempt=lin08Attempts;r.linCompleted=lin08Injected;r.linAbort=lin08Abort;
  r.linWatchdog=lin08WatchdogTrips;r.linError=lin08LastError;r.linStage=lin3TimerStage;
  r.linWatchdogStage=lin08WatchdogStage;r.linWatchdogGateAgeUs=lin08WatchdogGateAgeUs;
  r.autoTx=autoLinTransmitted;r.autoFails=autoLinFailures;
  r.modeReported=feedback.mode;r.modeFresh=fresh;r.modeAgeMs=feedback.run?now-feedback.lastMs:UINT32_MAX;
  r.modeSerial=feedback.serial;r.verifyFrames=lin08Verify.frames;r.verifyState=(uint8_t)lin08Verify.result;
  r.verifyTarget=lin08Verify.target;r.verifyBefore=lin08Verify.before;r.autoAttempts=autoLinMismatchAttempts;
  r.intentKind=(uint8_t)bmwModeIntent.kind;r.intentQualified=bmwModeIntent.qualified;
  r.adaptiveEvLevel=bmwAdaptiveEv.caution;r.adaptiveSportLevel=bmwAdaptiveEv.sportCaution;
  r.adaptiveEvEarly=bmwAdaptiveEv.earlyReversals;r.adaptiveEvUseful=bmwAdaptiveEv.usefulEv;
  r.adaptiveSportEarly=bmwAdaptiveEv.earlySport;r.adaptiveSportUseful=bmwAdaptiveEv.usefulSport;
  r.evReturnState=(uint8_t)bmwEvConfirmation.state;r.afterReturn=bmwEvAfterReturn.active;
  r.glideState=(uint8_t)glideTrialState;r.glideLatch=evEconomyLatch;
  r.glideNet=evEconomyNetEligible;
  r.glideSportReady=glideHistory.sportIceObservedFor(now,GLIDE_SPORT_OBSERVE_MS);
  r.autoEnabled=autoLinEnabled?1:0;r.autoEco=0;
  r.driverD2=lin08PhysicalLast.data[2];r.driverTarget=autoLinGesture.nextMode();
  r.driverState=autoLinGesture.stage;r.driverPressFrames=lin08PhysicalPressSerial;
  r.driverPauseMs=autoLinGesture.remainingMs((uint32_t)esp_timer_get_time());
  r.driverLastPressAge=logicTraceAge(now,autoLinLastManualMs);
  r.driverCompleted=autoLinGesture.completed;
  // Legacy ECO fields remain zero: no ECO latch in this version.
  r.ecoSource=r.ecoLastSource=r.ecoLastRelease=r.ecoTriggerD2=r.ecoTriggerMode=r.ecoStabilizing=0;
  r.ecoActivations=r.ecoReleases=r.ecoTriggerMs=r.ecoTriggerSerial=r.ecoPauseMs=0;
  r.obsAmbientC=bmwObs.ambient.fresh(now)?bmwObs.ambient.c:NAN;
  r.obsCoolantC=bmwObs.coolant.fresh(now)?bmwObs.coolant.c:NAN;
  r.obsOilC=bmwObs.oil.fresh(now)?bmwObs.oil.c:NAN;
  r.obsAmbientRaw=bmwObs.ambient.fresh(now)?bmwObs.ambient.raw:-1;
  r.obsCoolantRaw=bmwObs.coolant.fresh(now)?bmwObs.coolant.raw:-1;
  r.obsOilRaw=bmwObs.oil.fresh(now)?bmwObs.oil.raw:-1;
  r.obsFuelRaw=bmwObs.fuelFresh(now)?bmwObs.fuelRaw:-1;
  r.obsFuelLph10s=bmwObs.fuelLph10s(now);
  // Cumulative since this ESP boot, in uL (fits 32-bit over the test day).
  r.obsFuelTotalMl1000=(uint32_t)bmwObs.fuelTotalUl;
  r.obsFuelAnomalies=bmwObs.fuelAnomalies;
  r.obsFuelGaps=bmwObs.fuelGaps;
  r.fuelDayUl=bmwDailyFuel.fuelUl;
  r.fuelDayDistanceUnits=bmwDailyFuel.distanceUnits;
  r.fuelDayActive=bmwDailyFuel.active?1:0;
  strlcpy(r.autoState,autoLinState,sizeof(r.autoState));
  strlcpy(r.autoNote,autoLinNote,sizeof(r.autoNote));
  r.speed=car.speed;r.soc=car.soc;r.odo=car.odo;r.rpm=car.rpmValid?(float)car.rpm:NAN;
  r.gearCan=(lastGearOk && (uint32_t)(now-lastGearOk)<=FRESH_GEAR_MS)
      ? car.gearCandidate : -1;
  r.torque1Nm=(lastEngineTorqueOk && (uint32_t)(now-lastEngineTorqueOk)<=FRESH_GEARBOX_TORQUE_MS)
      ? car.engineTorqueCandidateNm : NAN;
  r.torque2Nm=(lastGearboxTorqueOk && (uint32_t)(now-lastGearboxTorqueOk)<=FRESH_GEARBOX_TORQUE_MS)
      ? car.gearboxTorqueNm : NAN;
  r.launchGate=(uint8_t)launchManeuver.gate;
  r.launchHoldCount=launchManeuver.holdCount;
  r.launchCancelCount=launchManeuver.cancelCount;
  r.launchResumeCount=launchManeuver.resumeCount;
  r.longitudinalAccelRaw=(lastLongAccelOk &&
      (uint32_t)(now-lastLongAccelOk)<=FRESH_LONG_ACCEL_MS)
      ? longAccelRaw : 0U;
  r.pedalCandidatePct=(lastPedalOk &&
      (uint32_t)(now-lastPedalOk)<=FRESH_PEDAL_MS)
      ? car.acceleratorPedalCandidatePct : NAN;
  r.driverAccelConfirmed=driverAcceleration.confirmed(now,LAUNCH_ICE_INTENT_CONFIRM_MS)?1:0;
  r.driverAccelPositiveMs=driverAcceleration.active?
      (uint32_t)(now-driverAcceleration.beganMs):0U;
  r.hvKw=car.hvPowerKw;r.cycle=algo.dCycle;r.urbanCycle=algo.urbanBudget.urbanKm(algo.dCycle);r.eSoc=algo.eSoc;
  r.planActive=bmwAdaptiveDay.active(lastCycleServiceDay);r.planZone=bmwAdaptiveDay.zone;
  r.planCount=bmwAdaptiveDay.count;r.planPending=bmwPlanCanWake.pending;
  r.planStartMinute=bmwAdaptiveDay.startMinute;
  r.planBaseKm=bmwAdaptiveDay.baseKm;r.planBudgetKm=bmwAdaptiveDay.budgetKm;
  r.planEffectiveKm=algo.effectiveSocReferenceKm;r.planChargePoints=bmwAdaptiveDay.chargePoints;
  r.planStartSoc=r.planActive?bmwAdaptiveDay.startSoc:-1;
  r.socTarget=algo.socTarget;r.vSport=algo.vSport;r.vEv=algo.vEv;
  r.vSportCalculated=algo.vSportNormal;
  r.vSportFrozen=bmwThresholdLatch.valid?bmwThresholdLatch.sportKmh:NAN;
  r.thresholdRefreshes=bmwThresholdLatch.refreshCount;
  r.thresholdReason=(uint8_t)bmwThresholdLatch.lastCause;
  r.thresholdPending=bmwThresholdLatch.pending()?1:0;
  r.cTraffic=algo.cTraffic;r.validMask=valid;
  r.session=(uint8_t)vehicleSession;
  r.decisionReady=(vehicleSession==SESSION_AWAKE && car.speedValid && car.socValid && car.odoValid && car.rpmValid)?1:0;
  r.gpsAttempts=bmwTimeProbeAttempts;
  r.gpsResult=bmwStartGpsResult;
  r.gpsValid=bmwStartGpsValid?1:0;
  r.gpsZeroSeen=bmwGpsZeroSpeedSeen?1:0;
  netCopyUtf8(r.clockSource,sizeof(r.clockSource),String(bmwClockSource));
  netCopyUtf8(r.request,sizeof(r.request),req);
  netCopyUtf8(r.traffic,sizeof(r.traffic),traf);
  netCopyUtf8(r.reason,sizeof(r.reason),algo.reason);
  if(xQueueSend(logicTraceQueue,&r,0)!=pdPASS)++logicTraceDrops;
  else bmwLinTiming.clearPeak();
}
static void logicTraceFloat(char* to,size_t n,float v){
  if(!isfinite(v))snprintf(to,n,"null");
  else snprintf(to,n,"%.3f",(double)v);
}
static void logicTraceNetworkTick(PubSubClient& mqtt){
  if(!logicTraceQueue || !mqtt.connected())return;
  // Bounded single-publish workload. FIFO retained when broker disconnects.
  for(unsigned i=0;i<3;++i){
    LogicTraceRow r={};
    if(xQueuePeek(logicTraceQueue,&r,0)!=pdPASS)break;
    char speed[22],soc[22],odo[22],rpm[22],hv[22],cyc[22],esoc[22],target[22],vs[22],ve[22],ct[22];
    logicTraceFloat(speed,sizeof(speed),r.speed);
    logicTraceFloat(soc,sizeof(soc),r.soc);
    logicTraceFloat(odo,sizeof(odo),r.odo);
    logicTraceFloat(rpm,sizeof(rpm),r.rpm);
    logicTraceFloat(hv,sizeof(hv),r.hvKw);
    logicTraceFloat(cyc,sizeof(cyc),r.cycle);
    logicTraceFloat(esoc,sizeof(esoc),r.eSoc);
    logicTraceFloat(target,sizeof(target),r.socTarget);
    logicTraceFloat(vs,sizeof(vs),r.vSport);
    logicTraceFloat(ve,sizeof(ve),r.vEv);
    logicTraceFloat(ct,sizeof(ct),r.cTraffic);
    char req[40],reason[250],traffic[60],clock[50];
    netEscapeJson(r.clockSource,clock,sizeof(clock));
    netEscapeJson(r.request,req,sizeof(req));
    netEscapeJson(r.reason,reason,sizeof(reason));
    netEscapeJson(r.traffic,traffic,sizeof(traffic));
    char* const p = bmwMqttJson;
    constexpr size_t cap = BMW_MQTT_TRACE_CAP;
    int n=snprintf(p,cap,
      "{\"kind\":\"shadow_trace\",\"fw\":\"%s\",\"reset_reason\":%d,\"mqtt_stack_min\":%lu,\"run\":%lu,\"seq\":%lu,\"ms\":%lu,\"offset_ms\":%lu,\"dropped\":%lu,\"day_key\":%ld,"
      "\"capture\":%s,\"speed\":%s,\"soc\":%s,\"odo\":%s,\"rpm\":%s,\"hv_kw\":%s,\"cycle\":%s,\"urban_cycle_km\":%.3f,"
      "\"e_soc\":%s,\"soc_target\":%s,\"v_sport\":%s,\"v_ev\":%s,\"c_traffic\":%s,"
      "\"valid\":%u,\"session\":%u,\"decision_ready\":%s,"
      "\"age_ms\":[%lu,%lu,%lu,%lu,%lu],"
      "\"rx\":[%lu,%lu,%lu,%lu,%lu,%lu],"
      "\"lin\":[%lu,%lu,%lu,%lu,%lu,%lu],"
      "\"gps\":[%u,%u,%u],\"gps_zero_seen\":%s,\"clock_source\":\"%s\",\"request\":\"%s\",\"traffic\":\"%s\",\"reason\":\"RST=%d %s\"}",
      FW_VERSION,bmwBootResetReason,(unsigned long)uxTaskGetStackHighWaterMark(nullptr),(unsigned long)r.run,(unsigned long)r.seq,(unsigned long)r.ms,
      (unsigned long)r.offsetMs,(unsigned long)r.dropped,(long)r.dayKey,r.recording?"true":"false",
      speed,soc,odo,rpm,hv,cyc,(double)r.urbanCycle,esoc,target,vs,ve,ct,
      (unsigned)r.validMask,(unsigned)r.session,r.decisionReady?"true":"false",
      (unsigned long)r.speedAgeMs,(unsigned long)r.socAgeMs,(unsigned long)r.odoAgeMs,
      (unsigned long)r.hvAgeMs,(unsigned long)r.canAgeMs,
      (unsigned long)r.rxSoc,(unsigned long)r.rxOdo,(unsigned long)r.rxRpm,
      (unsigned long)r.rxHv,(unsigned long)r.rxFine,(unsigned long)r.rxCanDuringCapture,
      (unsigned long)r.linAttempt,(unsigned long)r.linCompleted,(unsigned long)r.linAbort,
      (unsigned long)r.linWatchdog,(unsigned long)r.linError,(unsigned long)r.linStage,
      (unsigned)r.gpsAttempts,(unsigned)r.gpsResult,(unsigned)r.gpsValid,
      r.gpsZeroSeen?"true":"false",clock,req,traffic,bmwBootResetReason,reason);
    if(n<0 || n>=(int)cap)break;
    // Append an explicit AUTO-LIN timeline without changing the old JSON keys.
    // JSON escaping is mandatory: a LIN failure note can contain punctuation.
    char astate[70],anote[220];
    netEscapeJson(r.autoState,astate,sizeof(astate));
    netEscapeJson(r.autoNote,anote,sizeof(anote));
    int m=snprintf(p+n-1,cap-(size_t)(n-1),
      ",\"auto_enabled\":%s,\"auto_state\":\"%s\","
      "\"auto_note\":\"%s\",\"auto_tx\":%lu,"
      "\"auto_failures\":%lu,\"auto_eco\":%s,"
      "\"lin_watchdog_stage\":%lu,\"lin_watchdog_gate_us\":%lu,"
      "\"car_mode\":%u,\"car_mode_fresh\":%s,\"car_mode_age_ms\":%lu,\"car_mode_serial\":%lu,"
      "\"lin_verify\":\"%s\",\"lin_verify_target\":%u,\"lin_verify_before\":%u,\"lin_verify_frames\":%lu,\"auto_attempts\":%u,"
      "\"mode_intent\":\"%s\",\"intent_qualified\":%s,\"ev_return_state\":%u,\"ev_after_return\":%s,"
      "\"adaptive_ev_level\":%u,\"adaptive_sport_level\":%u,"
      "\"adaptive_ev_early\":%u,\"adaptive_ev_useful\":%u,\"adaptive_sport_early\":%u,\"adaptive_sport_useful\":%u}",
      r.autoEnabled?"true":"false",astate,anote,
      (unsigned long)r.autoTx,(unsigned long)r.autoFails,r.autoEco?"true":"false",
      (unsigned long)r.linWatchdogStage,(unsigned long)r.linWatchdogGateAgeUs,
      (unsigned)r.modeReported,r.modeFresh?"true":"false",(unsigned long)r.modeAgeMs,(unsigned long)r.modeSerial,
      BmwLinModeVerify::name((BmwLinModeVerify::Result)r.verifyState),(unsigned)r.verifyTarget,
      (unsigned)r.verifyBefore,(unsigned long)r.verifyFrames,(unsigned)r.autoAttempts,
      BmwModeIntent::name((BmwModeIntent::Kind)r.intentKind),r.intentQualified?"true":"false",
      (unsigned)r.evReturnState,r.afterReturn?"true":"false",
      (unsigned)r.adaptiveEvLevel,(unsigned)r.adaptiveSportLevel,
      (unsigned)r.adaptiveEvEarly,(unsigned)r.adaptiveEvUseful,
      (unsigned)r.adaptiveSportEarly,(unsigned)r.adaptiveSportUseful);
    if(m<0 || (size_t)m>=cap-(size_t)(n-1))break;
    // Append candidate telemetry, but never modify the existing decision keys.
    const size_t end=strlen(p);
    char amb[24],water[24],oil[24],rate[24],araw[16],wraw[16],oraw[16],fraw[16];
    logicTraceFloat(amb,sizeof(amb),r.obsAmbientC);
    logicTraceFloat(water,sizeof(water),r.obsCoolantC);
    logicTraceFloat(oil,sizeof(oil),r.obsOilC);
    logicTraceFloat(rate,sizeof(rate),r.obsFuelLph10s);
    snprintf(araw,sizeof(araw),r.obsAmbientRaw>=0?"%d":"null",r.obsAmbientRaw);
    snprintf(wraw,sizeof(wraw),r.obsCoolantRaw>=0?"%d":"null",r.obsCoolantRaw);
    snprintf(oraw,sizeof(oraw),r.obsOilRaw>=0?"%d":"null",r.obsOilRaw);
    snprintf(fraw,sizeof(fraw),r.obsFuelRaw>=0?"%d":"null",r.obsFuelRaw);
    const int x=snprintf(p+end-1,cap-(end-1),
      ",\"obs_ambient_c\":%s,\"obs_coolant_c\":%s,\"obs_oil_c\":%s,"
      "\"obs_ambient_raw\":%s,\"obs_coolant_raw\":%s,\"obs_oil_raw\":%s,"
      "\"obs_fuel_raw\":%s,\"obs_fuel_lph_10s\":%s,"
      "\"obs_fuel_ul_boot\":%lu,\"obs_fuel_anomalies\":%lu,\"obs_fuel_missing\":%lu}",
      amb,water,oil,araw,wraw,oraw,fraw,rate,
      (unsigned long)r.obsFuelTotalMl1000,
      (unsigned long)r.obsFuelAnomalies,(unsigned long)r.obsFuelGaps);
    if(x<0 || (size_t)x>=cap-(end-1))break;
    const size_t end2=strlen(p);
    char davg[22];
    const float avg=(r.fuelDayActive && r.fuelDayDistanceUnits>0)
      ? (float)((double)r.fuelDayUl*10.0/(double)r.fuelDayDistanceUnits):NAN;
    logicTraceFloat(davg,sizeof(davg),avg);
    const int y=snprintf(p+end2-1,cap-(end2-1),
      ",\"fuel_day_active\":%s,\"fuel_day_l\":%.4f,"
      "\"fuel_day_km\":%.3f,\"fuel_day_l100\":%s}",
      r.fuelDayActive?"true":"false",(double)r.fuelDayUl/1000000.0,
      (double)r.fuelDayDistanceUnits/100000.0,davg);
    if(y<0 || (size_t)y>=cap-(end2-1))break;
    // Exported LOGICA_SHADOW_60s and continuous events: actual CAN snapshot,
    // candidate torque fields, and CAN-reported gear; no control side effects.
    const size_t end3=strlen(p);
    char tor1[22],tor2[22],gear[8];
    logicTraceFloat(tor1,sizeof(tor1),r.torque1Nm);
    logicTraceFloat(tor2,sizeof(tor2),r.torque2Nm);
    if(r.gearCan>=1 && r.gearCan<=8)snprintf(gear,sizeof(gear),"%d",(int)r.gearCan);
    else snprintf(gear,sizeof(gear),"null");
    const int z=snprintf(p+end3-1,cap-(end3-1),
      ",\"gear_can\":%s,\"engine_torque_candidate_nm\":%s,\"gearbox_torque_nm\":%s}",
      gear,tor1,tor2);
    if(z<0 || (size_t)z>=cap-(end3-1))break;
    // 2.7.32 launch decision trace: counters survive each launch and permit
    // end-of-day analysis even when a HOLD/CANCEL event lasts <1 second.
    const size_t end4=strlen(p);
    char pedal[22],accelerRaw[16];
    logicTraceFloat(pedal,sizeof(pedal),r.pedalCandidatePct);
    if(r.longitudinalAccelRaw)
      snprintf(accelerRaw,sizeof(accelerRaw),"%u",(unsigned)r.longitudinalAccelRaw);
    else strlcpy(accelerRaw,"null",sizeof(accelerRaw));
    const char* gateName = r.launchGate==BmwLaunchManeuver::HOLD?"HOLD":
                           r.launchGate==BmwLaunchManeuver::WAIT?"WAIT":"CLEAR";
    const int w=snprintf(p+end4-1,cap-(end4-1),
      ",\"launch_gate\":\"%s\",\"launch_hold_total\":%lu,"
      "\"launch_cancel_total\":%lu,\"launch_resume_total\":%lu,"
      "\"long_accel_raw\":%s,\"pedal_candidate_pct\":%s}",
      gateName,(unsigned long)r.launchHoldCount,
      (unsigned long)r.launchCancelCount,
      (unsigned long)r.launchResumeCount,accelerRaw,pedal);
    if(w<0 || (size_t)w>=cap-(end4-1))break;
    // 2.7.34: evidence used by the new 5 s independent driver-intent gate.
    const size_t endDriver=strlen(p);
    const int d=snprintf(p+endDriver-1,cap-(endDriver-1),
      ",\"driver_accel_positive_ms\":%lu,\"driver_accel_confirmed\":%s}",
      (unsigned long)r.driverAccelPositiveMs,
      r.driverAccelConfirmed?"true":"false");
    if(d<0 || (size_t)d>=cap-(endDriver-1))break;
    // 2.7.33: actual ordinary threshold vs the continuously calculated
    // candidate. Logged separately to explain deferred interventions.
    const size_t end5=strlen(p);
    char sportCalc[22],sportFrozen[22];
    logicTraceFloat(sportCalc,sizeof(sportCalc),r.vSportCalculated);
    logicTraceFloat(sportFrozen,sizeof(sportFrozen),r.vSportFrozen);
    const int v=snprintf(p+end5-1,cap-(end5-1),
      ",\"v_sport_calculated\":%s,\"v_sport_frozen\":%s,"
      "\"threshold_pending\":%s,\"threshold_last_event\":\"%s\","
      "\"threshold_refresh_count\":%lu}",
      sportCalc,sportFrozen,r.thresholdPending?"true":"false",
      BmwThresholdLatch::causeName((BmwThresholdLatch::Cause)r.thresholdReason),
      (unsigned long)r.thresholdRefreshes);
    if(v<0 || (size_t)v>=cap-(end5-1))break;
    const size_t end6=strlen(p);
    const int h=snprintf(p+end6-1,cap-(end6-1),
      ",\"driver_d2\":%u,\"driver_target\":%u,\"driver_handoff_state\":%u,"
      "\"driver_press_frames\":%lu,\"driver_pause_ms\":%lu,\"driver_last_press_age_ms\":%lu,\"driver_completed\":%lu}",
      (unsigned)r.driverD2,(unsigned)r.driverTarget,(unsigned)r.driverState,
      (unsigned long)r.driverPressFrames,(unsigned long)r.driverPauseMs,
      (unsigned long)r.driverLastPressAge,(unsigned long)r.driverCompleted);
    if(h<0 || (size_t)h>=cap-(end6-1))break;
    const size_t end7=strlen(p);
    const int e=snprintf(p+end7-1,cap-(end7-1),
      ",\"eco_source\":%u,\"eco_last_source\":%u,\"eco_last_release\":%u,"
      "\"eco_trigger_d2\":%u,\"eco_trigger_mode\":%u,\"eco_stabilizing\":%s,"
      "\"eco_activations\":%lu,\"eco_releases\":%lu,\"eco_trigger_ms\":%lu,"
      "\"eco_trigger_serial\":%lu,\"eco_pause_ms\":%lu}",
      (unsigned)r.ecoSource,(unsigned)r.ecoLastSource,(unsigned)r.ecoLastRelease,
      (unsigned)r.ecoTriggerD2,(unsigned)r.ecoTriggerMode,r.ecoStabilizing?"true":"false",
      (unsigned long)r.ecoActivations,(unsigned long)r.ecoReleases,(unsigned long)r.ecoTriggerMs,
      (unsigned long)r.ecoTriggerSerial,(unsigned long)r.ecoPauseMs);
    if(e<0 || (size_t)e>=cap-(end7-1))break;
    // Compact numeric schema v1; expanded into named columns by DAY216 collector.
    size_t pos=strlen(p)-1;
    int a=snprintf(p+pos,cap-pos,",\"lin08_diag_v1\":[");
    if(a<0 || (size_t)a>=cap-pos)break;
    pos+=(size_t)a;
    bool fit=true;
    for(unsigned k=0;k<sizeof(r.lin08DiagRow)/sizeof(r.lin08DiagRow[0]);++k){
      a=snprintf(p+pos,cap-pos,k?",%lu":"%lu",(unsigned long)r.lin08DiagRow[k]);
      if(a<0 || (size_t)a>=cap-pos){fit=false;break;}
      pos+=(size_t)a;
    }
    if(!fit || cap-pos<3)break;
    p[pos++]=']';p[pos++]='}';p[pos]=0;
    // Optional extension: if packet cap is reached, restore the original
    // complete JSON, never block the FIFO or discard the old schema.
    BmwLinTiming::appendJson(p,cap,pos,r.linTiming);
    // Alias only: all three values already exist in mandatory driver_* keys.
    // Preserve timing and the original packet if no room is left for the alias.
    const size_t aliasEnd=strlen(p);
    const int alias=snprintf(p+aliasEnd-1,cap-(aliasEnd-1),
      ",\"driver_gesture_v1\":[%u,%lu,%lu]}", (unsigned)r.driverState,
      (unsigned long)r.driverPauseMs,(unsigned long)r.driverCompleted);
    if(alias<0 || (size_t)alias>=cap-(aliasEnd-1)){
      p[aliasEnd-1]='}';p[aliasEnd]=0;
    }
    // Optional bounded diagnostics after all existing fields; do not extend
    // buffer or lose the original JSON when the optional suffix cannot fit.
    const size_t glideEnd=strlen(p);
    const int g=snprintf(p+glideEnd-1,cap-(glideEnd-1),
      ",\"glide_diag_v1\":[%u,%u,%u,%u]}", (unsigned)r.glideState,
      (unsigned)r.glideLatch,(unsigned)r.glideNet,(unsigned)r.glideSportReady);
    if(g<0 || (size_t)g>=cap-(glideEnd-1)){
      p[glideEnd-1]='}';p[glideEnd]=0;
    }
    const size_t planEnd=strlen(p);
    const int dp=snprintf(p+planEnd-1,cap-(planEnd-1),
      ",\"dayplan_diag_v1\":[%u,%u,%u,%u,%u,%.2f,%.2f,%.2f,%.1f,%.1f]}",
      (unsigned)r.planActive,(unsigned)r.planZone,(unsigned)r.planCount,(unsigned)r.planPending,
      (unsigned)r.planStartMinute,(double)r.planBaseKm,(double)r.planBudgetKm,
      (double)r.planEffectiveKm,(double)r.planChargePoints,(double)r.planStartSoc);
    if(dp<0 || (size_t)dp>=cap-(planEnd-1)){p[planEnd-1]='}';p[planEnd]=0;}
    if(!mqtt.publish(NET_TELEMETRY_TOPIC,p,false))break;
    xQueueReceive(logicTraceQueue,&r,0); // reuse the already-consumed row, no second stack object
  }
}
