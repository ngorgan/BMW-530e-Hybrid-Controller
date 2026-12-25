#pragma once
// REMOTE LIN test extension, NOT a vehicle operation mode.
// MQTT callback parses and queues only. LIN3 state is touched in Arduino main loop.
// Command transport: V1|0123456789abcdef|1795361234|SPORT (QoS0, non-retained).
// Never publish or execute retained/expired commands. ACK means local firmware state,
// ARMED is local; BMW_CONFIRMED means fresh PID49 feedback, not RPM.
#include <time.h>
#include <ctype.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <esp_system.h>

struct RemoteLinCommand { char id[17]; char action[9]; int64_t issuedSec; };
struct RemoteLinAck { char id[17]; char action[9]; char result[14]; char detail[64]; };
struct RemoteLinStatus {
  char bootId[9];
  uint32_t modeAgeMs,modeSerial,verifyFrames;
  uint8_t verifyResult,verifyTarget,verifyBefore;
  bool modeFresh;
  uint32_t uptime, pid49, txCompleted, aborted, bridgeRecoveries, panelMode, carMode;
  uint32_t hwQueued, hwTimeouts, muxFailures, lastStartLagUs;
  uint32_t lastAbortCode, lastGateBits, armRejectReason, armRejectCount;
  uint32_t rejectGate, rejectCarLow, rejectUartBusy, rejectFifo, rejectNotStationary, rejectLate;
  uint32_t panelOk, panelBad, physicalPriority, fastPid49, fastMissed, bridgeFaults;
  uint32_t pid08Headers,pid08Good,pid08Bad,pid08Stable,pid08D2,pid08Counter;
  uint32_t pid08Injected,pid08Attempts,pid08Abort,pid08Error,pid08Lag, pid08Mismatch, pid08D5Mismatch, pid08Priority, pid08Phase;
  uint32_t pid08Watchdog,pid08WatchdogStage;
  uint32_t carForwardDuringGate, ownEchoIgnored, panelReplyMasked;
  bool pid08Active, pid08Confirmed;
  bool armed, busy;
  bool bridge, ready, hwReady, stationary, carMaster;
  bool traceActive; uint32_t traceRun, traceHead, traceBuffer, traceLost;
  BmwLin08Diagnostics pid08Diag;
  uint32_t captureOverwritten,waitEpisodes,waitMask,waitGateChecks[8],waitArmErrors;
  uint64_t waitNeededMs;
  BmwSocStability socDiag;
  uint32_t socCandidateAgeMs;
};
static QueueHandle_t remoteLinCommandQ=nullptr;
static QueueHandle_t remoteLinAckQ=nullptr;
static QueueHandle_t remoteLinStatusQ=nullptr;
static uint32_t remoteLinStatusAtMs=0;
static char remoteLinLastId[17]={};
static uint32_t remoteLinLastTestMs=0;
static RemoteLinCommand remoteLinInFlight={};
static bool remoteLinInFlightActive=false;
// Shared manual controller for HTTP and MQTT, executed only in loop().
static bool lin08ManualActive=false;
static uint8_t lin08ManualMode=0,lin08ManualAttempts=0;
static uint32_t lin08ManualStartMs=0,lin08ManualPhysical0=0;
static const char* lin08ManualResult="IDLE";
// An ESP restart is requested ONLY from the main loop. No LIN gate or speed
// condition is applied: recovery must remain possible when LIN08 is stuck.
// Fresh command over authenticated MQTT; never retained, never persisted.
static char remoteLinBootId[9]={};
static bool remoteLinResetPending=false;
static uint32_t remoteLinResetAtMs=0;

static void remoteLinSetup() {
  snprintf(remoteLinBootId,sizeof(remoteLinBootId),"%08lx",(unsigned long)esp_random());
  remoteLinCommandQ=xQueueCreate(2,sizeof(RemoteLinCommand));
  remoteLinAckQ=xQueueCreate(4,sizeof(RemoteLinAck));
  remoteLinStatusQ=xQueueCreate(1,sizeof(RemoteLinStatus));
  if(!remoteLinCommandQ || !remoteLinAckQ || !remoteLinStatusQ)
    Serial.println("RemoteLIN: queue allocation failed; remote commands disabled");
}
static void remoteLinOnMqtt(char* topic, uint8_t* payload, unsigned int length) {
  if(strcmp(topic,"bmw/esp/lin/cmd")!=0 || !remoteLinCommandQ ||
     length<22 || length>90) return;
  char buf[91] = {};
  memcpy(buf,payload,length);
  int separators=0;for(unsigned i=0;i<length;i++)if(buf[i]=='|')separators++;
  if(separators!=3)return;
  char *ctx=nullptr;
  char *ver=strtok_r(buf,"|",&ctx);
  char *id=strtok_r(nullptr,"|",&ctx);
  char *when=strtok_r(nullptr,"|",&ctx);
  char *action=strtok_r(nullptr,"|",&ctx);
  if(!ver || strcmp(ver,"V1") || !id || !when || !action ||
      strtok_r(nullptr,"|",&ctx) || strlen(id)!=16 || strlen(when)!=10) return;
  for(unsigned i=0;i<16;i++) if(!isxdigit((unsigned char)id[i])) return;
  for(unsigned i=0;i<10;i++) if(!isdigit((unsigned char)when[i])) return;
  if(strcmp(action,"SPORT") && strcmp(action,"COMFORT") &&
     strcmp(action,"ECO") && strcmp(action,"STOP") &&
     strcmp(action,"RESET") &&
     strcmp(action,"CAPSTART") && strcmp(action,"CAPSTOP") &&
     strcmp(action,"MARKS") && strcmp(action,"MARKC") &&
     strcmp(action,"MARKE") && strcmp(action,"MARKR") &&
     strcmp(action,"MARKF"))return;
  const int64_t issued=(int64_t)atoll(when);
  const int64_t current=(int64_t)time(nullptr);
  // Reject requests from the past or the future. No queue survives reboot.
  if(current<1730000000 || issued<current-2 || issued>current+1)return;
  RemoteLinCommand cmd={};
  strlcpy(cmd.id,id,sizeof(cmd.id));
  strlcpy(cmd.action,action,sizeof(cmd.action));
  cmd.issuedSec=issued;
  (void)xQueueSend(remoteLinCommandQ,&cmd,0); // Overflow = dropped, NEVER deferred execution.
}
static void remoteLinAckCommand(const RemoteLinCommand& cmd, const char* result, const char* detail) {
  if(!remoteLinAckQ)return;
  RemoteLinAck ack={};
  strlcpy(ack.id,cmd.id,sizeof(ack.id));
  strlcpy(ack.action,cmd.action,sizeof(ack.action));
  strlcpy(ack.result,result,sizeof(ack.result));
  strlcpy(ack.detail,detail,sizeof(ack.detail));
  (void)xQueueSend(remoteLinAckQ,&ack,0);
}
static bool lin08ManualAllowed(){
  return !autoLinVirtualBlocked() && !otaPendingVerify && !otaUploadInProgress && !otaHandleOpen &&
    !remoteOtaBusy && !remoteLinResetPending && !otaRestartAtMs &&
    !linTraceActive && !linTraceBuffered() && lin3Ready && lin3HwReady &&
    lin2Active && lin1Baud==19200 && lin2LastBreakMaster==1 &&
    vehicleSession==SESSION_AWAKE && car.speedValid && car.socValid && car.rpmValid &&
    lin08PhysicalLast.data[2]==0;
}
static void lin08ManualCancel(){
  if(lin08ManualActive)lin08Cancel(18);
  lin08ManualActive=false;lin08ManualResult="CANCELLED";
}
static const char* lin08ManualStart(uint8_t mode){
  if(lin08ManualActive)return "MANUAL_BUSY";
  if(!lin08ManualAllowed())return "MANUAL_GATE";
  const char* error=lin08Request(mode);
  if(error && strcmp(error,"BMW_ALREADY_SELECTED"))return error;
  lin08ManualMode=mode;lin08ManualAttempts=error?0:1;
  lin08ManualStartMs=millis();lin08ManualPhysical0=lin08PhysicalPressSerial;
  lin08ManualActive=!error;lin08ManualResult=error?"BMW_CONFIRMED":"ARMED";
  return nullptr;
}
static void lin08ManualTick(){
  if(!lin08ManualActive)return;
  const uint32_t now=millis();
  if(!lin08ManualAllowed() || lin08ManualPhysical0!=lin08PhysicalPressSerial){
    lin08ManualCancel();return;
  }
  const BmwLinModeFeedback f=lin3FeedbackSnapshot();
  if(lin08Verify.result==BmwLinModeVerify::CONFIRMED){
    lin08ManualResult=(f.fresh(now) && f.mode==lin08ManualMode)?"BMW_CONFIRMED":"BMW_UNCERTAIN";
    lin08ManualActive=false;return;
  }
  if(lin08Verify.result==BmwLinModeVerify::CONFLICT){
    lin08ManualResult="BMW_UNCERTAIN";lin08ManualActive=false;return;
  }
  // The explicit manual request expires; never execute a stale retry later.
  if((uint32_t)(now-lin08ManualStartMs)>10000U){
    lin08Cancel(19);lin08ManualActive=false;lin08ManualResult="BMW_UNCERTAIN";return;
  }
  if(lin08Verify.result==BmwLinModeVerify::UNCHANGED){
    if(lin08ManualAttempts>=2 || !f.fresh(now) || f.mode!=lin08Verify.before ||
       f.changes!=lin08Verify.beforeChanges){
      lin08ManualResult="BMW_UNCHANGED";lin08ManualActive=false;return;
    }
    const char* error=lin08Request(lin08ManualMode,&f);
    if(!error){++lin08ManualAttempts;lin08ManualResult="RETRY_ARMED";return;}
    if(!strcmp(error,"BMW_ALREADY_SELECTED")){
      lin08ManualResult="BMW_CONFIRMED";lin08ManualActive=false;return;
    }
  }
}
static void remoteLinMainLoop() {
  if(!remoteLinCommandQ)return;
  RemoteLinCommand cmd={};
  if(xQueueReceive(remoteLinCommandQ,&cmd,0)!=pdTRUE)return;
  const int64_t now=(int64_t)time(nullptr);
  if(now<1730000000 || cmd.issuedSec<now-2 || cmd.issuedSec>now+1) {
    remoteLinAckCommand(cmd,"REJECTED","EXPIRED_IN_QUEUE");return;
  }
  if(strcmp(remoteLinLastId,cmd.id)==0){remoteLinAckCommand(cmd,"REJECTED","DUPLICATE");return;}
  strlcpy(remoteLinLastId,cmd.id,sizeof(remoteLinLastId));
  if(remoteLinResetPending){
    remoteLinAckCommand(cmd,"REJECTED","RESET_PENDING");return;
  }
  if(strcmp(cmd.action,"RESET")==0){
    // A reboot of an unconfirmed OTA image would cause a rollback on next boot.
    // Do not interrupt a firmware transfer/install either. No CAN-speed gate.
    if(otaPendingVerify || otaUploadInProgress || remoteOtaBusy ||
       otaRestartAtMs || remoteStageReady || remoteDownloadRequested ||
       otaHandleOpen){
      remoteLinAckCommand(cmd,"REJECTED","OTA_BUSY_OR_UNCONFIRMED");return;
    }
    remoteLinResetPending=true;
    remoteLinResetAtMs=millis()+1800UL; // let MQTT task publish ACK first
    remoteLinAckCommand(cmd,"REBOOTING","ESP_RESTART_1800MS");
    return;
  }
  // Passive dual-bus capture. CAN stationary is NOT required for passive observation;
  // virtual LIN3 still requires fresh zero speed in remoteLinTryVirtual().
  // Captura continua indiferent de viteza, starea CAN sau BRIDGE.
  // NEVER try virtual LIN3 while recording.
  if(strcmp(cmd.action,"CAPSTART")==0){
    // Recording only: no TX, no special CAN/LIN state and no stationarity gate.
    const bool started=linTraceBegin();
    remoteLinAckCommand(cmd,started?"ACCEPTED":"REJECTED",
                        started?"TRACE_STARTED_90S":"TRACE_ACTIVE_OR_BUFFER_PENDING");return;
  }
  if(strcmp(cmd.action,"CAPSTOP")==0){
    linTraceStop();remoteLinAckCommand(cmd,"ACCEPTED","TRACE_STOPPED_DRAINING");return;
  }
  if(!strcmp(cmd.action,"MARKS") || !strcmp(cmd.action,"MARKC") ||
     !strcmp(cmd.action,"MARKE") || !strcmp(cmd.action,"MARKR") ||
     !strcmp(cmd.action,"MARKF")){
    uint8_t label=!strcmp(cmd.action,"MARKS")?1:
                  !strcmp(cmd.action,"MARKC")?2:
                  !strcmp(cmd.action,"MARKE")?3:
                  !strcmp(cmd.action,"MARKR")?4:5;
    bool ok=linTraceMark(label);
    remoteLinAckCommand(cmd,ok?"ACCEPTED":"REJECTED",ok?"TRACE_MARKED":"TRACE_NOT_RUNNING");return;
  }
  if(strcmp(cmd.action,"STOP")==0){
    autoLinCancelTx("CANCEL MQTT; autoritate neschimbata");
    remoteLinInFlightActive=false;
    lin08ManualCancel();
    lin2OverrideArmed=false;lin3ModeByte=0;lin3Budget=0;
    lin08Cancel(20);lin08RequestedMode=0;
    lin3LastNote="Remote CANCEL: current reply finishes naturally";
    remoteLinAckCommand(cmd,"ACCEPTED","CANCEL_TX_ONLY_AUTHORITY_UNCHANGED");return;
  }
  if(remoteLinLastTestMs && (uint32_t)(millis()-remoteLinLastTestMs)<6000U) {
    remoteLinAckCommand(cmd,"REJECTED","RATE_LIMIT");return;
  }
  if(lin08ManualActive || remoteLinInFlightActive){
    remoteLinAckCommand(cmd,"REJECTED","MANUAL_BUSY");return;
  }
  if(autoLinVirtualBlocked()){
    remoteLinAckCommand(cmd,"REJECTED","PHYSICAL_OR_BRIDGE_ONLY");return;
  }
  // One-shot manual preference: never permanently disable AUTO. Even a
  // rejected manual command must leave the decision engine functioning.
  autoLinManualArm();
  const uint8_t mode=!strcmp(cmd.action,"SPORT")?0x23:
                     !strcmp(cmd.action,"COMFORT")?0x43:0x63;
  const char* problem=lin08ManualStart(mode);
  if(problem){remoteLinAckCommand(cmd,"REJECTED",problem);return;}
  remoteLinLastTestMs=millis();
  if(!lin08ManualActive){
    autoLinManualTxComplete(mode);
    remoteLinAckCommand(cmd,"CONFIRMED","BMW_PID49_ALREADY_SELECTED");return;
  }
  remoteLinInFlight=cmd;
  remoteLinInFlightActive=true;
  remoteLinAckCommand(cmd,"ARMED","LIN08_REQUEST_ARMED");
}
static void remoteLinResetTick() {
  if(remoteLinResetPending && (int32_t)(millis()-remoteLinResetAtMs)>=0) {
    // Do not interrupt an OTA operation that began during the 1.8s ACK window.
    if(otaPendingVerify || otaUploadInProgress || remoteOtaBusy ||
       otaRestartAtMs || remoteStageReady || remoteDownloadRequested ||
       otaHandleOpen) {
      remoteLinResetPending=false;
      return;
    }
    // Do not try to release a stranded LIN ISR state here; reboot resets the
    // peripherals and setup() starts the default automatic physical bridge.
    ESP.restart();
  }
}
// A terminal ACK means either fresh BMW mode confirmation or failure/uncertainty.
static void remoteLinPollResult() {
  lin08ManualTick(); // also handles HTTP commands with no MQTT ACK
  if(!remoteLinInFlightActive || lin08ManualActive)return;
  if(!strcmp(lin08ManualResult,"BMW_CONFIRMED")){
    autoLinManualTxComplete(lin08ManualMode);
    remoteLinAckCommand(remoteLinInFlight,"CONFIRMED","BMW_PID49_MODE_CONFIRMED");
  } else {
    remoteLinAckCommand(remoteLinInFlight,"FAILED",lin08ManualResult);
  }
  remoteLinInFlightActive=false;
}
static void remoteLinCaptureStatus() {
  if(!remoteLinStatusQ)return;
  const uint32_t now=millis();
  if((uint32_t)(now-remoteLinStatusAtMs)<1000UL)return;
  remoteLinStatusAtMs=now;
  RemoteLinStatus st={};
  st.uptime=now/1000UL;
  strlcpy(st.bootId,remoteLinBootId,sizeof(st.bootId));
  st.pid49=lin3Pid49Seen;st.txCompleted=lin3TxCompleted;st.aborted=lin3Aborted;
  const BmwLinModeFeedback f=lin3FeedbackSnapshot();
  st.bridgeRecoveries=lin3BridgeRecoveryCount;st.panelMode=lin3PanelMode;st.carMode=f.mode;
  st.modeFresh=f.fresh(now);st.modeAgeMs=f.run?now-f.lastMs:UINT32_MAX;st.modeSerial=f.serial;
  st.verifyFrames=lin08Verify.frames;st.verifyTarget=lin08Verify.target;st.verifyBefore=lin08Verify.before;
  st.verifyResult=(uint8_t)lin08Verify.result;
  st.hwQueued=lin3HwQueued; st.hwTimeouts=lin3HwTimeouts;
  st.muxFailures=lin3MuxFailures;st.lastStartLagUs=lin3LastStartLagUs;
  st.lastAbortCode=lin3LastAbortCode;st.lastGateBits=lin3LastGateBits;
  st.armRejectReason=lin3ArmRejectReason;st.armRejectCount=lin3ArmRejectCount;
  st.rejectGate=lin3RejectGate;st.rejectCarLow=lin3RejectCarLow;
  st.rejectUartBusy=lin3RejectUartBusy;st.rejectFifo=lin3RejectFifo;
  st.rejectNotStationary=lin3RejectNotStationary;st.rejectLate=lin3RejectLate;
  st.panelOk=lin3PanelOk;st.panelBad=lin3PanelBad;
  st.physicalPriority=lin3PhysicalPriority;
  st.fastPid49=lin2FastPid49Matches;st.fastMissed=lin2FastMissed;
  st.bridgeFaults=lin3BridgeFaults;
  st.traceActive=linTraceActive;st.traceRun=linTraceRun;
  st.traceHead=__atomic_load_n(&linTraceHead,__ATOMIC_ACQUIRE);
  st.traceBuffer=linTraceBuffered();st.traceLost=linTraceLost;
  st.pid08Headers=lin08HeadCount;st.pid08Good=lin08Good;st.pid08Bad=lin08Bad;
  st.pid08Stable=lin08StableCounter;st.pid08D2=lin08PhysicalLast.data[2];
  st.pid08Counter=lin08PhysicalLast.data[1];
  st.pid08Injected=lin08Injected;st.pid08Attempts=lin08Attempts;
  st.pid08Abort=lin08Abort;st.pid08Error=lin08LastError;st.pid08Lag=lin08LastStartLag;
  st.pid08Mismatch=lin08CounterMismatch;st.pid08D5Mismatch=lin08D5Mismatch;
  st.pid08Priority=lin08PhysicalPriority;st.pid08Phase=lin08CommandPhase;
  st.pid08Watchdog=lin08WatchdogTrips;st.pid08WatchdogStage=lin08WatchdogStage;
  st.carForwardDuringGate=lin2CarDuringGate;
  st.ownEchoIgnored=lin2OwnEchoIgnored;
  st.panelReplyMasked=lin2PanelReplyMasked;
  st.pid08Active=lin08CommandActive;st.pid08Confirmed=lin08LastConfirmedMs!=0;
  st.armed=lin2OverrideArmed;st.busy=lin2OverrideBusy;
  st.bridge=lin2Active;st.ready=lin3Ready;st.hwReady=lin3HwReady;
  st.stationary=lin3Stationary();st.carMaster=(lin2LastBreakMaster==1);
  st.pid08Diag=lin08Diag;st.captureOverwritten=lin08CaptureOverwritten;
  st.waitEpisodes=linWaitDiag.episodes;st.waitMask=linWaitDiag.mask;
  st.waitNeededMs=linWaitDiag.elapsed(now);st.waitArmErrors=linWaitDiag.armErrors;
  memcpy(st.waitGateChecks,linWaitDiag.gateChecks,sizeof(st.waitGateChecks));
  st.socDiag=bmwSocStability;
  st.socCandidateAgeMs=st.socDiag.pending?(uint32_t)(now-st.socDiag.candidateSince):0;
  xQueueOverwrite(remoteLinStatusQ,&st);
}
static void remoteLinNetworkTick(PubSubClient& client) {
  if(!client.connected())return;
  RemoteLinAck ack={};
  if(remoteLinAckQ && xQueueReceive(remoteLinAckQ,&ack,0)==pdTRUE) {
    char payload[300];
    int n=snprintf(payload,sizeof(payload),
       "{\"id\":\"%s\",\"action\":\"%s\",\"result\":\"%s\",\"detail\":\"%s\"}",
       ack.id,ack.action,ack.result,ack.detail);
    if(n>0 && n<(int)sizeof(payload))client.publish("bmw/esp/lin/ack",payload,false);
  }
  RemoteLinStatus st={};
  if(remoteLinStatusQ && xQueueReceive(remoteLinStatusQ,&st,0)==pdTRUE) {
    char payload[2200];
    int n=snprintf(payload,sizeof(payload),
       "{\"up\":%lu,\"bootId\":\"%s\",\"bridge\":%s,\"ready\":%s,\"hwReady\":%s,"
       "\"stationary\":%s,\"master\":\"%s\",\"pid49\":%lu,\"txCompleted\":%lu,"
       "\"aborted\":%lu,\"bridgeRecoveries\":%lu,\"panelMode\":%lu,\"carMode\":%lu,"
       "\"carModeFresh\":%s,\"carModeAgeMs\":%lu,\"carModeSerial\":%lu,"
       "\"verification\":{\"state\":\"%s\",\"target\":%u,\"before\":%u,\"txFrames\":%lu},"
       "\"diag\":{\"hwQueued\":%lu,\"hwTimeouts\":%lu,\"muxFailures\":%lu,"
       "\"lastStartLagUs\":%lu,\"lastAbortCode\":%lu,\"lastGateBits\":%lu,"
       "\"armRejectReason\":%lu,\"armRejectCount\":%lu,"
       "\"rejectGate\":%lu,\"rejectCarLow\":%lu,\"rejectUartBusy\":%lu,"
       "\"rejectFifo\":%lu,\"rejectNotStationary\":%lu,\"rejectLate\":%lu,"
       "\"panelOk\":%lu,\"panelBad\":%lu,\"physicalPriority\":%lu,"
       "\"fastPid49\":%lu,\"fastMissed\":%lu,\"bridgeFaults\":%lu,"
       "\"armed\":%s,\"busy\":%s},"
       "\"lin08\":{\"headers\":%lu,\"valid\":%lu,\"bad\":%lu,"
       "\"stable\":%lu,\"d2\":%lu,\"counter\":%lu,"
       "\"injected\":%lu,\"attempts\":%lu,\"aborted\":%lu,"
       "\"error\":%lu,\"lagUs\":%lu,\"counterMismatch\":%lu,"
       "\"d5Mismatch\":%lu,\"priority\":%lu,\"phase\":%lu,"
       "\"watchdog\":%lu,\"watchdogStage\":%lu,"
       "\"carForwardDuringGate\":%lu,\"ownEchoIgnored\":%lu,"
       "\"panelReplyMasked\":%lu,"
       "\"active\":%s,\"bmwModeObserved\":%s},"
       "\"capture\":{\"active\":%s,\"run\":%lu,\"recorded\":%lu,"
       "\"buffer\":%lu,\"lost\":%lu}}",
       (unsigned long)st.uptime,st.bootId,st.bridge?"true":"false",st.ready?"true":"false",
       st.hwReady?"true":"false",st.stationary?"true":"false",st.carMaster?"CAR":"UNKNOWN",
       (unsigned long)st.pid49,(unsigned long)st.txCompleted,(unsigned long)st.aborted,
       (unsigned long)st.bridgeRecoveries,(unsigned long)st.panelMode,(unsigned long)st.carMode,
       st.modeFresh?"true":"false",(unsigned long)st.modeAgeMs,(unsigned long)st.modeSerial,
       BmwLinModeVerify::name((BmwLinModeVerify::Result)st.verifyResult),(unsigned)st.verifyTarget,
       (unsigned)st.verifyBefore,(unsigned long)st.verifyFrames,
       (unsigned long)st.hwQueued,(unsigned long)st.hwTimeouts,(unsigned long)st.muxFailures,
       (unsigned long)st.lastStartLagUs,(unsigned long)st.lastAbortCode,(unsigned long)st.lastGateBits,
       (unsigned long)st.armRejectReason,(unsigned long)st.armRejectCount,
       (unsigned long)st.rejectGate,(unsigned long)st.rejectCarLow,(unsigned long)st.rejectUartBusy,
       (unsigned long)st.rejectFifo,(unsigned long)st.rejectNotStationary,(unsigned long)st.rejectLate,
       (unsigned long)st.panelOk,(unsigned long)st.panelBad,(unsigned long)st.physicalPriority,
       (unsigned long)st.fastPid49,(unsigned long)st.fastMissed,(unsigned long)st.bridgeFaults,
       st.armed?"true":"false",st.busy?"true":"false",
       (unsigned long)st.pid08Headers,(unsigned long)st.pid08Good,(unsigned long)st.pid08Bad,
       (unsigned long)st.pid08Stable,(unsigned long)st.pid08D2,(unsigned long)st.pid08Counter,
       (unsigned long)st.pid08Injected,(unsigned long)st.pid08Attempts,(unsigned long)st.pid08Abort,
       (unsigned long)st.pid08Error,(unsigned long)st.pid08Lag,(unsigned long)st.pid08Mismatch,
       (unsigned long)st.pid08D5Mismatch,(unsigned long)st.pid08Priority,(unsigned long)st.pid08Phase,
       (unsigned long)st.pid08Watchdog,(unsigned long)st.pid08WatchdogStage,
       (unsigned long)st.carForwardDuringGate,(unsigned long)st.ownEchoIgnored,
       (unsigned long)st.panelReplyMasked,
       st.pid08Active?"true":"false",st.pid08Confirmed?"true":"false",
       st.traceActive?"true":"false",(unsigned long)st.traceRun,
       (unsigned long)st.traceHead,(unsigned long)st.traceBuffer,(unsigned long)st.traceLost);
    if(n>0 && n<(int)sizeof(payload)){
      // Extend the ordinary status, rather than publish a new message type
      // that an older dashboard could mistake for its live LIN status.
      // Alternate small diagnostic blocks, at most one per status message.
      static uint32_t lastDiagUp=0;
      static uint8_t diagNext=0;
      if(!lastDiagUp || (uint32_t)(st.uptime-lastDiagUp)>=7U){
        lastDiagUp=st.uptime;
        const int base=n-1; // replace final object-closing brace
        const BmwLin08Diagnostics& d=st.pid08Diag;
        int added;
        if(diagNext==0){
          added=snprintf(payload+base,sizeof(payload)-base,
            ",\"lin_diag\":{\"capture_overwritten\":%lu,\"capture_process_max_us\":%lu,"
            "\"response_delay_max_us\":%lu,\"response_delay_samples\":%lu,"
            "\"bad_edges\":%lu,\"bad_decode\":%lu,\"bad_crc8\":%lu,\"bad_checksum\":%lu,\"bad_both\":%lu,"
            "\"bad_counter\":%lu,\"bad_interval\":%lu,\"first_baseline\":%lu}}",
            (unsigned long)st.captureOverwritten,(unsigned long)d.processMaxUs,
            (unsigned long)d.responseDelayMaxUs,(unsigned long)d.responseDelaySamples,
            (unsigned long)d.badEdges,(unsigned long)d.badDecode,(unsigned long)d.badCrc8,
            (unsigned long)d.badChecksum,(unsigned long)d.badBoth,(unsigned long)d.badCounter,
            (unsigned long)d.badInterval,(unsigned long)d.firstBaseline);
        }else if(diagNext==1){
          added=snprintf(payload+base,sizeof(payload)-base,
            ",\"wait_diag\":{\"wait_lin_needed_ms\":%llu,\"wait_lin_episodes\":%lu,\"wait_lin_mask\":%lu,"
            "\"wait_gate_checks\":[%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu],\"wait_arm_errors\":%lu}}",
            (unsigned long long)st.waitNeededMs,(unsigned long)st.waitEpisodes,(unsigned long)st.waitMask,
            (unsigned long)st.waitGateChecks[0],(unsigned long)st.waitGateChecks[1],
            (unsigned long)st.waitGateChecks[2],(unsigned long)st.waitGateChecks[3],
            (unsigned long)st.waitGateChecks[4],(unsigned long)st.waitGateChecks[5],
            (unsigned long)st.waitGateChecks[6],(unsigned long)st.waitGateChecks[7],
            (unsigned long)st.waitArmErrors);
        }else{
          const BmwSocStability& q=st.socDiag;
          added=snprintf(payload+base,sizeof(payload)-base,
            ",\"soc_diag\":{\"raw_b5\":%u,\"accepted_b5\":%u,\"valid\":%s,\"pending\":%s,"
            "\"candidate_samples\":%u,\"candidate_ms\":%lu,\"qualified\":%lu,"
            "\"rejected_windows\":%lu,\"rejected_zero_windows\":%lu,\"invalid_raw\":%lu,\"gaps\":%lu}}",
            (unsigned)q.raw,(unsigned)q.accepted,q.valid?"true":"false",q.pending?"true":"false",
            (unsigned)q.samples,(unsigned long)st.socCandidateAgeMs,(unsigned long)q.qualified,
            (unsigned long)q.rejectedWindows,(unsigned long)q.rejectedZeroWindows,
            (unsigned long)q.invalidRaw,(unsigned long)q.gaps);
        }
        diagNext=(diagNext+1)%3;
        // Existing desktop accepts <=2048 bytes. Preserve the base status
        // on overflow rather than publishing truncated or oversized JSON.
        if(added<0 || (size_t)added>=sizeof(payload)-base || base+added>2048){
          payload[base]='}';payload[base+1]=0;
        }
      }
      client.publish("bmw/esp/lin/status",payload,false);
    }
  }
}
