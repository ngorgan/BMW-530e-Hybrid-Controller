#pragma once
// LIN08 INTERCEPT1: observational decoder + optional controlled response-slot substitution.
// The BMW (CAR) publishes header PID 0x08; physical PANEL is the responder.
// A queued virtual button substitutes PANEL->CAR for a whole 9-byte response ONLY.
// Normal GPIO LIN2 forwarding remains the default, including when CAN is moving.
// The protocol values are inferred from two recordings; OEM semantics NOT established.
#include "BMW_Lin08Protocol.h"
#include "BMW_LinDiagnostics.h"
#include "BMW_Lin08RawCapture.h"
static BmwLin08RawQueue lin08RawQueue;
#include <driver/gptimer.h>
#include <driver/uart.h>
#include <hal/uart_ll.h>
#include <esp_rom_gpio.h>
#include <soc/gpio_sig_map.h>
#include <esp_timer.h>
#include "BMW_LinPanelUart.h"

static constexpr uint32_t LIN08_BAUD=19200;
static constexpr uint32_t LIN08_REPLY_TOTAL_US=4688; // 9 x 10 / 19200
static constexpr uint32_t LIN08_RX_CAPTURE_US=5650;
static constexpr uint32_t LIN08_REPLY_PROP_DELAY_US=17;
static constexpr uint8_t LIN08_MAX_RX_EDGES=160;
static constexpr uint8_t LIN08_FAST_TOL_US=22;

struct Lin08Edge {uint32_t at;uint8_t level;};
static DRAM_ATTR volatile Lin08Edge lin08Edges[LIN08_MAX_RX_EDGES];
static volatile uint8_t lin08NEdges=0;
static volatile bool lin08Capturing=false;
static DRAM_ATTR volatile uint32_t lin08CaptureOverwritten=0;
static volatile uint32_t lin08CaptureStart=0;
static volatile uint32_t lin08GateStartUs=0;
static volatile uint32_t lin08PhysicalResponseStart=0;
static volatile uint32_t lin08HeadCount=0, lin08Good=0, lin08Bad=0,lin08Overruns=0;
static volatile uint32_t lin08LastValidMs=0;
static volatile uint32_t lin08LastReplyUs=0;
static BmwLin08Frame lin08PhysicalLast={};
static uint8_t lin08StableCounter=0;
static uint32_t lin08RxSerial=0,lin08PacketPreparedSerial=0;
static uint32_t lin08PhysicalPressSerial=0; // loop only, counts real non-neutral replies
static uint8_t lin08PacketPreparedPhase=0;
static volatile uint32_t lin08CounterMisses=0,lin08PhysicalPriority=0;
static volatile uint32_t lin08CounterMismatch=0,lin08D5Mismatch=0;
static volatile uint32_t lin08Prepared=0,lin08Attempts=0,lin08Injected=0,lin08Abort=0;
static volatile uint32_t lin08Late=0,lin08Skipped=0,lin08NoPhysicalEdge=0;
static volatile uint32_t lin08LastStartLag=0,lin08LastError=0;
static volatile uint32_t lin08BusRecovered=0,lin08OldPid49Tx=0;
// Bound every full response-slot interception, even if GPTimer never fires.
static volatile uint32_t lin08WatchdogTrips=0,lin08WatchdogStage=0;
static volatile uint32_t lin08WatchdogGateAgeUs=0; // snapshot before timer-stage reset
static constexpr uint32_t LIN08_MAX_GATE_US=15000U;
static uint8_t lin08HeaderPhase=0,lin08HeaderEdge=0;
static uint32_t lin08HeaderPrev=0,lin08HeaderCharStart=0;
static volatile bool lin08MaskSlot=false,lin08SlotTxQueued=false,lin08TxOutcome=false;
static volatile uint32_t lin08TxStartedUs=0;
static volatile uint32_t lin08FinishLimitUs=0;
static volatile uint32_t lin08ActualStartUs=0;
static volatile uint8_t lin08TxCounter=0,lin08TxD5=0;
static DRAM_ATTR uint8_t lin08TxBytes[9]={};
static volatile bool lin08PacketReady=false;
static volatile bool lin08CommandActive=false;
static uint8_t lin08CommandPhase=0,lin08CommandRepeats=0,lin08CommandA=0,lin08CommandB=0;
static uint8_t lin08RequestedMode=0;
static uint32_t lin08CommandExpiresMs=0;
static volatile uint32_t lin08CommandExpiresUs=0;
static uint32_t lin08LastSentMs=0;
static DRAM_ATTR volatile uint32_t lin08SentAtUs=0;
static uint32_t lin08SentSeen=0;
static uint32_t lin08LastConfirmedMs=0;
// Diagnostic snapshot only, written in the main loop, never in the ISR.
// A sequence end is retained until the next active sequence ends.
static uint32_t lin08DiagEndSerial=0,lin08DiagStartMs=0,lin08DiagTx0=0,lin08DiagAttempt0=0;
static uint32_t lin08DiagEnd[13]={};


// A local UART reply drives TX_CAR; its electrically echoed RX_CAR edges
// must NOT be copied to TX_PANEL. Master headers are forwarded normally,
// including while PANEL->CAR is masked. UART idle is checked directly so
// the next genuine CAR header is not lost while stage-4 completion waits.
static bool IRAM_ATTR lin08IsOwnCarTxEcho() {
  return lin08SlotTxQueued &&
         !uart_ll_is_tx_idle(UART_LL_GET_HW(LIN3_TX_UART));
}

// ISR tap added to CAR edge-forwarder. Independent of the legacy PID 0x49 observer.
static void IRAM_ATTR lin08OnCarEdge(int level,uint32_t now,bool breakEnded){
  if(level==0)linPanelUartBoundary(now);
  if(breakEnded){linPanelUartBreak();lin08HeaderPhase=1;lin08HeaderPrev=now;lin08HeaderEdge=0;return;}
  if(!lin08HeaderPhase)return;
  if(lin08HeaderPhase==1 || lin08HeaderPhase==3){
    const uint32_t delta=now-lin08HeaderPrev;
    if(level==0 && delta>=25 && delta<=1350){
      lin08HeaderCharStart=now;lin08HeaderEdge=0;
      lin08HeaderPhase=(lin08HeaderPhase==1)?2:4;
    } else lin08HeaderPhase=0;
    return;
  }
  const uint8_t n=lin08HeaderEdge;
  uint16_t offset=0;uint8_t expected=0;
  if(lin08HeaderPhase==2){
    if(n>=9){lin08HeaderPhase=0;return;}
    offset=(uint16_t)(((uint32_t)(n+1)*1000000UL+9600UL)/19200UL);
    expected=((n+1)&1)?1:0;
  } else {
    // PID 0x08: 0(start), 0001 0000 (LSB first), 1(stop)
    // Edges after start: rising at 208us, falling 260us, rising 469us.
    static DRAM_ATTR const volatile uint16_t times[3]={208,260,469};
    static DRAM_ATTR const volatile uint8_t levels[3]={1,0,1};
    if(n>=3){lin08HeaderPhase=0;return;}
    offset=times[n];expected=levels[n];
  }
  const int32_t error=(int32_t)(now-lin08HeaderCharStart)-(int32_t)offset;
  if(level!=expected || error<-(int32_t)LIN08_FAST_TOL_US || error>(int32_t)LIN08_FAST_TOL_US){
    lin08HeaderPhase=0;return;
  }
  lin08HeaderEdge=n+1;
  if(lin08HeaderPhase==2 && lin08HeaderEdge==9){
    lin08HeaderPhase=3;lin08HeaderPrev=now;
  } else if(lin08HeaderPhase==4 && lin08HeaderEdge==3){
    lin08HeaderPhase=0;
    ++lin08HeadCount;
    linPanelUartHeader(now);
    // Begin physical listening to all frames, regardless of bridge or movement.
    if(lin08Capturing)++lin08CaptureOverwritten; // IRAM: one DRAM counter only
    lin08Capturing=false;
    lin08NEdges=0;
    lin08CaptureStart=now;
    lin08PhysicalResponseStart=0;
    lin08Capturing=true;
    // Virtual request is already assembled in the main loop. Never process
    // a future request that appears while the physical reply is starting.
    if(lin08CommandActive && !lin2OverrideBusy && lin3TimerStage==0 &&
       lin2Active && lin3HwReady && linPanelUartReady &&
       !linTraceActive &&
       __atomic_load_n(&linTraceHead,__ATOMIC_RELAXED)==
       __atomic_load_n(&linTraceTail,__ATOMIC_RELAXED) &&
       lin08StableCounter>=3 && lin08LastReplyUs &&
       (uint32_t)(now-lin08LastReplyUs)<125000U &&
       __atomic_load_n(&lin08PacketReady,__ATOMIC_ACQUIRE) && lin08TxCounter &&
       (int32_t)(now-lin08CommandExpiresUs)<0 &&
       lin08PhysicalLast.data[2]==0) {
      lin08MaskSlot=true;
      lin08GateStartUs=now;
      lin08PacketReady=false; // freeze the prepared nine bytes until this slot ends
      lin08SlotTxQueued=false;
      lin08TxOutcome=false;
      lin3SuppressForward=true;   // only suppress PANEL->CAR; header already forwarded
      lin2OverrideBusy=true;
      ++lin08Attempts;
    } else if(lin08CommandActive){ ++lin08Skipped; }
    linPanelUartArmSnapshot();
  }
}

static void IRAM_ATTR lin08OnPanelEdge(uint32_t now,int level){
  if(!lin08Capturing)return;
  uint32_t age=now-lin08CaptureStart;
  if(age>LIN08_RX_CAPTURE_US)return;
  if(lin08NEdges<LIN08_MAX_RX_EDGES){
    uint8_t i=lin08NEdges;
    lin08Edges[i].at=now;
    lin08Edges[i].level=(uint8_t)level;
    lin08NEdges=i+1;
  } else ++lin08Overruns;
  // First physical slave dominant after the PID stop is the response start.
  // It is an accurate trigger even though the physical response is masked on CAR.
  if(!lin08PhysicalResponseStart && level==0){
    lin08PhysicalResponseStart=now;
    if(!lin08MaskSlot)return;
    uint32_t elapsed=(uint32_t)esp_timer_get_time()-now;
    if(!lin3Timer || !lin3HwReady || lin3TimerStage!=0 ||
       elapsed>=LIN08_REPLY_PROP_DELAY_US-3){
      lin08LastError=1;lin08MaskSlot=false; // keep gating until original reply finished
      lin3LastAbortCode=1024;++lin3Aborted;++lin08Abort;
      return;
    }
    uint64_t count=0;
    if(gptimer_get_raw_count(lin3Timer,&count)!=ESP_OK){
      lin08LastError=2;lin3LastAbortCode=1025;++lin3Aborted;lin08MaskSlot=false;++lin08Abort;return;
    }
    // A 17us target can expire while gptimer_get_raw_count()/set_alarm run.
    // Never set a past alarm: mask only this physical reply, then recover
    // normally after its full 9-byte duration (no partial LIN response).
    const uint32_t elapsedAtRead=(uint32_t)esp_timer_get_time()-now;
    const uint32_t elapsedBeforeArm=(uint32_t)esp_timer_get_time()-now;
    if(elapsedBeforeArm>=LIN08_REPLY_PROP_DELAY_US-5U ||
       elapsedAtRead>=LIN08_REPLY_PROP_DELAY_US){
      lin08LastError=1028;lin3LastAbortCode=1028;++lin3Aborted;
      lin08MaskSlot=false;++lin08Abort;return;
    }
    gptimer_alarm_config_t a={};
    // Count was read BEFORE elapsedAtRead: use that corresponding age, not
    // elapsedBeforeArm, to avoid shifting the target earlier.
    a.alarm_count=count+(LIN08_REPLY_PROP_DELAY_US-elapsedAtRead);
    a.flags.auto_reload_on_alarm=false;
    // Order matters: callbacks can run BEFORE set_alarm_action returns!
    // All callback-observed state must be valid before the alarm is armed.
    lin08ActualStartUs=now+LIN08_REPLY_PROP_DELAY_US;
    lin3TimerStage=3;
    if(gptimer_set_alarm_action(lin3Timer,&a)!=ESP_OK){
      lin3TimerStage=0;
      lin08LastError=3;lin3LastAbortCode=1026;++lin3Aborted;lin08MaskSlot=false;++lin08Abort;return;
    }
  }
}

static bool IRAM_ATTR lin08Alarm(gptimer_handle_t timer,const gptimer_alarm_event_data_t *ev){
  const uint32_t now=(uint32_t)esp_timer_get_time();
  uart_dev_t *hw=UART_LL_GET_HW(LIN3_TX_UART);
  if(lin3TimerStage==3){
    int32_t lag=(int32_t)(now-lin08ActualStartUs);
    if(lag<0)lag=0;
    lin08LastStartLag=(uint32_t)lag;
    const bool gate=lin2Active && lin3SuppressForward && lin2OverrideBusy;
    const bool carIdle=linIramRead(LIN1_PIN_RX_CAR)==1;
    const bool uartIdle=uart_ll_is_tx_idle(hw);
    const bool fifo=uart_ll_get_txfifo_len(hw)>=9;
    uint32_t err=0;
    if(!gate)err|=4;
    if(!carIdle)err|=8;
    // No speed gate: virtual selection is a Driving Experience preference,
    // with physical PANEL priority and full-slot timing guards intact.
    if(lag>25)err|=32;
    if(!uartIdle || !fifo)err|=64;
    lin08LastError=err;
    lin08SlotTxQueued=false;
    if(!err){
      // Full nine-byte PANEL response with two checksums, sent via HW UART1.
      // Arm echo filtering BEFORE the UART FIFO can launch its first START bit.
      // Otherwise the first dominant echo may leak from CAR back to PANEL.
      lin08SlotTxQueued=true;
      lin08TxStartedUs=now;
      linIramWrite(LIN1_PIN_TX_CAR,1);
      esp_rom_gpio_connect_out_signal(LIN1_PIN_TX_CAR,U1TXD_OUT_IDX,false,false);
      uart_ll_write_txfifo(hw,lin08TxBytes,9);
      ++lin3HwQueued;
    } else {++lin08Abort;++lin3Aborted;if(err&32)++lin08Late;}
    // Suppression remains active until the physical reply finishes even if
    // UART start was rejected, to avoid forwarding a partial original frame.
    lin3TimerStage=4;
    lin08FinishLimitUs=now+7100;
    gptimer_alarm_config_t a={};
    a.alarm_count=ev->alarm_value+LIN08_REPLY_TOTAL_US+250;
    a.flags.auto_reload_on_alarm=false;
    if(gptimer_set_alarm_action(timer,&a)!=ESP_OK){
      lin08LastError=128;lin3TimerStage=0;lin08MaskSlot=false;
      lin3BridgeRecoveryPending=true;lin2Active=false;
      lin3SuppressForward=true;lin2OverrideBusy=true;
      ++lin3BridgeFaults; ++lin08Abort;
    }
    return false;
  }
  if(lin3TimerStage==4){
    bool idle=uart_ll_is_tx_idle(hw) &&
      linIramRead(LIN1_PIN_RX_CAR)==1 &&
      linIramRead(LIN2_PIN_RX_PANEL)==1;
    if(!idle && (int32_t)(now-lin08FinishLimitUs)<0){
      gptimer_alarm_config_t a={};a.alarm_count=ev->alarm_value+100;
      a.flags.auto_reload_on_alarm=false;
      if(gptimer_set_alarm_action(timer,&a)==ESP_OK)return false;
    }
    esp_rom_gpio_connect_out_signal(LIN1_PIN_TX_CAR,SIG_GPIO_OUT_IDX,false,false);
    linIramWrite(LIN1_PIN_TX_CAR,1);
    // Never force TX_PANEL HIGH on normal virtual-slot completion: it is
    // managed by CAR edge forwarding and may be mid-master-frame.
    if(idle && lin08SlotTxQueued){
      ++lin08Injected;++lin3TxCompleted;++lin3Sent;
      lin08TxOutcome=true;
      lin08SentAtUs=now; // convert to millis in task, not ISR
    } else {
      ++lin08Abort; ++lin3Aborted;
      lin08LastError=idle?256:512;
      if(!idle){lin2Active=false;lin3BridgeRecoveryPending=true;++lin3BridgeFaults;}
    }
    lin08SlotTxQueued=false;
    lin08MaskSlot=false;
    if(idle){lin3SuppressForward=false;lin2OverrideBusy=false;}
    // CAR->PANEL forwarding continued throughout the slot. Do not reset
    // lin2Owner: a new CAR master bit may already be in progress.
    lin3TimerStage=0;
    return false;
  }
  return false;
}

// Decode physical 9-byte response from timestamped GPIO edges, not the CAR
// UART: the physical reply still exists on the isolated PANEL bus while masked.
static bool lin08DecodeEdges(const Lin08Edge *edges,uint8_t n,BmwLin08Frame &out){
  if(n<12){++lin08Diag.badEdges;return false;}
  uint8_t byte[9]={};
  uint32_t prevStart=0;
  uint8_t searchFrom=0;
  for(uint8_t k=0;k<9;k++){
    bool found=false;
    for(uint8_t j=searchFrom;j<n;j++){
      if(edges[j].level!=0)continue;
      const uint32_t start=edges[j].at;
      if(k && (uint32_t)(start-prevStart)<495U)continue;
      // UART 8N1: sample in the middle of start, eight data, stop bits.
      uint8_t value=0;
      bool frameOk=true;
      for(uint8_t b=0;b<10;b++){
        const uint32_t sample=start+((uint32_t)(2*b+1)*1000000UL+19200UL)/(2*19200UL);
        // Binary search over monotonic edge timestamps: O(log N) per bit.
        uint8_t lo=0,hi=n;
        while(lo<hi){
          const uint8_t mid=(uint8_t)(lo+(hi-lo)/2);
          if((int32_t)(edges[mid].at-sample)<=0)lo=mid+1;
          else hi=mid;
        }
        const uint8_t level=lo?edges[lo-1].level:1;
        if((b==0 && level!=0) || (b==9 && level!=1)) {frameOk=false;break;}
        if(b>=1 && b<=8 && level)value|=(1U<<(b-1));
      }
      if(!frameOk)continue;
      byte[k]=value;
      prevStart=start;
      searchFrom=j+1;
      found=true;
      break;
    }
    if(!found){++lin08Diag.badDecode;return false;}
  }
  memcpy(out.data,byte,8);out.lin_checksum=byte[8];
  return lin08Diag.validate(out);
}

static const char* lin08ArmRaw(uint8_t mode,const BmwLinModeFeedback& expected){
  if(lin08CommandActive)return "LIN08_BUSY";
  if(lin2OverrideBusy || lin3SuppressForward || lin3TimerStage!=0)return "LIN08_GATE_BUSY";
  if(!lin2Active || !lin3HwReady || !lin3Ready || !linPanelUartReady)return "LIN08_BRIDGE_OR_UART_NOT_READY";
  if(linTraceActive || linTraceBuffered())return "TRACE_ACTIVE";
  if(lin08StableCounter<3 || !lin08LastValidMs ||
     (uint32_t)(millis()-lin08LastValidMs)>170)return "NO_STABLE_PID08";
  if(lin08PhysicalLast.data[2]!=0)return "PANEL_BUTTON_ACTIVE";
  lin08CommandA=(mode==0x23?BMW_LIN08_SPORT_A:
                 mode==0x43?BMW_LIN08_COMFORT_A:BMW_LIN08_ECO_A);
  lin08CommandB=(mode==0x23?BMW_LIN08_SPORT_B:
                 mode==0x43?BMW_LIN08_COMFORT_B:BMW_LIN08_ECO_B);
  lin08CommandPhase=1;lin08CommandRepeats=0;
  // Prepare the first response before ISR can observe an active command.
  BmwLin08Frame next=lin08PhysicalLast;
  next.data[1]=bmwLin08NextLifeCounter(next.data[1]);
  if(!next.data[1])return "INVALID_D1";
  next=bmwLin08WithD2(next,lin08CommandA);
  lin08PacketReady=false;
  for(int i=0;i<8;i++)lin08TxBytes[i]=next.data[i];
  lin08TxBytes[8]=next.lin_checksum;
  lin08TxCounter=next.data[1];lin08TxD5=next.data[5];
  lin08PacketPreparedSerial=lin08RxSerial;lin08PacketPreparedPhase=lin08CommandPhase;
  ++lin08Prepared;
  __atomic_store_n(&lin08PacketReady,true,__ATOMIC_RELEASE);
  // Recheck the master as late as possible before enabling substitution.
  // If the target appeared while preparing the packet, do not send a pulse.
  const BmwLinModeFeedback current=lin3FeedbackSnapshot();
  if(!current.fresh(millis()) || current.mode!=expected.mode || current.changes!=expected.changes){
    lin08PacketReady=false;lin08CommandPhase=0;
    return current.fresh(millis()) && current.mode==mode?"BMW_ALREADY_SELECTED":"PID49_CHANGED";
  }
  lin08RequestedMode=mode;
  lin08LastConfirmedMs=0;lin08LastSentMs=0;
  lin08CommandExpiresMs=millis()+2200;
  lin08CommandExpiresUs=(uint32_t)esp_timer_get_time()+2200000U;
  lin08LastError=0;
  lin08DiagStartMs=millis();lin08DiagTx0=lin08Injected;lin08DiagAttempt0=lin08Attempts;
  lin08CommandActive=true;
  return nullptr;
}
// Every origin (AUTO, MQTT, HTTP) uses this single verified request gate.
static BmwLinModeVerify lin08Verify;
static BmwLinNeutralRun lin08NeutralRun;
static uint32_t lin08VerifyTx0=0,lin08VerifyPhysical0=0;
static const char* lin08Request(uint8_t mode,const BmwLinModeFeedback* expected){
  if(autoLinVirtualBlocked())return "PHYSICAL_OR_BRIDGE_ONLY";
  if(lin08Verify.pending())return "WAIT_BMW_FEEDBACK";
  const uint32_t now=millis();
  const BmwLinModeFeedback f=lin3FeedbackSnapshot();
  if(!f.fresh(now))return "NO_FRESH_PID49";
  if(f.mode==mode)return "BMW_ALREADY_SELECTED";
  if(expected && (f.mode!=expected->mode || f.changes!=expected->changes))return "PID49_CHANGED";
  const char* blocked=lin08Verify.retryBlock(now,f,lin08RxSerial,lin08NeutralRun.count);
  if(blocked)return blocked;
  const uint32_t tx0=lin08Injected;
  const char* error=lin08ArmRaw(mode,f);
  if(error)return error;
  lin08VerifyTx0=tx0;lin08VerifyPhysical0=lin08PhysicalPressSerial;
  lin08Verify.begin(mode,f);
  return nullptr;
}
static void lin08Cancel(uint8_t reason){
  const bool wasActive=lin08CommandActive;
  lin08CommandActive=false;lin08PacketReady=false;
  if(wasActive){
    ++lin08DiagEndSerial;
    bmwLinTiming.cancel(lin08DiagEndSerial,reason,(uint32_t)esp_timer_get_time(),bmwLinTimingContext());
    lin08DiagEnd[0]=lin08DiagEndSerial;
    lin08DiagEnd[1]=reason;
    lin08DiagEnd[2]=millis();
    lin08DiagEnd[3]=millis()-lin08DiagStartMs;
    lin08DiagEnd[4]=lin08RequestedMode;
    lin08DiagEnd[5]=lin08CommandPhase;
    lin08DiagEnd[6]=lin08CommandRepeats;
    lin08DiagEnd[7]=lin08Injected-lin08DiagTx0;
    lin08DiagEnd[8]=lin08Attempts-lin08DiagAttempt0;
    lin08DiagEnd[9]=lin08PhysicalLast.data[1];
    lin08DiagEnd[10]=lin08TxCounter;
    lin08DiagEnd[11]=lin08PhysicalLast.data[2];
    lin08DiagEnd[12]=lin08LastError;
  }
  lin08CommandPhase=0;
  lin08CommandRepeats=0;
  // A currently active full UART response must finish before bridge resumes.
}

static void lin08Tick(){
  bmwLinTiming.tick((uint32_t)esp_timer_get_time(),bmwLinTimingContext(),lin08CaptureOverwritten);
  // Single 32-bit snapshots; timestamp written by the ISR on completion.
  // If another completion races, the next tick will refresh it again.
  const uint32_t sent=lin08Injected;
  if(sent!=lin08SentSeen){
    const uint32_t at=lin08SentAtUs;
    lin08LastSentMs=millis()-((uint32_t)esp_timer_get_time()-at)/1000U;
    lin08SentSeen=sent;
  }
  // Hard deadline for the CAR<->PANEL isolation. The BMW's 9-byte 19.2kbit/s
  // response takes ~4.69ms. After 15ms an unfinished gate is stuck, even
  // if its GPTimer callback was lost while stage 3 or 4 was pending.
  // The recovery NEVER sends any virtual button bytes.
  const uint32_t watchdogNowUs=(uint32_t)esp_timer_get_time();
  if(lin2OverrideBusy && lin3SuppressForward && lin08GateStartUs &&
     (uint32_t)(watchdogNowUs-lin08GateStartUs)>LIN08_MAX_GATE_US){
    lin08WatchdogStage=lin3TimerStage;
    lin08WatchdogGateAgeUs=(uint32_t)(watchdogNowUs-lin08GateStartUs);
    // Stop forwarding BEFORE reconnecting GPIO19 from UART1 to the GPIO.
    lin2Active=false;
    lin3TimerStage=0;  // A late GPTimer callback becomes a no-op.
    esp_rom_gpio_connect_out_signal(LIN1_PIN_TX_CAR,SIG_GPIO_OUT_IDX,false,false);
    gpio_set_level((gpio_num_t)LIN1_PIN_TX_CAR,1);
    gpio_set_level((gpio_num_t)LIN1_PIN_TX_PANEL,1);
    lin2Owner=0;
    lin08SlotTxQueued=false;
    lin08TxOutcome=false;
    lin08MaskSlot=false;
    lin08PacketReady=false;
    lin08Cancel(2);
    lin2OverrideArmed=false;
    lin2OverrideBusy=false;
    lin3SuppressForward=false;
    lin3BridgeRecoveryPending=false;
    lin08LastError=2048; // watchdog: timer never completed the PID 0x08 slot
    lin3LastAbortCode=2048;
    ++lin08WatchdogTrips;
    ++lin08Abort;
    ++lin3Aborted;
    ++lin3BridgeFaults;
    ++lin3BridgeRecoveryCount;
    // lin2BridgeTick() will bring up the original physical bridge at the
    // next idle interval. No forced injection is retried after this fault.
  }
  // Wait briefly for the hardware snapshot instead of declaring EPOCH
  // if the loop runs just before the timer callback. Bound the wait; the
  // original 15ms gate watchdog above is independent of this condition.
  const uint32_t captureHeader=lin08CaptureStart;
  const uint32_t captureEpoch=linPanelUartHeaderEpoch;
  const uint32_t captureAge=(uint32_t)esp_timer_get_time()-captureHeader;
  if(lin08Capturing && captureAge>LIN08_RX_CAPTURE_US &&
     (!linPanelUartPending(captureEpoch,captureHeader) || captureAge>12000U)){
    Lin08Edge copy[LIN08_MAX_RX_EDGES];
    lin08Capturing=false;
    // If a new PID08 ISR won the tiny race before claiming this capture,
    // restore its capture flag and leave the old frame unused.
    if(lin08CaptureStart!=captureHeader || linPanelUartHeaderEpoch!=captureEpoch){
      lin08Capturing=true;return;
    }
    const uint32_t diagHeader=captureHeader;
    const uint32_t uartEpoch=captureEpoch;
    const uint32_t diagResponse=lin08PhysicalResponseStart;
    uint8_t n=lin08NEdges;
    if(n>LIN08_MAX_RX_EDGES)n=LIN08_MAX_RX_EDGES;
    for(uint8_t i=0;i<n;i++){copy[i].at=lin08Edges[i].at;copy[i].level=lin08Edges[i].level;}
    // Observe the completed copy; do not extend the capture window.
    const uint32_t diagAge=(uint32_t)esp_timer_get_time()-diagHeader;
    if(diagAge>lin08Diag.processMaxUs)lin08Diag.processMaxUs=diagAge;
    bmwLinTiming.capture(diagAge,LIN08_RX_CAPTURE_US,diagHeader,(uint32_t)esp_timer_get_time());
    if(diagResponse){
      const uint32_t delay=diagResponse-diagHeader;
      if(delay<=LIN08_RX_CAPTURE_US){
        ++lin08Diag.responseDelaySamples;
        if(delay>lin08Diag.responseDelayMaxUs)lin08Diag.responseDelayMaxUs=delay;
      }
    }
    const bool rawSlot=diagHeader!=0 && lin08GateStartUs==diagHeader;
    const bool rawActive=lin08CommandActive,rawOutcome=rawSlot && lin08TxOutcome;
    const uint8_t rawCommand=lin08RequestedMode,rawPhase=lin08CommandPhase,rawCounter=lin08TxCounter;
    const uint32_t rawAttempts=lin08Attempts,rawInjected=lin08Injected;
    const uint32_t rawOverwritten=lin08CaptureOverwritten,rawOverruns=lin08Overruns;
    const uint32_t rawEdges=lin08Diag.badEdges,rawDecode=lin08Diag.badDecode;
    const uint32_t rawCrc=lin08Diag.badCrc8,rawChecksum=lin08Diag.badChecksum;
    BmwLin08Frame physical={};
    // 2.9.26: only a complete UART0 snapshot from this exact PID08 header
    // can update state, even if unrelated BREAKs already reset the FIFO.
    BmwPanelUartSample uartSample=linPanelUartRead(uartEpoch,diagHeader,physical);
    if(lin08CaptureStart!=diagHeader || uartEpoch!=linPanelUartHeaderEpoch)
      uartSample.result=BmwPanelRxResult::EPOCH;
    __atomic_add_fetch(&linPanelUartResults[(unsigned)uartSample.result],1U,__ATOMIC_RELAXED);
    if(uartSample.flags&UART_FRM_ERR_INT_RAW_M)__atomic_add_fetch(&linPanelUartFlagCounts[0],1U,__ATOMIC_RELAXED);
    if(uartSample.flags&UART_PARITY_ERR_INT_RAW_M)__atomic_add_fetch(&linPanelUartFlagCounts[1],1U,__ATOMIC_RELAXED);
    if(uartSample.flags&UART_RXFIFO_OVF_INT_RAW_M)__atomic_add_fetch(&linPanelUartFlagCounts[2],1U,__ATOMIC_RELAXED);
    if(uartSample.flags&UART_BRK_DET_INT_RAW_M)__atomic_add_fetch(&linPanelUartFlagCounts[3],1U,__ATOMIC_RELAXED);
    const bool envelopeOk=uartSample.result==BmwPanelRxResult::OK;
    if(!envelopeOk)++lin08Diag.badDecode;
    const bool rawValid=envelopeOk && lin08Diag.validate(physical);
    if(rawValid){
      ++lin08Good;
      bmwLinTiming.decoded(true);
      ++lin08RxSerial;
      const bool baseline=lin08LastValidMs!=0;
      const bool interval=(uint32_t)(millis()-lin08LastValidMs)<=160;
      const bool counter=physical.data[1]==bmwLin08NextLifeCounter(lin08PhysicalLast.data[1]);
      lin08Diag.sequence(baseline,interval,counter);
      if(baseline && interval && counter) {
        if(lin08StableCounter<15)++lin08StableCounter;
      } else {lin08StableCounter=1;++lin08CounterMisses;}
      lin08NeutralRun.observe(physical.data[2]==0,baseline && interval && counter);
      lin08PhysicalLast=physical;
      if(physical.data[2]!=0)++lin08PhysicalPressSerial;
      lin08LastValidMs=millis();
      lin08LastReplyUs=diagHeader;
      // A physical press wins on following slots, never overwrite real input.
      if(lin08CommandActive && physical.data[2]!=0){
        ++lin08PhysicalPriority;lin08Cancel(3);
      }
      if(lin08TxOutcome){
        if(physical.data[1]!=lin08TxCounter){++lin08CounterMismatch;lin08Cancel(4);}
        if(physical.data[5]!=lin08TxD5)++lin08D5Mismatch;
        if(lin08CommandActive){
          if(lin08CommandPhase==1){
            if(++lin08CommandRepeats>=2){lin08CommandPhase=2;lin08CommandRepeats=0;}
          } else if(lin08CommandPhase==2){
            // Release physically on the NEXT slot (PANEL D2 generally returns to zero).
            lin08Cancel(1);
          }
        }
        lin08TxOutcome=false;
      }
    } else {++lin08Bad;bmwLinTiming.decoded(false);lin08StableCounter=0;lin08NeutralRun.clear();if(lin08CommandActive)lin08Cancel(5);}
    bmwLinTiming.endDecode();
    // Observe only the already-copied data, after the existing decode and
    // cancellation logic. Drop diagnostics if the header changed or the ring
    // is full. No calls to the legacy active LIN trace, no Flash, no wait.
    const uint8_t rawCat=(rawSlot?2U:0U)+(rawValid?0U:1U);
    const uint32_t rawMs=millis();
    if(lin08CaptureStart==diagHeader && lin08CaptureOverwritten==rawOverwritten &&
       lin08RawQueue.wanted(rawCat,rawMs)){
      auto& r=lin08RawQueue.reserve();
      r.header=diagHeader;r.response=diagResponse?diagResponse-diagHeader:0;
      r.age=diagAge;r.ms=rawMs;r.context=bmwLinTimingContext();
      r.overwritten=rawOverwritten;r.overruns=rawOverruns;r.attempts=rawAttempts;r.injected=rawInjected;
      r.category=rawCat;r.command=rawActive?rawCommand:0;r.phase=rawActive?rawPhase:0;
      r.txCounter=rawSlot?rawCounter:0;r.commandActive=rawActive;r.slot=rawSlot;r.txOutcome=rawOutcome;
      r.error=(lin08Diag.badEdges!=rawEdges?1:0)|(lin08Diag.badDecode!=rawDecode?2:0)|
              (lin08Diag.badCrc8!=rawCrc?4:0)|(lin08Diag.badChecksum!=rawChecksum?8:0);
      r.bytesValid=envelopeOk;
      r.uartResult=(uint8_t)uartSample.result;r.uartCount=uartSample.count;
      r.uartFlags=uartSample.flags;r.uartSnapshotSource=uartSample.source;r.uartSnapshotAge=uartSample.age;
      memcpy(r.uartBytes,uartSample.bytes,12);
      memcpy(r.bytes,physical.data,8);r.bytes[8]=physical.lin_checksum;r.n=n;
      bool coherent=true;
      for(uint8_t i=0;i<n;++i){
        const uint32_t delta=copy[i].at-diagHeader;
        if(delta>LIN08_RX_CAPTURE_US || copy[i].level>1 ||
           (i && delta<(uint32_t)(r.edges[i-1]>>1))){coherent=false;break;}
        r.edges[i]=(uint16_t)((delta<<1)|copy[i].level);
      }
      if(coherent)lin08RawQueue.commit(rawCat,rawMs);
      else ++lin08RawQueue.dropped[rawCat];
    }
  }
  if(lin08CommandActive){
    if((int32_t)(millis()-lin08CommandExpiresMs)>=0 ||
       linTraceActive || !lin2Active){lin08Cancel((int32_t)(millis()-lin08CommandExpiresMs)>=0?6:linTraceActive?7:8);}
  }
  if(lin08CommandActive && !lin08Capturing && !lin2OverrideBusy &&
     lin08StableCounter>=3 && lin08LastValidMs &&
     (uint32_t)(millis()-lin08LastValidMs)<125U &&
     (lin08PacketPreparedSerial!=lin08RxSerial ||
      lin08PacketPreparedPhase!=lin08CommandPhase)){
    BmwLin08Frame f=lin08PhysicalLast;
    const uint8_t next=bmwLin08NextLifeCounter(f.data[1]);
    if(!next){lin08Cancel(9);return;}
    f.data[1]=next;
    f=bmwLin08WithD2(f,lin08CommandPhase==1?lin08CommandA:lin08CommandB);
    // No mutate while hardware can consume the previous reply.
    lin08PacketReady=false;
    for(int i=0;i<8;i++)lin08TxBytes[i]=f.data[i];
    lin08TxBytes[8]=f.lin_checksum;
    lin08TxCounter=f.data[1];lin08TxD5=f.data[5];
    lin08PacketPreparedSerial=lin08RxSerial;
    lin08PacketPreparedPhase=lin08CommandPhase;
    __atomic_store_n(&lin08PacketReady,true,__ATOMIC_RELEASE);
    ++lin08Prepared;
  }
  // A timer scheduling failure masks the physical response for that slot.
  // Restore only after the complete physical reply duration and idle lines.
  if(lin3SuppressForward && lin2OverrideBusy && lin3TimerStage==0 &&
     lin08CaptureStart &&
     (uint32_t)((uint32_t)esp_timer_get_time()-lin08CaptureStart)>6500U &&
     gpio_get_level((gpio_num_t)LIN1_PIN_RX_CAR)==1 &&
     gpio_get_level((gpio_num_t)LIN2_PIN_RX_PANEL)==1 &&
     uart_ll_is_tx_idle(UART_LL_GET_HW(LIN3_TX_UART))){
    gpio_set_level((gpio_num_t)LIN1_PIN_TX_CAR,1);
    lin3SuppressForward=false;lin2OverrideBusy=false;lin08MaskSlot=false;lin2Owner=0;
    ++lin08BusRecovered;
    if(!lin08PhysicalResponseStart){++lin08NoPhysicalEdge;++lin3Aborted;lin3LastAbortCode=1027;}
    if(lin08CommandActive)lin08Cancel(24);
  }
  // Feedback verification is outside the timing-critical ISR and raw bridge.
  const BmwLinModeFeedback f=lin3FeedbackSnapshot();
  const uint32_t now=millis();
  if(lin08Verify.result==BmwLinModeVerify::TX && !lin08CommandActive &&
     !lin2OverrideBusy && !lin3SuppressForward && lin3TimerStage==0)
    lin08Verify.completed(now,f,lin08Injected-lin08VerifyTx0);
  lin08Verify.poll(now,f,lin08RxSerial);
  if(lin08Verify.result==BmwLinModeVerify::CONFIRMED && !lin08LastConfirmedMs)
    lin08LastConfirmedMs=f.lastMs;
}

static String lin08Json(){
  String j="{\"pid\":\"08\",\"rx_backend\":\"UART0\",\"uart0_ready\":"+(linPanelUartReady?String("true"):String("false"))+
   ",\"headers\":"+String(lin08HeadCount)+
   ",\"valid\":"+String(lin08Good)+",\"bad\":"+String(lin08Bad)+
   ",\"counterStable\":"+String(lin08StableCounter)+
   ",\"lastCounter\":"+String(lin08PhysicalLast.data[1])+
   ",\"lastD2\":"+String(lin08PhysicalLast.data[2])+
   ",\"lastD5\":"+String(lin08PhysicalLast.data[5])+
   ",\"prepared\":"+String(lin08Prepared)+
   ",\"attempts\":"+String(lin08Attempts)+
   ",\"injected\":"+String(lin08Injected)+
   ",\"aborted\":"+String(lin08Abort)+
   ",\"error\":"+String(lin08LastError)+
   ",\"lagUs\":"+String(lin08LastStartLag)+
   ",\"counterMismatch\":"+String(lin08CounterMismatch)+
   ",\"d5Mismatch\":"+String(lin08D5Mismatch)+
   ",\"physicalPriority\":"+String(lin08PhysicalPriority)+
   ",\"phase\":"+String(lin08CommandPhase)+
   ",\"carForwardDuringGate\":"+String(lin2CarDuringGate)+
   ",\"ownEchoIgnored\":"+String(lin2OwnEchoIgnored)+
   ",\"panelReplyMasked\":"+String(lin2PanelReplyMasked)+
   ",\"active\":"+(lin08CommandActive?String("true"):String("false"))+
   ",\"confirmed\":"+(lin08LastConfirmedMs?String("true"):String("false"))+
   ",\"verification\":\""+String(BmwLinModeVerify::name(lin08Verify.result))+"\""+
   ",\"verifyTarget\":"+String(lin08Verify.target)+
   ",\"verifyBefore\":"+String(lin08Verify.before)+
   ",\"verifyFrames\":"+String(lin08Verify.frames)+"}";
  return j;
}
