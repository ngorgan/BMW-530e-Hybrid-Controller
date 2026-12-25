#pragma once
// BMW 530e LIN3 TIMER+UART support, legacy 0x49 TX disabled by active command routes.
// Retains LIN2 GPIO edge forwarding for normal physical buttons.
// On CAR BREAK/SYNC/PID 0x49, a hardware GPTimer schedules UART1 TX;
// no FreeRTOS task determines the first start bit or subsequent bit timing.
// This is not validation of BMW acceptance or safe road use.
#include <Arduino.h>
#include <driver/uart.h>
#include <driver/gpio.h>
#include <driver/gptimer.h>
#include <esp_timer.h>
#include <esp_rom_gpio.h>
#include <soc/gpio_sig_map.h>
#include <hal/uart_ll.h>
#include "BMW_LinSlotCore.h"
#include "BMW_LinModeFeedback.h"

// Reuse UART1, already configured 19200 8N1 for LIN_CAR RX.
// UART1 is full-duplex: its TX hardware works independently of its RX FIFO.
static constexpr uart_port_t LIN3_TX_UART = LIN1_UART;
static constexpr uint32_t LIN3_START_AFTER_STOP_RISE_US = 100; // PID stop bit ~52 us; ~48 us reply space
static constexpr uint32_t LIN3_START_MAX_LATE_US = 30;
static constexpr uint32_t LIN3_REPLY_DURATION_US = 1563; // 3 x (start+8+stop)/19200
static constexpr uint32_t LIN3_RELEASE_AFTER_TX_US = 240; // must also see UART FSM idle
// First in-car experiment: 5-second latched state, auto-release and physical
// button priority. Intentionally NOT the permanent EV/ICE controller yet.
static constexpr uint32_t LIN3_HOLD_US = 5000000UL;
static constexpr uint8_t LIN3_MAX_FRAMES = 60;
static constexpr uint32_t LIN3_PANEL_CAPTURE_US = 2600U;
static constexpr uint8_t LIN3_PANEL_MAX_EDGES = 72;

static volatile uint8_t lin3ModeByte = 0; // 0: no request; 0x23 sport, 0x43 comfort, 0x63 eco
static volatile uint32_t lin3ExpiresMs = 0;
static volatile uint32_t lin3HoldEndUs = 0;
static volatile uint8_t lin3Budget = 0;
static volatile bool lin3CanStationary = false;
static volatile uint32_t lin3Pid49Seen = 0;
static volatile uint32_t lin3Sent = 0;
static volatile uint32_t lin3Aborted = 0;
static volatile uint32_t lin3Late = 0;
static volatile uint32_t lin3HwQueued = 0;
static volatile uint32_t lin3HwTimeouts = 0;
static volatile uint32_t lin3MuxFailures = 0;
static volatile uint32_t lin3MaxJitterUs = 0;
static volatile uint32_t lin3LastStartLagUs = 0;
static volatile uint32_t lin3ArmFailures = 0;
static volatile uint32_t lin3ArmRejectReason=0; // bitfield, see README
static volatile uint32_t lin3ArmRejectCount=0;
static volatile uint32_t lin3TxCompleted = 0;
static volatile bool lin3ThisFrameQueued = false;
static volatile uint32_t lin3BridgeFaults = 0;
static volatile bool lin3BridgeRecoveryPending = false;
static volatile uint32_t lin3BridgeRecoveryCount = 0;
// Separate failure reasons, no single catch-all "muxFailures" mystery.
static volatile uint32_t lin3RejectGate=0;
static volatile uint32_t lin3RejectCarLow=0;
static volatile uint32_t lin3RejectUartBusy=0;
static volatile uint32_t lin3RejectFifo=0;
static volatile uint32_t lin3RejectNotStationary=0;
static volatile uint32_t lin3RejectLate=0;
static volatile uint32_t lin3LastGateBits=0;
// Stable last abort reason: 1/2/4/8/16/32 gate bits, 64 TX timeout, 128 timer rearm failure.
// Only updated on an actual abort; never cleared by subsequent successful checks.
static volatile uint32_t lin3LastAbortCode=0;
static volatile uint32_t lin3CarFramesOk=0;
static volatile uint8_t lin3LastCarMode=0;
static volatile uint32_t lin3LastCarMs=0;
static volatile uint32_t lin3LastCarVerifiedUs=0;
static uint8_t lin3CarResponseMode=0;
// UART worker writes, Arduino loop reads. Short task-context critical section;
// neither this state nor its lock is used by the IRAM bridge ISR.
static portMUX_TYPE lin3FeedbackMux=portMUX_INITIALIZER_UNLOCKED;
static BmwLinModeFeedback lin3Feedback;
static BmwLinModeFeedback lin3FeedbackSnapshot(){
  portENTER_CRITICAL(&lin3FeedbackMux);
  BmwLinModeFeedback copy=lin3Feedback;
  portEXIT_CRITICAL(&lin3FeedbackMux);
  return copy;
}
static void lin3FeedbackInvalidate(){
  portENTER_CRITICAL(&lin3FeedbackMux);
  lin3Feedback.invalidate();
  portEXIT_CRITICAL(&lin3FeedbackMux);
}
static volatile uint32_t lin3PanelOk=0;
static volatile uint8_t lin3PanelConsecutiveGood=0;
static volatile uint32_t lin3PanelBad=0;
static volatile uint32_t lin3PanelEdgeOverflow=0;
static volatile uint32_t lin3PhysicalPriority=0;
static volatile uint8_t lin3PanelMode=0;
static volatile uint32_t lin3LastPanelMs=0;
static volatile uint32_t lin3LastPanelVerifiedUs=0;
static volatile uint8_t lin3PhysicalBaseline=0;
static volatile bool lin3PanelCapturing=false;
static volatile uint32_t lin3PanelCaptureStartedUs=0;
static volatile uint8_t lin3PanelEdgeCount=0;
static DRAM_ATTR volatile LinSlotEdge lin3PanelEdges[LIN3_PANEL_MAX_EDGES];
static volatile uint8_t lin3TimerStage = 0; // 0 idle; 1 TX start; 2 wait TX finish; 3 LIN08 start; 4 LIN08 finish
static bool IRAM_ATTR lin08Alarm(gptimer_handle_t,const gptimer_alarm_event_data_t*);
static volatile uint32_t lin3StartTargetUs = 0;
static volatile uint32_t lin3FinishDeadlineUs = 0;
static volatile uint8_t lin3ModeLatched = 0;
static bool lin3HwReady = false;
static bool lin3Ready = false;
static uint8_t lin3Parse = 0;
static String lin3LastNote = "Asteptare test stationar";
static TaskHandle_t lin3Handle = nullptr;
static gptimer_handle_t lin3Timer = nullptr;

static bool lin3Stationary() {
  return car.speedValid && lastSpeedOk != 0 &&
      (uint32_t)(millis()-lastSpeedOk)<=FRESH_SPEED_MS && car.speed<=0.5f;
}
// Panel-edge collection is independent of the forwarding decision. The PANEL
// response stays on the isolated U4 bus; it is observed even when masked on CAR.
static bool IRAM_ATTR lin3PanelCaptureIsActive() { return lin3PanelCapturing; }
static void IRAM_ATTR lin3BeginPanelFrame(uint32_t pidStopRiseUs) {
  lin3PanelCapturing=false;
  lin3PanelEdgeCount=0;
  lin3PanelCaptureStartedUs=pidStopRiseUs;
  lin3PanelCapturing=true;
}
static void IRAM_ATTR lin3PanelRxEdge(uint32_t nowUs, int level) {
  if (!lin3PanelCapturing || (int32_t)(nowUs-lin3PanelCaptureStartedUs)<0 ||
      (uint32_t)(nowUs-lin3PanelCaptureStartedUs)>LIN3_PANEL_CAPTURE_US) return;
  uint8_t idx=lin3PanelEdgeCount;
  if(idx<LIN3_PANEL_MAX_EDGES){
    lin3PanelEdges[idx].us=nowUs;
    lin3PanelEdges[idx].level=(uint8_t)level;
    lin3PanelEdgeCount=idx+1;
  } else ++lin3PanelEdgeOverflow;
}

// Called by the CAR GPIO edge ISR upon recognition of the STOP bit of PID 0x49.
// Do NOT use FreeRTOS notifications here. If this function fails, do not mask
// the original panel response. Timer/GPIO wakeup latency is measured later.
static bool IRAM_ATTR lin3ArmFromIsr(uint32_t stopRiseUs) {
  const uint32_t now=(uint32_t)esp_timer_get_time();
  bool panelFresh=lin3LastPanelVerifiedUs &&
    (uint32_t)(now-lin3LastPanelVerifiedUs)<=400000UL;
  bool carFresh=lin3LastCarVerifiedUs &&
    (uint32_t)(now-lin3LastCarVerifiedUs)<=400000UL;
  uint32_t reject=0;
  if(!lin3HwReady || !lin3Timer || lin3TimerStage!=0) reject|=1U;
  if(!lin3CanStationary) reject|=2U;
  if(!lin3ModeByte || !lin3Budget) reject|=4U;
  if(!lin2Active || lin2OverrideBusy) reject|=8U;
  if(!panelFresh && !carFresh) reject|=16U;
  if(reject){lin3ArmRejectReason=reject;++lin3ArmRejectCount;return false;}
  if(lin3HoldEndUs && (int32_t)(now-lin3HoldEndUs)>=0) {
    lin3ArmRejectReason=32U;++lin3ArmRejectCount;
    lin2OverrideArmed=false;lin3ModeByte=0;return false;
  }
  const uint32_t elapsed=now-stopRiseUs;
  if (elapsed>=LIN3_START_AFTER_STOP_RISE_US-20U) {
    ++lin3ArmFailures;lin3ArmRejectReason=64U;++lin3ArmRejectCount;return false;
  }
  uint64_t count=0;
  if (gptimer_get_raw_count(lin3Timer,&count)!=ESP_OK) {
    ++lin3ArmFailures;lin3ArmRejectReason=128U;++lin3ArmRejectCount;return false;
  }
  gptimer_alarm_config_t alarm={};
  alarm.alarm_count=count + (LIN3_START_AFTER_STOP_RISE_US-elapsed);
  alarm.flags.auto_reload_on_alarm=false;
  if(lin3HoldEndUs==0)lin3HoldEndUs=stopRiseUs+LIN3_HOLD_US;
  lin3StartTargetUs=stopRiseUs+LIN3_START_AFTER_STOP_RISE_US;
  lin3ModeLatched=lin3ModeByte;
  lin3ArmRejectReason=0;
  lin3TimerStage=1;  // ISR-visible state precedes hardware arm.
  if (gptimer_set_alarm_action(lin3Timer,&alarm)!=ESP_OK) {
    lin3TimerStage=0;
    ++lin3ArmFailures;lin3ArmRejectReason=256U;++lin3ArmRejectCount;return false;
  }
  return true;
}

static bool IRAM_ATTR lin3Alarm(gptimer_handle_t timer,
                                  const gptimer_alarm_event_data_t *ed,
                                  void *ctx) {
  const uint32_t now=(uint32_t)esp_timer_get_time();
  uart_dev_t *hw=UART_LL_GET_HW(LIN3_TX_UART);
  if (lin3TimerStage==3 || lin3TimerStage==4) return lin08Alarm(timer,ed);
  if (lin3TimerStage==1) {
    lin3ThisFrameQueued=false;
    int32_t lag=(int32_t)(now-lin3StartTargetUs);
    if(lag<0)lag=0;
    lin3LastStartLagUs=(uint32_t)lag;
    if((uint32_t)lag>lin3MaxJitterUs)lin3MaxJitterUs=(uint32_t)lag;
    const bool gated=lin2Active && lin3SuppressForward && lin2OverrideBusy;
    const bool canOk=lin3CanStationary;
    const bool carIdle=linIramRead(LIN1_PIN_RX_CAR)==1;
    const bool timeOk=lag<=(int32_t)LIN3_START_MAX_LATE_US;
    const bool uartIdle=uart_ll_is_tx_idle(hw);
    const bool fifoOk=uart_ll_get_txfifo_len(hw)>=3;
    uint32_t flags=0;
    if(!gated){flags|=1U;++lin3RejectGate;}
    if(!canOk){flags|=2U;++lin3RejectNotStationary;}
    if(!carIdle){flags|=4U;++lin3RejectCarLow;}
    if(!timeOk){flags|=8U;++lin3RejectLate;}
    if(!uartIdle){flags|=16U;++lin3RejectUartBusy;}
    if(!fifoOk){flags|=32U;++lin3RejectFifo;}
    lin3LastGateBits=flags;
    bool ok=(flags==0);
    if(ok) {
      // UART1 RX stays on GPIO18. UART1 TX idle is HIGH. Change matrix while the original
      // PANEL->CAR forwarding is masked; feed FIFO in THIS timer interrupt.
      const uint8_t data[3]={0x30,lin3ModeLatched,linSlotChecksum(lin3ModeLatched)};
      linIramWrite(LIN1_PIN_TX_CAR,1);
      esp_rom_gpio_connect_out_signal(LIN1_PIN_TX_CAR,U1TXD_OUT_IDX,false,false);
      uart_ll_write_txfifo(hw,data,3);
      ++lin3HwQueued;
      lin3ThisFrameQueued=true;
    } else {
      if(!timeOk)++lin3Late;
      if(flags & ~8U)++lin3MuxFailures;
      lin3LastAbortCode=flags;
      ++lin3Aborted;
    }
    // Even after an aborted start, keep PANEL masked until its entire
    // original response finishes. Never restore in the middle of a byte.
    lin3TimerStage=2;
    lin3FinishDeadlineUs=now+3100U;
    gptimer_alarm_config_t next={};
    next.alarm_count=ed->alarm_value+LIN3_REPLY_DURATION_US+LIN3_RELEASE_AFTER_TX_US;
    next.flags.auto_reload_on_alarm=false;
    if(gptimer_set_alarm_action(timer,&next)!=ESP_OK) {
      ++lin3ArmFailures;
      lin3LastAbortCode=128U;
      ++lin3Aborted;
      // Remain electrically recessive, do not forward unknown partial data.
      linIramWrite(LIN1_PIN_TX_CAR,1);
      lin2Active=false;
      lin2OverrideArmed=false;
      lin3ModeByte=0;
      lin3TimerStage=0;
      lin3BridgeRecoveryPending=true;
      ++lin3BridgeFaults;
    }
    return false;
  }
  if(lin3TimerStage==2) {
    bool txDone=uart_ll_is_tx_idle(hw);
    bool idle=txDone &&
        linIramRead(LIN1_PIN_RX_CAR)==1 &&
        linIramRead(LIN2_PIN_RX_PANEL)==1;
    if(!idle && (int32_t)(now-lin3FinishDeadlineUs)<0) {
      gptimer_alarm_config_t next={};
      next.alarm_count=ed->alarm_value+100;
      next.flags.auto_reload_on_alarm=false;
      if(gptimer_set_alarm_action(timer,&next)==ESP_OK) return false;
    }
    // GPIO matrix must be restored only after a complete UART TX.
    // If it never finishes or either bus stays LOW, stop the bridge and
    // fail closed instead of forwarding a fractional response.
    esp_rom_gpio_connect_out_signal(LIN1_PIN_TX_CAR,SIG_GPIO_OUT_IDX,false,false);
    linIramWrite(LIN1_PIN_TX_CAR,1);
    linIramWrite(LIN1_PIN_TX_PANEL,1);
    if(!idle) {
      ++lin3HwTimeouts;
      ++lin3BridgeFaults;
      lin3LastAbortCode=64U;
      ++lin3Aborted;
      lin2Active=false;
      lin2OverrideArmed=false;
      lin3ModeByte=0;
      lin3BridgeRecoveryPending=true;
    } else {
      if(lin3ThisFrameQueued) {++lin3TxCompleted;++lin3Sent;}
      // Subsequent PID 0x49 frames keep the same virtual press briefly,
      // then the genuine PANEL response resumes (button released).
      if(lin3ModeByte && lin3Budget>0) --lin3Budget;
      if(lin3ThisFrameQueued && lin3ModeByte && lin3Budget && lin3CanStationary &&
          (int32_t)(lin3HoldEndUs-now)>0) {
        // Refresh the gate deadline for the NEXT PID 0x49. The previous
        // implementation expired after one second even during a held state.
        lin2OverrideDeadlineUs=now+300000UL;
        lin2OverrideArmed=true;
      } else {
        lin3ModeByte=0;
        lin2OverrideArmed=false;
      }
    }
    lin3SuppressForward=false;
    lin2OverrideBusy=false;
    lin2Owner=0;
    lin3TimerStage=0;
    return false;
  }
  return false;
}

// UART1 decoded CAR data are a robust, late observer of the physical state.
// They are deliberately NOT used for the time-critical decision to inject.
static void lin3Observe(uint8_t b) {
  switch(lin3Parse) {
    case 0: lin3Parse=(b==0x00)?1:0;break;
    case 1: lin3Parse=(b==0x55)?2:((b==0x00)?1:0);break;
    case 2:
      if(b==0x49) {++lin3Pid49Seen;lin3Parse=3;}
      else lin3Parse=(b==0x00)?1:0;
      break;
    case 3: lin3Parse=(b==0x30)?4:((b==0x00)?1:0);break;
    case 4:
      if(linSlotValidMode(b)) {lin3CarResponseMode=b;lin3Parse=5;}
      else lin3Parse=(b==0x00)?1:0;
      break;
    case 5:
      if(b==linSlotChecksum(lin3CarResponseMode)) {
        ++lin3CarFramesOk;
        // Only a truly transparent frame is a baseline for the physical panel.
        if(!lin3ModeByte && !lin2OverrideBusy && !lin3SuppressForward) {
          lin3LastCarMode=lin3CarResponseMode;
          lin3LastCarMs=millis();
          portENTER_CRITICAL(&lin3FeedbackMux);
          lin3Feedback.observe(lin3CarResponseMode,lin3LastCarMs);
          portEXIT_CRITICAL(&lin3FeedbackMux);
          lin3LastCarVerifiedUs=(uint32_t)esp_timer_get_time();
        }
      }
      lin3Parse=(b==0x00)?1:0;
      break;
    default: lin3Parse=0;break;
  }
}
static void lin3Tick() {
  // If a GPTimer/UART failure interrupted LIN3, restore GPIO19 to normal
  // physical bridge mode after UART actually becomes idle. No reboot or
  // phone button is required. LIN2's AUTO tick will re-enable the bridge.
  if (lin3BridgeRecoveryPending && lin3TimerStage == 0) {
    uart_dev_t *txHw = UART_LL_GET_HW(LIN3_TX_UART);
    if (uart_ll_is_tx_idle(txHw)) {
      esp_rom_gpio_connect_out_signal(LIN1_PIN_TX_CAR, SIG_GPIO_OUT_IDX, false, false);
      gpio_set_level((gpio_num_t)LIN1_PIN_TX_CAR, 1);
      gpio_set_level((gpio_num_t)LIN1_PIN_TX_PANEL, 1);
      lin3SuppressForward = false;
      lin2OverrideBusy = false;
      lin2OverrideArmed = false;
      lin2Owner = 0;
      lin3ModeByte = 0;
      lin3Budget = 0;
      lin3BridgeRecoveryPending = false;
      ++lin3BridgeRecoveryCount;
      lin3LastNote = "LIN3 eroare TX: LIN2 revine automat";
    }
  }
  // Parse the physical PANEL frame outside the ISR; the sample buffer is
  // frozen first. A failed decode never triggers a command or bus transmit.
  if(lin3PanelCapturing &&
     (uint32_t)((uint32_t)esp_timer_get_time()-lin3PanelCaptureStartedUs)>LIN3_PANEL_CAPTURE_US) {
    LinSlotEdge edges[LIN3_PANEL_MAX_EDGES];
    lin3PanelCapturing=false;
    const uint8_t n=lin3PanelEdgeCount;
    for(uint8_t i=0;i<n && i<LIN3_PANEL_MAX_EDGES;++i){
      edges[i].us=lin3PanelEdges[i].us;
      edges[i].level=lin3PanelEdges[i].level;
    }
    uint8_t data[3]={0};
    if(linSlotDecodePanel(edges,n,data)) {
      ++lin3PanelOk;
      if(lin3PanelConsecutiveGood<10) ++lin3PanelConsecutiveGood;
      lin3PanelMode=data[1];
      lin3LastPanelMs=millis();
      lin3LastPanelVerifiedUs=(uint32_t)esp_timer_get_time();
      if(lin3ModeByte && lin3PhysicalBaseline && data[1]!=lin3PhysicalBaseline) {
        // A real physical button changed the panel's state. It wins.
        lin3ModeByte=0;
        lin2OverrideArmed=false;
        ++lin3PhysicalPriority;
        lin3LastNote="Comanda virtuala oprita: s-a schimbat starea panoului original";
      }
    } else {
      ++lin3PanelBad;
      lin3PanelConsecutiveGood=0;
      lin3LastPanelMs=0;
      lin3LastPanelVerifiedUs=0;
      // Missing/invalid physical PANEL response while injecting: stop after
      // this frame, never deprive the driver of physical controls for 5 s.
      if(lin3ModeByte) {
        lin3ModeByte=0;
        lin2OverrideArmed=false;
        lin3LastNote="Comanda virtuala oprita: raspuns fizic PANEL invalid/lipsa";
      }
    }
  }
  lin3CanStationary=lin3Stationary();
  if(!lin3CanStationary) {
    lin2OverrideArmed=false;
    if(!lin2OverrideBusy)lin3ModeByte=0;
  }
  if(lin2OverrideArmed && lin3HoldEndUs &&
      (int32_t)((uint32_t)esp_timer_get_time()-lin3HoldEndUs)>=0) {
    lin2OverrideArmed=false;lin3ModeByte=0;
  }
  if(lin2OverrideArmed && (int32_t)((uint32_t)esp_timer_get_time()-lin2OverrideDeadlineUs)>=0) {
    lin2OverrideArmed=false;
    lin3ModeByte=0;
  }
  if(lin2OverrideBusy && lin3TimerStage==0 && !lin2Active) {
    lin3LastNote="LIN3 protejat: punte oprita, nu transmite";
  }
}
static void lin3Worker(void *arg) {
  uint8_t data[128];uart_event_t e;
  while(true) {
    if(xQueueReceive(lin1Queue,&e,pdMS_TO_TICKS(200))!=pdTRUE)continue;
    const uint32_t ts=micros();
    if(e.type==UART_DATA){
      size_t todo=e.size;
      while(todo){
        int ask=(int)(todo>sizeof(data)?sizeof(data):todo);
        int n=uart_read_bytes(LIN1_UART,data,ask,0);
        if(n<=0)break;
        uint32_t charUs=(10000000UL+lin1Baud/2)/lin1Baud;
        for(int i=0;i<n;i++){
          uint32_t tm=ts-(uint32_t)(n-i-1)*charUs;
          lin1Record('D',data[i],tm);
          if(lin1Capturing){++lin1RxBytes;if(data[i]==0x55)++lin1SyncBytes;}
          lin3Observe(data[i]);
        }
        lin1LastRxMs=millis();todo-=(size_t)n;
      }
    }else if(e.type==UART_BREAK){if(lin1Capturing)++lin1Breaks;lin1Record('B',0,ts);}
    else if(e.type==UART_FRAME_ERR){if(lin1Capturing)++lin1FrameErrors;lin1Record('F',0,ts);}
    else if(e.type==UART_FIFO_OVF || e.type==UART_BUFFER_FULL){
      if(lin1Capturing)++lin1BufferErrors;
      lin1Record('O',0,ts);uart_flush_input(LIN1_UART);xQueueReset(lin1Queue);lin3Parse=0;lin3FeedbackInvalidate();
    }else if(e.type==UART_PARITY_ERR)lin1Record('P',0,ts);
  }
}
static void lin3Setup() {
  // Reuse the already-running UART1 RX hardware as a full-duplex TX engine.
  // No second UART driver installation, no change to Serial / USB CDC.
  if(!lin1PortReady || !lin1Queue || !lin2Ready || lin1Baud!=19200)return;
  uart_dev_t *hw=UART_LL_GET_HW(LIN3_TX_UART);
  if(!uart_ll_is_tx_idle(hw) || uart_ll_get_txfifo_len(hw)<3) {
    Serial.println("LIN3: UART1 TX FIFO unavailable; injection disabled");return;
  }
  // GPIO19 remains a GPIO output for LIN2 until the GPTimer starts the reply.
  gpio_set_level((gpio_num_t)LIN1_PIN_TX_CAR,1);
  esp_rom_gpio_connect_out_signal(LIN1_PIN_TX_CAR,SIG_GPIO_OUT_IDX,false,false);
  gptimer_config_t tcfg={};
  tcfg.clk_src=GPTIMER_CLK_SRC_DEFAULT;
  tcfg.direction=GPTIMER_COUNT_UP;
  tcfg.resolution_hz=1000000;
  tcfg.intr_priority=2;
  esp_err_t e=gptimer_new_timer(&tcfg,&lin3Timer);
  if(e!=ESP_OK){Serial.printf("LIN3: GPTimer alloc %s\n",esp_err_to_name(e));return;}
  gptimer_event_callbacks_t cb={};cb.on_alarm=lin3Alarm;
  e=gptimer_register_event_callbacks(lin3Timer,&cb,nullptr);
  if(e==ESP_OK)e=gptimer_enable(lin3Timer);
  if(e==ESP_OK)e=gptimer_start(lin3Timer);
  if(e!=ESP_OK){Serial.printf("LIN3: GPTimer start %s\n",esp_err_to_name(e));return;}
  uart_set_rx_full_threshold(LIN1_UART,1);
  uart_set_rx_timeout(LIN1_UART,1);
  lin1ExternalConsumer=true;
  BaseType_t r=xTaskCreate(lin3Worker,"lin3_rx",6144,nullptr,17,&lin3Handle);
  if(r!=pdPASS || !lin3Handle){lin1ExternalConsumer=false;return;}
  lin3HwReady=true;lin3Ready=true;
  Serial.println("LIN3 TIMER+UART1 ready: GPTimer schedules full-duplex UART1 TX, no TX task");
}
static String lin3Json() {
  String s="{\"ready\":";s+=lin3Ready?"true":"false";
  s+=",\"pending\":";s+=(lin2OverrideArmed||lin2OverrideBusy)?"true":"false";
  s+=",\"mode\":\"";s+=(lin3ModeByte==0x23?"SPORT":lin3ModeByte==0x43?"COMFORT":lin3ModeByte==0x63?"ECO PRO":"-");s+="\"";
  s+=",\"master\":\"";s+=(lin2LastBreakMaster==1?"CAR":lin2LastBreakMaster==2?"PANEL":"NECUNOSCUT");s+="\"";
  s+=",\"stationary\":";s+=lin3Stationary()?"true":"false";
  s+=",\"pid49\":"+String(lin3Pid49Seen);
  s+=",\"fastPid49\":"+String(lin2FastPid49Matches);
  s+=",\"fastSync\":"+String(lin2FastSyncMatches);
  s+=",\"fastRejects\":"+String(lin2FastRejects);
  s+=",\"fastMissed\":"+String(lin2FastMissed);
  s+=",\"armed\":";s+=lin2OverrideArmed?"true":"false";
  s+=",\"sent\":"+String(lin3Sent);
  s+=",\"aborted\":"+String(lin3Aborted);
  s+=",\"late\":"+String(lin3Late);
  s+=",\"maxJitterUs\":"+String(lin3MaxJitterUs);
  s+=",\"txBackend\":\"GPTIMER+UART1\"";
  s+=",\"hwReady\":";s+=lin3HwReady?"true":"false";
  s+=",\"hwQueued\":"+String(lin3HwQueued);
  s+=",\"hwTimeouts\":"+String(lin3HwTimeouts);
  s+=",\"muxFailures\":"+String(lin3MuxFailures);
  s+=",\"lastStartLagUs\":"+String(lin3LastStartLagUs);
  s+=",\"maxStartLagUs\":"+String(lin3MaxJitterUs);
  s+=",\"armFailures\":"+String(lin3ArmFailures);
  s+=",\"armRejectReason\":"+String(lin3ArmRejectReason);
  s+=",\"armRejectCount\":"+String(lin3ArmRejectCount);
  s+=",\"txCompleted\":"+String(lin3TxCompleted);
  s+=",\"bridgeFaults\":"+String(lin3BridgeFaults);
  s+=",\"bridgeRecoveryPending\":";s+=lin3BridgeRecoveryPending?"true":"false";
  s+=",\"bridgeRecoveryCount\":"+String(lin3BridgeRecoveryCount);
  s+=",\"lastGateBits\":"+String(lin3LastGateBits);
  s+=",\"rejectGate\":"+String(lin3RejectGate);
  s+=",\"rejectCarLow\":"+String(lin3RejectCarLow);
  s+=",\"rejectUartBusy\":"+String(lin3RejectUartBusy);
  s+=",\"rejectFifo\":"+String(lin3RejectFifo);
  s+=",\"rejectNotStationary\":"+String(lin3RejectNotStationary);
  s+=",\"rejectLate\":"+String(lin3RejectLate);
  s+=",\"carMode\":"+String(lin3LastCarMode);
  s+=",\"carFramesOk\":"+String(lin3CarFramesOk);
  s+=",\"carAgeMs\":"+String(lin3LastCarMs?millis()-lin3LastCarMs:0xFFFFFFFFUL);
  s+=",\"panelMode\":"+String(lin3PanelMode);
  s+=",\"panelModeHex\":\""+String(lin3PanelMode,HEX)+"\"";
  s+=",\"panelOk\":"+String(lin3PanelOk);
  s+=",\"panelConsecutiveGood\":"+String(lin3PanelConsecutiveGood);
  s+=",\"panelBad\":"+String(lin3PanelBad);
  s+=",\"panelOverflows\":"+String(lin3PanelEdgeOverflow);
  s+=",\"physicalPriority\":"+String(lin3PhysicalPriority);
  s+=",\"panelAgeMs\":"+String(lin3LastPanelMs?millis()-lin3LastPanelMs:0xFFFFFFFFUL);
  s+=",\"budget\":"+String(lin3Budget);
  s+=",\"note\":\""+lin3LastNote+"\"}";
  return s;
}
static const char* lin08Request(uint8_t mode,const BmwLinModeFeedback* expected=nullptr);
static void lin08Cancel(uint8_t reason);
static const char* lin08ManualStart(uint8_t mode);
static void lin08ManualCancel();
static String lin08Json();
static void lin3RegisterRoutes() {
  server.on("/lin3/status",HTTP_GET,[](){server.sendHeader("Cache-Control","no-store");server.send(200,"application/json",lin3Json());});
  server.on("/lin08/status",HTTP_GET,[](){server.sendHeader("Cache-Control","no-store");server.send(200,"application/json",lin08Json());});
  auto doPress=[](uint8_t mode){
    autoLinManualArm(); // one-shot, never disables AUTO
    const char* fail=lin08ManualStart(mode);
    server.send(fail?409:200,"text/plain; charset=utf-8",fail?fail:"LIN08 request received; check /lin3/status and /lin08/status for confirmation");
  };
  server.on("/lin3/sport",HTTP_POST,[doPress](){doPress(0x23);});
  server.on("/lin3/comfort",HTTP_POST,[doPress](){doPress(0x43);});
  server.on("/lin3/eco",HTTP_POST,[doPress](){doPress(0x63);});
  server.on("/lin3/stop",HTTP_POST,[](){autoLinCancelTx("CANCEL HTTP; autoritate neschimbata");lin08ManualCancel();lin08Cancel(21);server.send(200,"text/plain","LIN08 cancel only; AUTO authority unchanged");});
}
