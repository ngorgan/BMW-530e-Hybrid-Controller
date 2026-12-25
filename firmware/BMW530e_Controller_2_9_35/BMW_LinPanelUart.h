#pragma once
// UART0 RX only, GPIO20. A dedicated GPTimer snapshots the FIFO in DRAM
// at the end of the PID08 capture window, before the next BREAK can reset it.
// The GPIO bridge stays authoritative for forwarding and the slot trigger.
// Never attach UART0 TX to a LIN GPIO.
#include "BMW_LinPanelUartFrame.h"
#include <driver/uart.h>
#include <driver/gptimer.h>
#include <esp_timer.h>
#include <hal/uart_ll.h>
#include <soc/uart_reg.h>
#include <soc/gpio_sig_map.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <esp_log.h>
#include <stdio.h>
#include <stdarg.h>

static DRAM_ATTR volatile bool linPanelUartReady=false;
static DRAM_ATTR volatile uint32_t linPanelUartEpoch=0;
static DRAM_ATTR volatile uint32_t linPanelUartHeaderEpoch=0;
static DRAM_ATTR volatile bool linPanelUartHeaderArmed=false;
static uint32_t linPanelUartResults[6]={}; // main loop writes, MQTT snapshots
static DRAM_ATTR gptimer_handle_t linPanelUartTimer=nullptr;
static DRAM_ATTR volatile uint32_t linPanelUartHeaderUs=0;
static DRAM_ATTR volatile uint64_t linPanelUartAlarmTarget=0;
static constexpr uint32_t LIN_PANEL_UART_WINDOW_US=5650U;
// The producer is either GPIO level-1 ISR or GPTimer level-1 ISR (same core,
// no nesting at the same priority); the main loop only reads the mailbox.
// Publication epoch is zero while changing it. Never read hardware FIFO in loop.
struct BmwPanelUartMailbox {
  volatile uint32_t epoch=0,header=0,flags=0,age=0;
  volatile uint8_t bytes[12]={},count=0,source=0;
};
static DRAM_ATTR BmwPanelUartMailbox linPanelUartMailbox;
// timer, before next header, invalid/early boundary, alarm scheduling failures,
// missing/mismatched mailbox on read; cumulative per boot.
static DRAM_ATTR uint32_t linPanelUartSnapshots[5]={};
static DRAM_ATTR uint32_t linPanelUartSnapshotMaxAge=0;
static uint32_t linPanelUartFlagCounts[4]={}; // frame, parity, overflow, BREAK

// Flags from the ESP32-C6 UART RAW register; interrupt delivery stays disabled.
static constexpr uint32_t LIN_PANEL_UART_ERRORS=UART_FRM_ERR_INT_RAW_M |
    UART_PARITY_ERR_INT_RAW_M | UART_RXFIFO_OVF_INT_RAW_M | UART_BRK_DET_INT_RAW_M;
static constexpr uint32_t LIN_PANEL_UART_PRE_HEADER_CLEAR=UART_FRM_ERR_INT_RAW_M |
    UART_PARITY_ERR_INT_RAW_M | UART_BRK_DET_INT_RAW_M;
struct BmwPanelUartSample {
  uint8_t bytes[12]={};
  uint8_t count=0;
  uint32_t flags=0,age=0;
  uint8_t source=0; // 1 timer, 2 boundary, 3 rejected boundary
  BmwPanelRxResult result=BmwPanelRxResult::NOT_READY;
};
static int linPanelNoConsoleLog(const char*,va_list){return 0;}

// ISR-only, bounded to 12 bytes. Boundary fallback must run before the
// next BREAK can deliver any UART byte. Invalidation retains no old frame.
static void IRAM_ATTR linPanelUartSnapshot(uint32_t now,uint8_t source){
  if(!linPanelUartHeaderArmed)return;
  linPanelUartHeaderArmed=false;
  __atomic_store_n(&linPanelUartMailbox.epoch,0U,__ATOMIC_RELEASE);
  // Prevent a reader from observing mixed records across a new publication.
  __atomic_thread_fence(__ATOMIC_SEQ_CST);
  linPanelUartMailbox.header=linPanelUartHeaderUs;
  linPanelUartMailbox.source=source;
  const uint32_t age=now-linPanelUartHeaderUs;
  linPanelUartMailbox.age=age;
  uint32_t count=0,flags=0;
  uint8_t bytes[12];
  if(source!=3){
    uart_dev_t* hw=UART_LL_GET_HW(UART_NUM_0);
    count=uart_ll_get_rxfifo_len(hw);
    flags=REG_READ(UART_INT_RAW_REG(0)) & LIN_PANEL_UART_ERRORS;
    const uint32_t take=count>12U?12U:count;
    if(take)uart_ll_read_rxfifo(hw,bytes,take);
    flags|=REG_READ(UART_INT_RAW_REG(0)) & LIN_PANEL_UART_ERRORS;
    for(uint32_t i=0;i<12U;++i)linPanelUartMailbox.bytes[i]=(i<take)?bytes[i]:0;
  }else{
    for(uint32_t i=0;i<12U;++i)linPanelUartMailbox.bytes[i]=0;
  }
  linPanelUartMailbox.count=(uint8_t)(count>255U?255U:count);
  linPanelUartMailbox.flags=flags;
  ++linPanelUartSnapshots[source-1U];
  if(age>linPanelUartSnapshotMaxAge)linPanelUartSnapshotMaxAge=age;
  __atomic_store_n(&linPanelUartMailbox.epoch,linPanelUartHeaderEpoch,__ATOMIC_RELEASE);
}
static bool IRAM_ATTR linPanelUartAlarm(gptimer_handle_t timer,
                                      const gptimer_alarm_event_data_t* ed,void*){
  (void)timer;
  if(!linPanelUartReady || !linPanelUartHeaderArmed ||
     !linPanelUartAlarmTarget || ed->alarm_value!=linPanelUartAlarmTarget)return false;
  const uint32_t now=(uint32_t)esp_timer_get_time();
  if(now-linPanelUartHeaderUs>=LIN_PANEL_UART_WINDOW_US)
    linPanelUartSnapshot(now,1);
  return false;
}

static void linPanelUartSetup(){
  // Arduino Serial already uses USB Serial/JTAG (CDCOnBoot=cdc). The fixed
  // ESP-IDF SDK still configures UART0 console. Release its normal stdio and
  // ROM logging at runtime, BEFORE changing baud. Do not edit sdkconfig.h.
  // A crash/panic can still override ROM logging; UART0 TX is NOT on LIN.
#if !defined(ARDUINO_USB_CDC_ON_BOOT) || !ARDUINO_USB_CDC_ON_BOOT
  Serial.println("LIN PANEL UART0: requires USB CDC on boot; injection disabled");
  return;
#endif
  if(!lin2Ready || uart_is_driver_installed(UART_NUM_0)){
    Serial.println("LIN PANEL UART0: already owned or bridge unavailable; injection disabled");
    return;
  }
  // freopen preserves shared FILE objects referenced by existing tasks.
  // Disable normal stdio input as well, so no console reader can drain FIFO0.
  FILE* probe=fopen("/dev/null","r+");
  if(!probe){Serial.println("LIN PANEL UART0: /dev/null unavailable; injection disabled");return;}
  fclose(probe);
  esp_log_set_vprintf(linPanelNoConsoleLog);
  esp_log_level_set("*",ESP_LOG_NONE);
  esp_rom_install_channel_putc(1,nullptr);
  FILE* in=freopen("/dev/null","r",stdin);
  FILE* out=freopen("/dev/null","w",stdout);
  FILE* err=freopen("/dev/null","w",stderr);
  if(!in || !out || !err){
    Serial.println("LIN PANEL UART0: stdio detach failed; injection disabled");
    return;
  }
  uart_config_t cfg={};
  cfg.baud_rate=19200;cfg.data_bits=UART_DATA_8_BITS;
  cfg.parity=UART_PARITY_DISABLE;cfg.stop_bits=UART_STOP_BITS_1;
  cfg.flow_ctrl=UART_HW_FLOWCTRL_DISABLE;cfg.source_clk=UART_SCLK_DEFAULT;
  esp_err_t e=uart_param_config(UART_NUM_0,&cfg);
  if(e!=ESP_OK){Serial.printf("LIN PANEL UART0 config error %d\n",(int)e);return;}
  // Only connect input signal; retain GPIO20 interrupt and pull-up configured
  // by lin2BridgeSetup. No uart_set_pin and no output-matrix changes.
  esp_rom_gpio_connect_in_signal(LIN2_PIN_RX_PANEL,U0RXD_IN_IDX,false);
  REG_WRITE(UART_INT_ENA_REG(0),0);
  uart_ll_rxfifo_rst(UART_LL_GET_HW(UART_NUM_0));
  REG_WRITE(UART_INT_CLR_REG(0),0xFFFFFFFFU);
  // Allocate only AFTER the original LIN3 TX timer has been allocated.
  // Never steal its resource; fail closed if a second timer isn't available.
  if(!linIramServiceActive || !linIramSdkAddressesOk()){
    Serial.println("LIN PANEL UART0: IRAM bridge unavailable; injection disabled");return;
  }
  gptimer_config_t tcfg={};
  tcfg.clk_src=GPTIMER_CLK_SRC_DEFAULT;tcfg.direction=GPTIMER_COUNT_UP;
  tcfg.resolution_hz=1000000;tcfg.intr_priority=1;
  e=gptimer_new_timer(&tcfg,&linPanelUartTimer);
  if(e!=ESP_OK){Serial.printf("LIN PANEL snapshot timer alloc %d; injection disabled\n",(int)e);return;}
  gptimer_event_callbacks_t cb={};cb.on_alarm=linPanelUartAlarm;
  e=gptimer_register_event_callbacks(linPanelUartTimer,&cb,nullptr);
  if(e==ESP_OK)e=gptimer_enable(linPanelUartTimer);
  if(e==ESP_OK)e=gptimer_start(linPanelUartTimer);
  if(e!=ESP_OK){Serial.printf("LIN PANEL snapshot timer start %d; injection disabled\n",(int)e);return;}
  linPanelUartReady=true;
  Serial.println("LIN PANEL UART0 RX GPIO20 19200 8N1 + GPTimer snapshot ready; UART1 CAR");
}

// Called at a CAR-originated dominant edge, just AFTER forwarding it.
// If it is the next header, the new BREAK cannot have delivered any UART
// byte yet. Do not recover if this edge came too early or processing is late.
// A false/ambiguous boundary fails closed; no inferred data are accepted.
static inline __attribute__((always_inline)) void linPanelUartBoundary(uint32_t edgeUs){
  if(!linPanelUartReady || !linPanelUartHeaderArmed)return;
  const uint32_t now=(uint32_t)esp_timer_get_time();
  const bool safe=edgeUs-linPanelUartHeaderUs>=LIN_PANEL_UART_WINDOW_US && now-edgeUs<=100U;
  linPanelUartSnapshot(now,safe?2:3);
}
// Called only after forwarding BREAK rising. If the preceding falling edge
// was missed, its FIFO is no longer trustworthy: publish explicit rejection.
// Crucially, a completed mailbox is NOT cleared by any unrelated BREAK.
static inline __attribute__((always_inline)) void linPanelUartBreak(){
  if(!linPanelUartReady)return;
  if(linPanelUartHeaderArmed)linPanelUartSnapshot((uint32_t)esp_timer_get_time(),3);
  ++linPanelUartEpoch;
  uart_ll_rxfifo_rst(UART_LL_GET_HW(UART_NUM_0));
  REG_WRITE(UART_INT_CLR_REG(0),0xFFFFFFFFU);
}
// Header flags from the preceding normal BREAK are cleared before response.
// Any subsequent BREAK/FRAME/PARITY/OVERFLOW within the response is rejected.
static inline __attribute__((always_inline)) void linPanelUartHeader(uint32_t headerUs){
  if(!linPanelUartReady || !linPanelUartEpoch)return;
  REG_WRITE(UART_INT_CLR_REG(0),LIN_PANEL_UART_PRE_HEADER_CLEAR);
  linPanelUartHeaderEpoch=linPanelUartEpoch;
  linPanelUartHeaderUs=headerUs;
  linPanelUartHeaderArmed=true;
  linPanelUartAlarmTarget=0;
}
// Called at the end of the existing PID08 header ISR, after all slot gating.
// Schedule relative to the hardware counter. Small setup time adds a few us
// to the snapshot deadline, never moves it before the end of the old window.
static void IRAM_ATTR linPanelUartArmSnapshot(){
  if(!linPanelUartReady || !linPanelUartHeaderArmed)return;
  uint64_t count=0;
  if(gptimer_get_raw_count(linPanelUartTimer,&count)!=ESP_OK){++linPanelUartSnapshots[3];return;}
  gptimer_alarm_config_t a={};
  a.alarm_count=count+LIN_PANEL_UART_WINDOW_US;
  a.flags.auto_reload_on_alarm=false;
  linPanelUartAlarmTarget=a.alarm_count;
  if(gptimer_set_alarm_action(linPanelUartTimer,&a)!=ESP_OK){
    linPanelUartAlarmTarget=0;++linPanelUartSnapshots[3];
  }
}
static bool linPanelUartPending(uint32_t epoch,uint32_t header){
  return linPanelUartReady && linPanelUartHeaderArmed &&
      epoch==linPanelUartHeaderEpoch && header==linPanelUartHeaderUs;
}
static BmwPanelUartSample linPanelUartRead(uint32_t epoch,uint32_t header,BmwLin08Frame& out){
  BmwPanelUartSample s;
  if(!linPanelUartReady)return s;
  const uint32_t published=__atomic_load_n(&linPanelUartMailbox.epoch,__ATOMIC_ACQUIRE);
  if(!epoch || published!=epoch || linPanelUartMailbox.header!=header){
    s.result=BmwPanelRxResult::EPOCH;
    __atomic_add_fetch(&linPanelUartSnapshots[4],1U,__ATOMIC_RELAXED);return s;
  }
  s.count=linPanelUartMailbox.count;s.flags=linPanelUartMailbox.flags;
  s.source=linPanelUartMailbox.source;s.age=linPanelUartMailbox.age;
  for(unsigned i=0;i<12;++i)s.bytes[i]=linPanelUartMailbox.bytes[i];
  __atomic_thread_fence(__ATOMIC_SEQ_CST);
  const bool same=__atomic_load_n(&linPanelUartMailbox.epoch,__ATOMIC_ACQUIRE)==epoch &&
      linPanelUartMailbox.header==header && (s.source==1 || s.source==2);
  if(!same && s.source!=3)__atomic_add_fetch(&linPanelUartSnapshots[4],1U,__ATOMIC_RELAXED);
  // Do not ignore a BREAK flag in the saved response. The expected BREAK of
  // the following header is outside this snapshot, not an error exemption.
  s.result=bmwPanelUartFrame(s.bytes,s.count,true,same,s.flags!=0,out);
  return s;
}
