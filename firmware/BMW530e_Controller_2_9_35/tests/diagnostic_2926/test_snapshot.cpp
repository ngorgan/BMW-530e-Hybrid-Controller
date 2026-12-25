// Exercise the actual production receiver header with simulated registers/time.
// This does not model GPIO interrupt latency, UART analogue sampling or ESP IRAM.
#include "mock_hw.h"
#include "BMW_LinPanelUart.h"
#include <cassert>
#include <iostream>
using R=BmwPanelRxResult;
static const uint8_t good[11]={0x55,0x08,0x85,0x71,0,0xf3,0xfc,0xf8,0xff,0xff,0x17};
static uint32_t start(uint64_t t){mockNow=t-1000;linPanelUartBreak();mockNow=t;linPanelUartHeader((uint32_t)t);linPanelUartArmSnapshot();return linPanelUartHeaderEpoch;}
static void bytes(unsigned n=11,bool zeroPrefix=false){mockFifo.count=n;memset(mockFifo.data,0,sizeof(mockFifo.data));memcpy(mockFifo.data+zeroPrefix,good,n>11?11:n);}
static void alarm(uint64_t t,uint64_t target){mockNow=t;gptimer_alarm_event_data_t e{t,target};linPanelUartAlarm(linPanelUartTimer,&e,nullptr);}
static BmwPanelUartSample check(uint32_t epoch,uint32_t header,R expected){BmwLin08Frame f{};auto s=linPanelUartRead(epoch,header,f);assert(s.result==expected);if(expected==R::OK)assert(bmwLin08Valid(f));return s;}
int main(){
  linPanelUartReady=true;linPanelUartTimer=(void*)1;
  // Normal hardware completion, followed by unrelated BREAKs before loop runs.
  auto e=start(10000);bytes();assert(linPanelUartPending(e,10000));alarm(15649,mockAlarm);assert(linPanelUartPending(e,10000));alarm(15650,mockAlarm);assert(!linPanelUartPending(e,10000));
  assert(mockFifo.count==0);auto reads=mockFifoReads;mockNow=19000;mockRaw=UART_BRK_DET_INT_RAW_M;linPanelUartBreak();mockNow=21000;linPanelUartBreak();
  auto s=check(e,10000,R::OK);assert(s.source==1&&s.age==5650&&s.flags==0&&mockFifoReads==reads);
  // Fallback captures previous data before the next break completes, no flag masking.
  e=start(30000);bytes();mockNow=38020;linPanelUartBoundary(38000);mockNow=38680;mockRaw=UART_BRK_DET_INT_RAW_M;linPanelUartBreak();s=check(e,30000,R::OK);assert(s.source==2&&s.age==8020);
  // An early/late/unknown boundary must reject, not salvage ambiguous bytes.
  e=start(50000);bytes();mockNow=55000;linPanelUartBoundary(55000);assert(check(e,50000,R::EPOCH).source==3);
  e=start(70000);bytes();mockNow=78101;linPanelUartBoundary(78000);assert(check(e,70000,R::EPOCH).source==3);
  e=start(90000);bytes();mockNow=98680;linPanelUartBreak();assert(check(e,90000,R::EPOCH).source==3);
  // Flags belonging to the actual response are still errors, including BREAK.
  for(unsigned flag:{UART_BRK_DET_INT_RAW_M,UART_FRM_ERR_INT_RAW_M,UART_PARITY_ERR_INT_RAW_M,UART_RXFIFO_OVF_INT_RAW_M}){
    auto t=mockNow+20000; e=start(t);bytes();mockRaw=flag;alarm(t+5650,mockAlarm);s=check(e,(uint32_t)t,R::HW_ERROR);assert(s.flags==flag);
  }
  // Exact header and length including optional one leading zero.
  auto t=mockNow+20000;e=start(t);bytes(12,true);alarm(t+5650,mockAlarm);assert(check(e,(uint32_t)t,R::OK).count==12);
  for(unsigned n:{0U,3U,10U,12U,13U,128U}){t=mockNow+20000;e=start(t);bytes(n);alarm(t+5650,mockAlarm);check(e,(uint32_t)t,R::SIZE);}
  t=mockNow+20000;e=start(t);bytes();mockFifo.data[1]=0x49;alarm(t+5650,mockAlarm);check(e,(uint32_t)t,R::HEADER);
  // New PID08 frame may overwrite the mailbox, but cannot be mistaken for old.
  t=mockNow+20000;e=start(t);bytes();alarm(t+5650,mockAlarm);auto oldE=e;auto oldT=t;auto oldAlarm=mockAlarm;
  t+=100000;e=start(t);bytes();alarm(t+5650,oldAlarm);assert(linPanelUartPending(e,(uint32_t)t));alarm(t+5650,mockAlarm);check(oldE,(uint32_t)oldT,R::EPOCH);check(e,(uint32_t)t,R::OK);check(e,(uint32_t)t+1,R::EPOCH);
  // Timer scheduling failure: fallback still has bounded, same-frame snapshot.
  mockArmFailure=true;t+=100000;e=start(t);bytes();mockNow=t+8000;linPanelUartBoundary((uint32_t)mockNow);check(e,(uint32_t)t,R::OK);assert(linPanelUartSnapshots[3]==1);mockArmFailure=false;
  // Header and snapshot straddle the 32-bit microsecond wrap.
  t=0xffffffffULL-2000;e=start(t);bytes();alarm(t+5650,mockAlarm);assert(check(e,(uint32_t)t,R::OK).age==5650);
  // An unready receiver cannot silently fall back to GPIO bytes.
  linPanelUartReady=false;check(e,(uint32_t)t,R::NOT_READY);
  std::cout<<"PASS actual receiver with mocked FIFO, timer, epoch, flag and wrap scenarios\n";
}
