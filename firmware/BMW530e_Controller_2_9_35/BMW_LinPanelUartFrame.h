#pragma once
// Pure frame envelope for UART0 PANEL. Never infer bytes or search arbitrary
// subsequences. The hardware FIFO belongs to one identified CAR BREAK epoch.
#include "BMW_Lin08Protocol.h"
enum class BmwPanelRxResult : uint8_t {
  OK=0, NOT_READY=1, EPOCH=2, SIZE=3, HEADER=4, HW_ERROR=5
};
static inline BmwPanelRxResult bmwPanelUartFrame(const uint8_t* bytes, size_t count,
    bool ready, bool sameEpoch, bool hwError, BmwLin08Frame& out) {
  if(!ready)return BmwPanelRxResult::NOT_READY;
  if(!sameEpoch)return BmwPanelRxResult::EPOCH;
  if(hwError)return BmwPanelRxResult::HW_ERROR;
  // Some UARTs deliver a single zero for the BREAK immediately after FIFO
  // reset. Permit only that exact leading zero, not arbitrary junk or suffixes.
  const size_t start=(count==12 && bytes[0]==0)?1:0;
  if(count!=start+11)return BmwPanelRxResult::SIZE;
  if(bytes[start]!=0x55 || bytes[start+1]!=0x08)return BmwPanelRxResult::HEADER;
  memcpy(out.data,bytes+start+2,8);
  out.lin_checksum=bytes[start+10];
  // CRC8 and LIN enhanced checksum are checked by the existing diagnostics,
  // before the frame may affect life-counter, gesture, or command state.
  return BmwPanelRxResult::OK;
}
