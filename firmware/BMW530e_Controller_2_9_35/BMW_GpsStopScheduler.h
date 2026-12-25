#pragma once
#include <stdint.h>

// A stop is a genuine CAN 0x1A1 zero-speed episode, not "no CAN".
// One query per episode when clock valid; retry after 10 s only without a clock.
// CAN speed becoming nonzero re-arms the NEXT stop. The caller must also
// verify a fresh speed=0 frame and exclude concurrent CAN/OTA operations.
struct BmwGpsStopScheduler {
  static constexpr uint32_t SETTLE_MS = 2000UL;
  static constexpr uint32_t CLOCK_RETRY_MS = 10000UL;
  uint32_t lastQueryMs=0;
  bool stopped = false;
  bool queried = false;
  bool zeroEverSeen = false;
  uint32_t stopSinceMs = 0;
  uint32_t stopsObserved = 0;
  uint32_t queries = 0;

  void observeSpeedRaw(uint16_t speedRaw, uint32_t nowMs) {
    if (speedRaw != 0U) {
      stopped = false;
      queried = false;
      return;
    }
    zeroEverSeen = true;
    if (!stopped) {
      stopped = true;
      queried = false;
      stopSinceMs = nowMs;
      ++stopsObserved;
    }
  }

  bool readyForQuery(uint32_t nowMs, bool freshCanZero, bool busy, bool needClock=false) const {
    const bool due=!queried || (needClock && (uint32_t)(nowMs-lastQueryMs)>=CLOCK_RETRY_MS);
    return stopped && due && freshCanZero && !busy &&
           (uint32_t)(nowMs - stopSinceMs) >= SETTLE_MS;
  }

  void markQueried(uint32_t nowMs=0) {
    if (!stopped) return;
    queried = true;
    lastQueryMs=nowMs;
    ++queries;
  }
};
