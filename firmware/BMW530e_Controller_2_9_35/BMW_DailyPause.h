#pragma once
// BMW Shadow 2.7.4: deterministic pause calculation across an ESP power-off.
// Pure uint32_t helpers also compiled by host-side C++ tests.
#include <stdint.h>

// Reconstruct actual wake time once NTP or ATM02 first supplies a valid clock.
// millis() subtraction deliberately uses modular unsigned arithmetic.
static inline uint32_t bmwWakeEpochAtFirstClock(
    uint32_t currentLocalEpoch, uint32_t wakeMs, uint32_t nowMs) {
  const uint32_t elapsed = (uint32_t)(nowMs - wakeMs) / 1000UL;
  return currentLocalEpoch >= elapsed ? currentLocalEpoch - elapsed : 0;
}

// Before the ESP loses power, NVS stores either an exact sleep checkpoint
// or a prior valid-time activity checkpoint. No trusted checkpoint = unknown
// pause; do not silently assume the 3-hour requirement was met.
static inline uint32_t bmwPauseFromPersistedEpochs(
    uint32_t wakeLocalEpoch, uint32_t sleepEpoch, uint32_t lastSeenEpoch) {
  if (wakeLocalEpoch != 0 && sleepEpoch != 0 &&
      wakeLocalEpoch >= sleepEpoch)
    return wakeLocalEpoch - sleepEpoch;
  if (wakeLocalEpoch != 0 && lastSeenEpoch != 0 &&
      wakeLocalEpoch >= lastSeenEpoch)
    return wakeLocalEpoch - lastSeenEpoch;
  return 0;
}

// Shared pure policy for production and host regression tests.
static inline bool bmwDailyResetAllowed(uint32_t localEpoch,int32_t previousDay,
    uint32_t pauseSec,uint8_t boundaryHour,uint32_t minimumPause,bool initial) {
  const uint32_t boundary=(uint32_t)boundaryHour*3600UL;
  if(localEpoch<boundary || localEpoch%86400UL<boundary) return false;
  const int32_t day=(int32_t)((localEpoch-boundary)/86400UL);
  return (previousDay==INT32_MIN || day>previousDay) && (initial || pauseSec>=minimumPause);
}
// Do not fabricate negative distances or fuel after an interrupted checkpoint.
template<typename T> static inline T bmwDayDelta(T live,T old) {
  return live>=old ? live-old : T(0);
}
