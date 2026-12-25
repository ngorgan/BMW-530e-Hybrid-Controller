#pragma once
// Shadow 2.7.31: non-actuating AUTO-LIN recovery gate.
// A fault does not turn AUTO off: it only requires a CONTINUOUS period of
// valid CAN, neutral physical PID08 and idle/recovered LIN before new output.
// No intervention in the physical LIN bridge is made by this helper.
#include <stdint.h>

struct BmwLinRecoveryGate {
  static constexpr uint32_t MIN_STABLE_MS = 3000U;  // existing stabilization
  static constexpr uint32_t RELATED_FAULT_MS = 60000U;
  bool active = false;
  bool healthyStarted = false;
  bool seenFault = false;
  bool faultRecovery = false;
  uint32_t healthySinceMs = 0;
  uint32_t requiredStableMs = MIN_STABLE_MS;
  uint32_t lastFaultMs = 0;
  uint32_t faultCount = 0;
  uint8_t recentFaults = 0;

  void reset() { *this = BmwLinRecoveryGate(); }

  void startLowSocExit() {
    active = true;
    faultRecovery = false;
    healthyStarted = false;
    requiredStableMs = MIN_STABLE_MS;
  }

  void startFault(uint32_t now) {
    if (seenFault && (uint32_t)(now-lastFaultMs)<RELATED_FAULT_MS) {
      if (recentFaults<4) ++recentFaults;
    } else recentFaults = 1;
    seenFault = true;
    faultRecovery = true;
    lastFaultMs = now;
    ++faultCount;
    // Repeated communication faults: 3, 6, 12, 24 s of continuous health.
    // Backoff is bounded and never latches the automatic controller OFF.
    requiredStableMs = MIN_STABLE_MS << (recentFaults-1);
    active = true;
    healthyStarted = false;
  }

  bool tick(uint32_t now, bool healthy) {
    if (!active) return true;
    if (!healthy) {
      healthyStarted = false;
      return false;
    }
    if (!healthyStarted) {
      healthyStarted = true;
      healthySinceMs = now;
      return false;
    }
    if ((uint32_t)(now-healthySinceMs)<requiredStableMs) return false;
    active = false;
    healthyStarted = false;
    return true;
  }
};
