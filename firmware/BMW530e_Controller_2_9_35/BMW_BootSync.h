#pragma once
// Shadow 2.7.27: reconstruct the startup control preference from fresh RPM.
// This is an OBSERVED ICE state, never a claim about the physical BMW mode.
// Once fresh RPM is observed, AUTO-LIN may reconcile the current request
// with fresh BMW mode feedback using the existing safety gates.
#include <stdint.h>
#include "BMW_RequestedMode.h"

struct BmwBootSync {
  bool pending = true;
  bool holdObserved = true;
  RequestedMode observed = REQUEST_EV;

  void reset() {
    pending = true;
    holdObserved = true;
    observed = REQUEST_EV; // unused while pending, not an EV command
  }

  bool observeFreshRpm(bool valid, uint16_t rpmRaw, RequestedMode &initial) {
    if (!pending) return true;
    if (!valid) return false;
    observed = rpmRaw > 100U ? REQUEST_SPORT : REQUEST_EV;
    initial = observed;
    holdObserved = false;
    pending = false;
    return true;
  }

  // No arbitrary mode transition is needed after a valid initial observation.
  bool suppressOutput(RequestedMode) { return pending; }

  void manualTx() { holdObserved = false; }
};
