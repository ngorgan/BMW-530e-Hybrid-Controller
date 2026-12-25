#pragma once
// Shadow 2.7.14: AUTO LIN ONLY is inhibited at SOC <= 5%; resume at >= 8%.
// Calculation, diagnostics, network, physical-panel bridge and manual LIN
// requests must continue normally while automatic requests are blocked.
#include <math.h>

struct BmwLowSocGate {
  static constexpr float STOP_SOC = 5.0f;
  static constexpr float RESUME_SOC = 8.0f;
  bool initialized = false;
  bool inhibited = false;

  void observe(bool socValid, float soc) {
    if (!socValid || !isfinite(soc)) return;  // Preserve existing gate on data loss.
    if (!initialized) {
      // After reboot inside the 5-8% hysteresis band, fail conservatively.
      inhibited = soc < RESUME_SOC;
      initialized = true;
    } else if (soc <= STOP_SOC) {
      inhibited = true;
    } else if (soc >= RESUME_SOC) {
      inhibited = false;
    }
  }
};
