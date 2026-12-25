#pragma once
#include <stdint.h>
#include <math.h>
// Distance excluded from the planning budget, NOT from the physical odometer.
struct BmwUrbanCheckpoint { int32_t day; float excludedKm; };
struct BmwUrbanBudget {
  static constexpr float FAST_KMH = 70.0f;
  // Requested one-off estimate for the service day of 2026-12-05 only.
  static constexpr int32_t CORRECTION_DAY = 20792;
  static constexpr float CORRECTION_KM = 25.0f;
  double excludedKm = 0.0;
  void reset() { excludedKm = 0.0; }
  void observe(float km, bool speedFresh, float speed) {
    if (speedFresh && isfinite(speed) && speed > FAST_KMH &&
        isfinite(km) && km > 0.0f && km <= 0.25f) excludedKm += km;
  }
  float excluded(float total) const {
    if (!isfinite(total) || total <= 0.0f) return 0.0f;
    return (float)fmin((double)total, fmax(0.0, excludedKm));
  }
  float urbanKm(float total) const {
    return isfinite(total) && total > 0.0f ? fmaxf(0.0f, total - excluded(total)) : 0.0f;
  }
  BmwUrbanCheckpoint checkpoint(int32_t day, float total) const { return {day, excluded(total)}; }
  void restore(int32_t day, float total, const BmwUrbanCheckpoint* saved, bool firstInstall) {
    reset();
    if (saved && saved->day == day && isfinite(saved->excludedKm) && saved->excludedKm >= 0.0f)
      excludedKm = fminf(saved->excludedKm, fmaxf(0.0f,total));
    else if (firstInstall && day == CORRECTION_DAY && isfinite(total))
      excludedKm = fminf(CORRECTION_KM, fmaxf(0.0f,total));
  }
};
