#pragma once
// Shadow 2.7.12 - paired ICE/EV thresholds and dynamic EV launch threshold, deterministic/no Arduino deps.
// SOC is DISPLAYED SOC and eSoc = SOC_real - SOC_target for the EXISTING
// continuous day plan (100->10% on first 100km; 10% floor after). Charging raises real SOC.
#include <math.h>
#include <stdint.h>

struct BmwLaunchStrategy {
  static constexpr float HARD_MIN_KMH = 15.0f;
  static constexpr float BASE_KMH = 20.0f;
  static constexpr float MAX_KMH = 30.0f;
  static constexpr float BONUS_FULL_SOC_POINTS = 5.0f;
  static constexpr float EARLY_ICE_DEFICIT_POINTS = 5.0f;

  static float clampSpeed(float x) {
    return x < HARD_MIN_KMH ? HARD_MIN_KMH :
           x > MAX_KMH ? MAX_KMH : x;
  }
  static float speedKmh(float eSoc, bool ambientValid, float ambientC) {
    // At/below trajectory: 20 km/h; modest bonus only for actual surplus.
    float speed = BASE_KMH;
    if (isfinite(eSoc) && eSoc > 0.0f) {
      const float surplus = eSoc < BONUS_FULL_SOC_POINTS ?
                             eSoc : BONUS_FULL_SOC_POINTS;
      speed += (MAX_KMH - BASE_KMH) * surplus / BONUS_FULL_SOC_POINTS;
    }
    // Outside temp is a proxy for cold battery + cabin heat load, not an
    // assertion of measured cell capacity. No ambient data: neutral factor.
    if (ambientValid && isfinite(ambientC)) {
      if (ambientC < -10.0f) speed *= 0.50f;
      else if (ambientC < 0.0f) speed *= 0.70f;
      else if (ambientC < 10.0f) speed *= 0.85f;
    }
    return clampSpeed(speed);
  }
  // Agreed paired thresholds, not a fixed 10 km/h deduction:
  // SPORT 15/17/20/25/30 -> EV 7/9/12/15/20 km/h.
  // Between anchors interpolate continuously. For ordinary SPORT thresholds
  // above 30 km/h retain the historical 10 km/h normal hysteresis.
  static float returnEvKmh(float sportKmh) {
    if (!isfinite(sportKmh)) return 0.0f;
    if (sportKmh <= 15.0f) return fmaxf(0.0f, sportKmh - 8.0f);
    if (sportKmh <= 20.0f) return sportKmh - 8.0f;
    if (sportKmh <= 25.0f) {
      const float proportion = (sportKmh - 20.0f) / 5.0f;
      const float hysteresis = 8.0f + 2.0f * proportion;
      return sportKmh - hysteresis;
    }
    return fmaxf(0.0f, sportKmh - 10.0f);
  }
  static bool preconfirmIce(float eSoc, int trafficState) {
    // No invented low absolute-SOC threshold; eSoc is the real plan deficit.
    // Require a meaningful deficit, not a one-sample 0.5 pp SOC rounding.
    // TRAFFIC_JAM=2; slow/fluid are allowed once the 5 s intent is verified.
    return isfinite(eSoc) && eSoc <= -EARLY_ICE_DEFICIT_POINTS &&
           trafficState != 2;
  }
};

// Intent confirmation occurs before the dynamic launch threshold is crossed.
// Each launch has its own instance; cancelled intent must restart 5 s.
struct BmwLaunchIntent {
  bool active = false;
  uint32_t startedAt = 0;
  void reset() {active=false;startedAt=0;}
  void observe(bool wanted, uint32_t now) {
    if (!wanted) {reset();return;}
    if (!active) {active=true;startedAt=now;}
  }
  bool confirmed(uint32_t now, uint32_t confirmMs) const {
    return active && (uint32_t)(now-startedAt)>=confirmMs;
  }
};
