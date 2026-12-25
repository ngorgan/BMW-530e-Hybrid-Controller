#pragma once
// Shadow 2.7.15 - normal SPORT cap coupled to launch, temperature and SOC.
// Pure host-testable maths. Never changes the physical BMW button mapping.
#include <math.h>
#include "BMW_LaunchStrategy.h"

struct BmwSportThreshold {
  static constexpr float WARM_NORMAL_MAX_KMH = 35.0f;
  static constexpr float COOL_NORMAL_MAX_KMH = 32.0f;
  static constexpr float DEFICIT_FULL_POINTS = 5.0f;
  static constexpr float SURPLUS_FULL_POINTS = 5.0f;
  static constexpr float WARM_ON_PLAN_KMH = 25.0f;
  static constexpr float COOL_ON_PLAN_KMH = 22.0f;

  static float normalCapKmh(float eSoc, bool ambientValid, float ambientC) {
    // Unknown/invalid outdoor temperature: conservative 32 km/h band.
    const bool warm = ambientValid && isfinite(ambientC) && ambientC > 10.0f;
    const float maximum = warm ? WARM_NORMAL_MAX_KMH : COOL_NORMAL_MAX_KMH;
    const float onPlan = warm ? WARM_ON_PLAN_KMH : COOL_ON_PLAN_KMH;
    const float launch = BmwLaunchStrategy::speedKmh(eSoc, ambientValid, ambientC);
    if (!isfinite(eSoc)) return fminf(maximum, onPlan);
    if (eSoc <= -DEFICIT_FULL_POINTS) return fminf(launch, maximum);
    if (eSoc < 0.0f) {
      // Deficit -5..0 pp: from the launch threshold (17 km/h at +4 C)
      // smoothly to 22/25 km/h near the SOC target.
      const float fraction = (eSoc + DEFICIT_FULL_POINTS) / DEFICIT_FULL_POINTS;
      return fminf(maximum, launch + (onPlan - launch) * fraction);
    }
    if (eSoc < SURPLUS_FULL_POINTS) {
      // Genuine surplus unlocks the upper 32/35 km/h cap progressively.
      return onPlan + (maximum - onPlan) * (eSoc / SURPLUS_FULL_POINTS);
    }
    return maximum;
  }
};
