#pragma once
// Shadow 2.7.13: deficit protection plus absolute SOC/ambient speed ceiling.
// Independent of Arduino for deterministic host testing.
#include <math.h>
struct BmwSocReserve {
  static constexpr float DEFICIT_START_PERCENT = 5.0f;
  static constexpr float DEFICIT_FULL_PERCENT = 10.0f;
  static constexpr float MIN_SPORT_KMH = 25.0f;
  static constexpr float MAX_SPORT_KMH = 60.0f;
  static float maxSportKmh(float eSoc) {
    if(!isfinite(eSoc)) return MIN_SPORT_KMH;
    const float deficit = -eSoc;
    if(deficit <= DEFICIT_START_PERCENT) return MAX_SPORT_KMH;
    if(deficit >= DEFICIT_FULL_PERCENT) return MIN_SPORT_KMH;
    const float fraction = (deficit-DEFICIT_START_PERCENT) /
                            (DEFICIT_FULL_PERCENT-DEFICIT_START_PERCENT);
    return MAX_SPORT_KMH-(MAX_SPORT_KMH-MIN_SPORT_KMH)*fraction;
  }
  // Ceiling for ordinary SPORT threshold, including any HV-demand bonus.
  // No high-speed EV simply because a 100+ km day puts target near 10%.
  // Temperatures are OUTSIDE air (CAN 0x2CA), a conservative proxy, not
  // a battery-cell capacity estimate. Smooth transition across 0..15 C.
  // The special, verified downhill energy latch is exempted in caller.
  static float absoluteSportCapKmh(float soc, bool ambientValid,
                                    float ambientC) {
    if (!isfinite(soc)) return MIN_SPORT_KMH;
    soc = fminf(100.0f, fmaxf(0.0f, soc));
    float mildCap;
    if (soc <= 15.0f) mildCap = 30.0f;
    else if (soc <= 30.0f) mildCap = 30.0f +
        (soc-15.0f)*5.0f/15.0f;
    else if (soc <= 60.0f) mildCap = 35.0f +
        (soc-30.0f)*10.0f/30.0f;
    else mildCap = 45.0f;

    float coldCap;
    if (soc <= 15.0f) coldCap = 27.0f;
    else if (soc <= 30.0f) coldCap = 27.0f +
        (soc-15.0f)*7.0f/15.0f;
    else coldCap = 35.0f; // 35 km/h even with ample SOC in cold weather

    if (!ambientValid || !isfinite(ambientC)) return mildCap;
    const float coldWeight = ambientC <= 0.0f ? 1.0f :
        ambientC >= 15.0f ? 0.0f : (15.0f-ambientC)/15.0f;
    return mildCap+(coldCap-mildCap)*coldWeight;
  }
  static bool allowDemandBonus(float eSoc) {
    // At any SOC deficit the +0..60 km/h HV demand bonus is suppressed.
    // An independently verified EV-only downhill economy latch is separate.
    return isfinite(eSoc) && eSoc >= 0.0f;
  }
};
