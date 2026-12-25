#pragma once
// Shadow 2.7.19: PASIVE, ESTIMATED classification of HV charge while moving.
// RPM==0 -> recovery; RPM>0 + measured deceleration -> recovery;
// RPM>0 + no measured deceleration -> ICE-generated (estimate).
// Missing valid speed/RPM/trend -> unknown, never invented as ICE.
// This classification never controls LIN, traction or battery operation.
#include <stdint.h>
#include <math.h>

enum BmwHvChargeSource : uint8_t {
  BMW_HV_RECOVERY = 0, BMW_HV_ICE_GENERATED = 1, BMW_HV_UNKNOWN = 2
};

struct BmwHvDecelObserver {
  struct Sample {uint32_t ms; float speed;};
  static constexpr uint8_t CAP = 12;
  Sample samples[CAP] = {};
  uint8_t head = 0, count = 0;
  void reset() { head = 0; count = 0; }
  void observe(uint32_t now, bool valid, float speed) {
    if (!valid || !isfinite(speed) || speed < 0.0f) { reset(); return; }
    if (count) {
      const uint8_t last = (head + CAP - 1) % CAP;
      const uint32_t dt = now - samples[last].ms;
      if (dt < 200U) return;
      if (dt > 1500U) reset();
    }
    samples[head] = {now,speed};
    head = (head + 1) % CAP;
    if (count < CAP) ++count;
  }
  // Return whether there is a sufficiently recent history to classify
  // acceleration/deceleration without treating CAN jitter as real braking.
  bool decreasing(uint32_t now, float speed, bool &known) const {
    known = false;
    if (count < 3 || !isfinite(speed)) return false;
    const uint8_t newest = (head + CAP - 1) % CAP;
    if ((uint32_t)(now - samples[newest].ms) > 550U) return false;
    for (uint8_t back = 1; back < count; ++back) {
      const uint8_t idx = (head + CAP - 1 - back) % CAP;
      const uint32_t age = now - samples[idx].ms;
      if (age >= 900U && age <= 1800U) {
        known = true;
        return samples[idx].speed - speed >= 0.35f;
      }
      if (age > 1800U) break;
    }
    return false;
  }
};

static inline BmwHvChargeSource bmwHvSource(bool rpmFresh, float rpm,
                                            bool trendKnown, bool speedDecreasing) {
  if (!rpmFresh || !isfinite(rpm) || rpm < 0.0f) return BMW_HV_UNKNOWN;
  if (rpm == 0.0f) return BMW_HV_RECOVERY;
  if (!trendKnown) return BMW_HV_UNKNOWN;
  return speedDecreasing ? BMW_HV_RECOVERY : BMW_HV_ICE_GENERATED;
}

// 2.7.23: Follow the SIGN of the experimental gearbox torque all the way
// to zero, instead of leaving an arbitrary +/-8 Nm dead zone.
// At EXACTLY 0 Nm, keep the previous nonzero side of the torque trace.
// The remembered side is RAM-only and reset with each daily cycle and ICE OFF.
// No effect on vehicle commands, LIN, OTA, or the Vale test.
static inline void bmwRememberTorqueSide(int8_t &side,
                                          bool rpmFresh, float rpm,
                                          bool torqueFresh, float torqueNm) {
  if (!rpmFresh || !isfinite(rpm) || rpm <= 0.0f) {
    side = 0;
    return;
  }
  if (!torqueFresh || !isfinite(torqueNm) || fabsf(torqueNm) > 1100.0f)
    return;
  if (torqueNm < 0.0f) side = -1;
  else if (torqueNm > 0.0f) side = 1;
}

// If the experimental torque is fresh and ICE ON:
//   T < 0 -> probable recovery; T > 0 -> probable ICE charge;
//   T == 0 -> follow the last observed nonzero torque sign.
// For a zero torque with no sign history or a missing torque signal,
// fall back to the earlier speed trend method (not to arbitrary ICE).
// ICE OFF + HV charge in motion is treated as recovery as before.
static inline BmwHvChargeSource bmwHvSourceWithTorque(
    bool rpmFresh, float rpm, bool torqueFresh, float torqueNm,
    bool trendKnown, bool speedDecreasing, int8_t lastTorqueSide = 0) {
  if (!rpmFresh || !isfinite(rpm) || rpm < 0.0f) return BMW_HV_UNKNOWN;
  if (rpm == 0.0f) return BMW_HV_RECOVERY;
  if (torqueFresh && isfinite(torqueNm) && fabsf(torqueNm) <= 1100.0f) {
    if (torqueNm < 0.0f) return BMW_HV_RECOVERY;
    if (torqueNm > 0.0f) return BMW_HV_ICE_GENERATED;
    if (lastTorqueSide < 0) return BMW_HV_RECOVERY;
    if (lastTorqueSide > 0) return BMW_HV_ICE_GENERATED;
  }
  return bmwHvSource(rpmFresh, rpm, trendKnown, speedDecreasing);
}
