#pragma once
// 2.7.12 - passive 5-second speed-decline observer, no Arduino dependencies.
// It does not issue mode changes. An existing EV threshold is still required.
#include <stdint.h>
#include <math.h>

struct BmwSpeedTrend {
  static constexpr uint8_t CAPACITY = 24;
  static constexpr uint32_t SAMPLE_PERIOD_MS = 500;
  struct Sample { uint32_t ms; float kmh; };
  Sample samples[CAPACITY]{};
  uint8_t head = 0;
  uint8_t count = 0;

  void reset() { head = count = 0; }
  void observe(uint32_t now, float speedKmh, bool valid) {
    if (!valid || !isfinite(speedKmh) || speedKmh < 0.0f) {
      reset(); return;
    }
    if (count) {
      const uint8_t last = (head + CAPACITY - 1) % CAPACITY;
      const uint32_t interval = (uint32_t)(now - samples[last].ms);
      if (interval < SAMPLE_PERIOD_MS) return;
      // Do not bridge CAN silences or disconnected driving sessions.
      if (interval > 1200UL) reset();
    }
    samples[head] = {now, speedKmh};
    head = (head + 1) % CAPACITY;
    if (count < CAPACITY) ++count;
  }
  bool decliningFor5s(uint32_t now) const {
    if (count < 9) return false;
    const uint8_t newest = (head + CAPACITY - 1) % CAPACITY;
    if ((uint32_t)(now - samples[newest].ms) > 800UL) return false;
    // Choose the most recent sample at least 5 s in the past (normally
    // 5.0..5.5 s old, with 500 ms passive sampling).
    int firstIndex = -1;
    for (uint8_t back = 0; back < count; ++back) {
      const uint8_t idx = (head + CAPACITY - 1 - back) % CAPACITY;
      const uint32_t age = (uint32_t)(now - samples[idx].ms);
      if (age >= 5000UL) {
        if (age > 5800UL) return false;
        firstIndex = idx;
        break;
      }
    }
    if (firstIndex < 0) return false;
    const float firstSpeed = samples[firstIndex].kmh;
    const float lastSpeed = samples[newest].kmh;
    // A slight fall or CAN quantization is insufficient. The five-second
    // trend must be genuinely downward; minor <=1.5 km/h bumps are tolerated.
    if (firstSpeed - lastSpeed < 1.5f) return false;
    uint8_t idx = (uint8_t)firstIndex;
    unsigned steps = 0;
    while (idx != newest) {
      const uint8_t next = (idx + 1) % CAPACITY;
      if ((uint32_t)(samples[next].ms - samples[idx].ms) > 1200UL)
        return false;
      if (samples[next].kmh - samples[idx].kmh > 1.5f)
        return false; // real renewed acceleration cancels preconfirmation
      idx = next;
      if (++steps > CAPACITY) return false;
    }
    return steps >= 8;
  }
};
