#pragma once
#include <stdint.h>
#include <stddef.h>
#include <math.h>

// A stop is not evidence of slow traffic. Preserve actual pre-stop context,
// but release it as soon as 15 new 1-Hz moving observations are available.
struct BmwStopRecovery {
  bool captured = false;
  bool recovering = false;
  int state = 0;
  float cTraffic = 0.0f;
  float jamScore = 0.0f;

  void reset() {
    captured = recovering = false;
    state = 0;
    cTraffic = jamScore = 0.0f;
  }
  void capture(int preStopState, float correction, float score) {
    captured = true;
    state = preStopState;
    cTraffic = correction;
    jamScore = score;
  }
  void beginAfterLongStop() { recovering = captured; }
  bool shouldKeepPrevious(uint16_t movingSeconds) {
    if (!recovering) return false;
    if (movingSeconds < 15) return true;
    recovering = false;
    return false;
  }
};

struct BmwMovingHvResult {
  float averageDischargeKw = 0.0f;
  float highDrawSeconds = 0.0f;
  uint32_t movingSpanMs = 0;
  uint16_t count = 0;
};

// Only NEW moving observations after the most recent standstill. It returns
// 'not enough evidence' rather than granting a false free-power bonus. This
// quality check does not defer the underlying speed/SOC traffic decision.
inline bool bmwMovingHvWindow(uint32_t now,
                              const float* powerKw,
                              const uint32_t* stampsMs,
                              const bool* moving,
                              uint16_t capacity,
                              uint16_t head,
                              uint16_t count,
                              uint32_t lastStandstillMs,
                              uint32_t lookbackMs,
                              float highPowerThresholdKw,
                              BmwMovingHvResult &out) {
  out = BmwMovingHvResult();
  if (count == 0 || capacity == 0 || count > capacity) return false;
  uint16_t oldest = (head + capacity - count) % capacity;
  uint32_t first = 0, last = 0;
  float sum = 0.0f;
  uint16_t highCount = 0;
  for (uint16_t i = 0; i < count; ++i) {
    uint16_t idx = (oldest + i) % capacity;
    uint32_t ts = stampsMs[idx];
    if ((uint32_t)(now - ts) > lookbackMs || !moving[idx] ||
        !isfinite(powerKw[idx])) continue;
    if (lastStandstillMs && (int32_t)(ts - lastStandstillMs) <= 0) continue;
    if (!out.count) first = ts;
    last = ts;
    const float discharge = powerKw[idx] > 0.0f ? powerKw[idx] : 0.0f;
    sum += discharge;
    if (discharge > highPowerThresholdKw) ++highCount;
    ++out.count;
  }
  if (out.count < 15) return false;
  out.movingSpanMs = last - first;
  // 3 s of active motion minimum, and still receiving fresh power data.
  if (out.movingSpanMs < 3000UL || (uint32_t)(now-last) > 800UL) return false;
  out.averageDischargeKw = sum / out.count;
  // Same time-normalized estimate as the original 10 s HV adapter: sampling
  // need not be exactly 10 Hz for this result to be meaningful.
  out.highDrawSeconds = (float)highCount / out.count *
                        (out.movingSpanMs / 1000.0f);
  return true;
}
