#pragma once
// Shadow 2.7.16 - LIN AUTO execution protection based on *observed* ICE RPM.
// Pure, non-blocking state machine. No interaction with physical LIN buttons.
// Observe the same raw RPM ON/OFF threshold already used by Shadow's thermal
// manager: 0x0A5 raw > 100 means ICE running. The threshold is not new.
#include <stdint.h>

struct BmwIceLinGuard {
  static constexpr uint32_t QUIET_MS = 5000UL;
  bool haveRpmBaseline = false;
  bool iceRunning = false;
  bool haveIceTransition = false;
  uint32_t lastIceTransitionMs = 0;
  bool haveLastAuto = false;
  bool lastAutoSport = false;
  uint32_t lastAutoSentMs = 0;

  // A cold boot / explicit AUTO restart has no known previous transitions.
  void reset() { *this = BmwIceLinGuard(); }

  // Called every control tick (even with LOW_SOC, ECO or AUTO disabled), so
  // actual ICE transitions are observed independently of decision/output.
  // Lost RPM data must never create artificial ICE transitions.
  void observe(bool awake, bool rpmValid, uint16_t rpmRaw, uint32_t now) {
    if (!awake) {
      haveRpmBaseline = false;
      haveIceTransition = false;
      return;
    }
    if (!rpmValid) return;
    const bool running = rpmRaw > 100U;
    if (!haveRpmBaseline) {
      iceRunning = running;
      haveRpmBaseline = true;
      return;
    }
    if (running != iceRunning) {
      iceRunning = running;
      haveIceTransition = true;
      lastIceTransitionMs = now;
    }
  }

  // Only actual completed automatic LIN08 presses count; not a mere decision,
  // not an incomplete/aborted press, and not a manual driver/MQTT action.
  void sentAuto(bool sport, uint32_t now) {
    haveLastAuto = true;
    lastAutoSport = sport;
    lastAutoSentMs = now;
  }

  // Conservatively allow only an *automatic* new injection after ICE has been
  // in its most recently observed state for five seconds. Prevent a different
  // automatic mode press within five seconds of the last completed auto press.
  bool waitForIce(uint32_t now) const {
    return haveIceTransition && (uint32_t)(now - lastIceTransitionMs) < QUIET_MS;
  }
  bool waitForOppositeAuto(bool sport, uint32_t now) const {
    return haveLastAuto && lastAutoSport != sport &&
           (uint32_t)(now - lastAutoSentMs) < QUIET_MS;
  }
};
