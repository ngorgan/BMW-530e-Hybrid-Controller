// BMW Shadow NET2: status on the REAL BOM LED: Kingbright APT2012SGC.
// Single-colour green LED on GPIO23 with the BOM's 1.5 kOhm series resistor.
// Blink-code only, NO RGB colour assumptions for the final custom PCB.
// Runs in its own low-priority task; CAN/LIN algorithm is not modified.
#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// 0 = custom PCB: GPIO23 -> series resistor -> APT2012SGC -> GND.
// 1 = BENCH ONLY: emulate the SAME green blink patterns using the
//     addressable RGB LED already present on ESP32-C6-DevKitC-1 (GPIO8).
//     This does NOT imply that the final PCB has an RGB LED.
#define BMW_LED_DEVKIT_RGB_TEST 0

// Change to true only if the PCB is wired 3V3 -> resistor -> LED -> GPIO23.
static constexpr bool BMW_LED_ACTIVE_LOW = false;
static constexpr uint8_t BMW_LED_PIN = 23;

#if BMW_LED_DEVKIT_RGB_TEST
#include <esp32-hal-rgb-led.h>
#endif

static volatile bool bmwLogWarning = false;     // future: real log storage
static volatile bool bmwRemoteReady = false;    // future: signed remote OTA
static volatile uint32_t bmwLastLinFrameMs = 0; // only genuine LIN frames
static bool bmwLedStarted = false;

static void bmwLedNoteLinFrame() { bmwLastLinFrameMs = millis(); }
static void bmwLedSetLogWarning(bool warning) { bmwLogWarning = warning; }
static void bmwLedSetRemoteReady(bool ready) { bmwRemoteReady = ready; }

static const char* bmwLedStatusName() {
  if (otaUploadInProgress) return "OTA local: clipire rapida";
  if (otaPendingVerify) return "Firmware neconfirmat: 3 clipiri";
  if (bmwLogWarning) return "Problema log: 4 clipiri";
  if (bmwRemoteReady) return "Firmware descarcat: 2 clipiri lungi";
  if (netMqttConnected) return "MQTT conectat: aprins (pauze scurte CAN/LIN)";
  if (WiFi.status() == WL_CONNECTED) return "Wi-Fi fara MQTT: 2 clipiri";
  return "Wi-Fi absent: 1 clipire";
}

static inline bool bmwLedPulse(uint32_t phase, uint32_t at, uint32_t len) {
  return phase >= at && phase < at + len;
}

static void bmwLedOutput(bool on) {
#if BMW_LED_DEVKIT_RGB_TEST
  // Green only; bench test of the mono-LED patterns on DevKitC-1.
  rgbLedWrite(8, 0, on ? 12 : 0, 0);
#else
  digitalWrite(BMW_LED_PIN, (on != BMW_LED_ACTIVE_LOW) ? HIGH : LOW);
#endif
}

static void bmwStatusLedTask(void*) {
#if !BMW_LED_DEVKIT_RGB_TEST
  // Set output latch before switching the GPIO to OUTPUT (avoid glitch).
  digitalWrite(BMW_LED_PIN, BMW_LED_ACTIVE_LOW ? HIGH : LOW);
  pinMode(BMW_LED_PIN, OUTPUT);
#endif
  const uint32_t start = millis();
  bool previous = false;
  for (;;) {
    const uint32_t now = millis();
    const uint32_t phase2 = now % 2000UL;
    const uint32_t phase3 = now % 3000UL;
    const uint32_t phase4 = now % 4000UL;
    const uint32_t phase5 = now % 5000UL;
    bool on = false;

    if ((uint32_t)(now - start) < 900UL) {
      // Firmware alive as soon as this task starts. A software-controlled
      // indicator cannot guarantee illumination while the CPU is reset/off.
      on = true;
    } else if (otaUploadInProgress) {
      on = (now % 250UL) < 125UL;
    } else if (otaPendingVerify) {
      // Three SHORT green flashes every 3 seconds.
      on = bmwLedPulse(phase3, 0, 110) ||
           bmwLedPulse(phase3, 220, 110) ||
           bmwLedPulse(phase3, 440, 110);
    } else if (bmwLogWarning) {
      // Four SHORT green flashes every 3 seconds (future feature).
      on = bmwLedPulse(phase3, 0, 100) ||
           bmwLedPulse(phase3, 200, 100) ||
           bmwLedPulse(phase3, 400, 100) ||
           bmwLedPulse(phase3, 600, 100);
    } else if (bmwRemoteReady) {
      // Two LONG green flashes every 4 seconds (future feature).
      on = bmwLedPulse(phase4, 0, 500) ||
           bmwLedPulse(phase4, 850, 500);
    } else if (netMqttConnected) {
      // Connected to server: normally steady ON.
      on = true;
      // CAN: one brief DARK pause in the first time slot every 5 seconds.
      // LIN: two DARK pauses in a separate time slot.
      const bool canRecent = lastAnyCanRx != 0 &&
         (uint32_t)(now - lastAnyCanRx) < 2000UL;
      const bool linRecent = bmwLastLinFrameMs != 0 &&
         (uint32_t)(now - bmwLastLinFrameMs) < 2000UL;
      if (canRecent && bmwLedPulse(phase5, 1100, 140)) on = false;
      if (linRecent && (bmwLedPulse(phase5, 3000, 140) ||
                        bmwLedPulse(phase5, 3270, 140))) on = false;
    } else if (WiFi.status() == WL_CONNECTED) {
      // Wi-Fi OK, MQTT disconnected: two short flashes / 2 s.
      on = bmwLedPulse(phase2, 0, 130) ||
           bmwLedPulse(phase2, 300, 130);
    } else {
      // Hotspot not found: one short flash / 2 s.
      on = bmwLedPulse(phase2, 0, 150);
    }

    if (on != previous) {
      bmwLedOutput(on);
      previous = on;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

static void startBmwStatusLed() {
  if (bmwLedStarted) return;
  bmwLedStarted = true;
  if (xTaskCreate(bmwStatusLedTask, "bmw_led", 3072, nullptr, 1, nullptr)
      != pdPASS) {
    bmwLedStarted = false;
    Serial.println("LED verde: task not started (low memory)");
  }
}
