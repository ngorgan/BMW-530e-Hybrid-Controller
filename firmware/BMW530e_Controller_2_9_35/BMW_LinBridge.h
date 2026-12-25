#pragma once
// BMW 530e Shadow LIN2 AUTO PROXY (active by default between the car and panel)
// Scop: forward de tranzitii ale stratului fizic LIN, bidirectional,
// intre doua TLIN1029A-Q1 fara a inventa PID, baud sau payload.
// Nu este un gateway LIN validat; latenta ISR/propagare poate corupe cadre.
// Pentru CAN, MQTT, OTA si jurnalizarea LIN_CAR se pastreaza codul original.
// IMPORTANT: NU lega LIN_CAR cu LIN_PANEL in timp ce ambele sunt pe masina.
// Interventia LIN3 foloseste slotul PANEL->CAR PID 0x08. LIN2 AUTO e independent de CAN.

#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_err.h>
#include <freertos/task.h>

// Header loaded AFTER BMW_LinStudio.h, so LIN1_PIN_* constants are defined.
static constexpr int LIN2_PIN_RX_PANEL = 20;

// Owner of current dominant pulse. We forward dominant/recessive edges
// while suppressing receiver echo on destination segment.
// Car and Panel must be independent buses electrically.
// LIN3 must gate ONLY the PANEL->CAR answer during virtual PID 0x08.
// CAR->PANEL carries the master's headers continuously. The sole exception
// on CAR RX is the echo of Shadow's OWN UART TX, which must not go to PANEL.
static volatile bool lin3SuppressForward = false;
static bool IRAM_ATTR lin08IsOwnCarTxEcho();
static volatile uint32_t lin2CarDuringGate = 0;
static volatile uint32_t lin2OwnEchoIgnored = 0;
static volatile uint32_t lin2PanelReplyMasked = 0;

static volatile uint8_t lin2LastBreakMaster = 0; // 1=CAR, 2=PANEL, 0=unknown
static volatile uint32_t lin2LastBreakUs = 0;
static volatile uint32_t lin2CarDominantStarted = 0;
static volatile uint32_t lin2PanelDominantStarted = 0;
static volatile uint32_t lin2PanelToCarAtBreak = 0;
static volatile uint8_t lin2Owner = 0;   // 0=idle, 1=CAR, 2=PANEL
static volatile bool lin2Active = false;
static bool lin2Ready = false;
static volatile uint32_t lin2CarEdges = 0;
static volatile uint32_t lin2PanelEdges = 0;
static volatile uint32_t lin2CarToPanel = 0;
static volatile uint32_t lin2PanelToCar = 0;
static volatile uint32_t lin2ForcedReleases = 0;
static uint32_t lin2LastTickMs = 0;
static uint8_t lin2LowCount = 0;
// LIN2 is permanently AUTO when installed inline; startup must never depend
// on a user pressing an HTTP button. Re-arm after a busy line or LIN3 fault.
static volatile uint32_t lin2AutoActivations = 0;
static volatile uint32_t lin2AutoIdleWaits = 0;
static volatile uint32_t lin2AutoTryCount = 0;
static uint32_t lin2AutoLastTryMs = 0;
static constexpr uint32_t LIN2_AUTO_RETRY_MS = 3;

// LIN3 FASTGATE: decision made on the RX_CAR physical edges *during the
// PID byte*, before the PANEL slave is allowed to begin its response.
// The CAR master header is still transparently forwarded to PANEL.
// A strict BREAK -> 0x55 -> 0x49 matcher monitors PANEL state continuously.
// Only an explicitly armed stationary request can mask PANEL->CAR.
static volatile bool lin2OverrideArmed = false;
static volatile bool lin2OverrideBusy = false;
static volatile uint32_t lin2OverrideDeadlineUs = 0;
static volatile uint32_t lin2OverridePidStopRiseUs = 0;
// LIN3 schedules TX with a hardware GPTimer, not a FreeRTOS task.
static bool IRAM_ATTR lin3ArmFromIsr(uint32_t stopRiseUs);
static void IRAM_ATTR lin3BeginPanelFrame(uint32_t pidStopRiseUs);
static void IRAM_ATTR lin3PanelRxEdge(uint32_t nowUs, int level);
static bool IRAM_ATTR lin3PanelCaptureIsActive();
// LIN 0x08 is a distinct physical PANEL response (0x49 is CAR->PANEL).
static void IRAM_ATTR lin08OnCarEdge(int level,uint32_t now,bool breakEnded);
static void IRAM_ATTR lin08OnPanelEdge(uint32_t now,int level);
static volatile uint32_t lin2FastSyncMatches = 0;
static volatile uint32_t lin2FastPid49Matches = 0;
static volatile uint32_t lin2FastRejects = 0;
static volatile uint32_t lin2FastMissed = 0;
static volatile uint8_t lin2FastPhase = 0; // 0 idle, 1 wait SYNC start, 2 SYNC edges, 3 wait PID start, 4 PID edges
static volatile uint8_t lin2FastEdge = 0;
static volatile uint32_t lin2FastCharStartUs = 0;
static volatile uint32_t lin2FastPrevUs = 0;

// Edge offsets in microseconds, computed for 19200 bit/s, and the expected
// level AFTER each edge. 0x55 toggles at every bit boundary; PID 0x49 has
// fewer transitions. Last rising edge is beginning of PID stop bit.
static void IRAM_ATTR lin2FastOnCarEdge(int level, uint32_t nowUs, bool breakEnded) {
  if (breakEnded) {
    // Trace every valid CAR header, also when virtual injection is not armed.
    // This lets LIN3 learn the physical PANEL state without altering forwarding.
    lin2FastPhase = (lin2Active && !lin2OverrideBusy) ? 1 : 0;
    lin2FastPrevUs = nowUs;
    lin2FastEdge = 0;
    return;
  }
  if (!lin2FastPhase || lin2OverrideBusy) return;
  if (lin2OverrideArmed && (int32_t)(nowUs - lin2OverrideDeadlineUs) >= 0) {
    lin2OverrideArmed=false;  // monitoring must continue
  }
  if (lin2FastPhase == 1 || lin2FastPhase == 3) {
    const uint32_t gap = nowUs - lin2FastPrevUs;
    if (!level && gap >= 30 && gap <= 1350) {
      lin2FastCharStartUs=nowUs;
      lin2FastEdge=0;
      lin2FastPhase = (lin2FastPhase==1) ? 2 : 4;
    } else { lin2FastPhase=0; ++lin2FastRejects; }
    return;
  }
  uint16_t expect;
  uint8_t expectLevel;
  if (lin2FastPhase==2) {
    // Edges 1..9 of SYNC=0x55: t=52,104,...,469 us.
    expect = (uint16_t)(((uint32_t)(lin2FastEdge + 1)*1000000UL + 9600U)/19200U);
    expectLevel = ((lin2FastEdge + 1) & 1) ? 1 : 0;
  } else {
    static DRAM_ATTR const volatile uint16_t pidTimes[7]={52,104,208,260,365,417,469};
    static DRAM_ATTR const volatile uint8_t pidLevels[7]={1,0,1,0,1,0,1};
    if (lin2FastEdge>=7) {lin2FastPhase=0;return;}
    expect=pidTimes[lin2FastEdge];
    expectLevel=pidLevels[lin2FastEdge];
  }
  const int32_t error = (int32_t)(nowUs - lin2FastCharStartUs) - (int32_t)expect;
  if (level != expectLevel || error < -20 || error > 20) {
    lin2FastPhase=0; ++lin2FastRejects; return;
  }
  ++lin2FastEdge;
  if (lin2FastPhase==2 && lin2FastEdge==9) {
    ++lin2FastSyncMatches;
    lin2FastPhase=3; lin2FastPrevUs=nowUs;
  } else if (lin2FastPhase==4 && lin2FastEdge==7) {
    lin2FastPhase=0;
    ++lin2FastPid49Matches;
    // The PID stop bit has just STARTED. A full bit (~52 us) remains
    // before PANEL can legally begin its response. Reject if already busy.
    // Do not sample RX_PANEL immediately after driving TX_PANEL recessive:
    // TLIN transceiver propagation can leave RXD LOW during the transition.
    // The current CAR STOP edge is earlier than any legal PANEL response.
    if (lin2Owner != 0 || !lin2Active) {
      ++lin2FastMissed; return;
    }
    // Independently capture the physical PANEL response, even during a virtual
    // frame. This preserves priority for actual button changes.
    lin3BeginPanelFrame(nowUs);
    if (lin2OverrideArmed) {
      // Suppression must be granted before PANEL can answer. Never jam CAR.
      if (lin3ArmFromIsr(nowUs)) {
        lin2OverrideArmed=false;
        lin2OverrideBusy=true;
        lin2OverridePidStopRiseUs=nowUs;
        lin3SuppressForward=true;
      } else {
        ++lin2FastMissed;
      }
    }
  }
}



// In interrupt: do the bare minimum and never print, allocate memory,
// publish MQTT or parse frames. Input level is RXD (LOW = dominant).
static void IRAM_ATTR lin2OnCarEdge(void* arg) {
  const uint32_t measureEdgeAt=(uint32_t)esp_timer_get_time();
  linMeterOnEdge(true,measureEdgeAt);
  const int level = linIramRead(LIN1_PIN_RX_CAR);
  linTraceEdgeIsr(0,level); // Passive capture before physical bridge processing.
  if (!lin2Active) return;
  // The CAR transceiver hears our own virtual UART answer. Do NOT forward
  // this local echo back to the physical PANEL, which is answering separately.
  // This test is based on UART TX activity, not the general PANEL mask flag.
  if (lin08IsOwnCarTxEcho()) { ++lin2OwnEchoIgnored; return; }
  // Master -> PANEL must NEVER be muted by lin3SuppressForward. Otherwise
  // the real panel stops seeing PID headers and its alive counter drifts.
  if (lin3SuppressForward) ++lin2CarDuringGate;
  ++lin2CarEdges;
  if (!level) {
    if (lin2Owner == 0) {
      lin2Owner = 1;               // ownership before driving the other bus
      lin2CarDominantStarted = (uint32_t)esp_timer_get_time();
      linIramWrite(LIN1_PIN_TX_PANEL,0);
      linMeterOnForward(measureEdgeAt);
      ++lin2CarToPanel;
      lin2FastOnCarEdge(level, lin2CarDominantStarted, false);
      lin08OnCarEdge(level,lin2CarDominantStarted,false);
    }
  } else if (lin2Owner == 1) {
    const uint32_t t = (uint32_t)esp_timer_get_time();
    const uint32_t duration = t-lin2CarDominantStarted;
    const bool breakEnded = duration >= 550 && duration <= 3000;
    if (breakEnded) {lin2LastBreakMaster = 1; lin2LastBreakUs = t; lin2PanelToCarAtBreak = lin2PanelToCar;linMeterOnCarBreak(t);}
    linIramWrite(LIN1_PIN_TX_PANEL,1);
    linMeterOnForward(measureEdgeAt);
    lin2Owner = 0;
    lin2FastOnCarEdge(level, t, breakEnded);
    lin08OnCarEdge(level,t,breakEnded);
  }
}

static void IRAM_ATTR lin2OnPanelEdge(void* arg) {
  const uint32_t measureEdgeAt=(uint32_t)esp_timer_get_time();
  linMeterOnEdge(false,measureEdgeAt);
  const int level = linIramRead(LIN2_PIN_RX_PANEL);
  linTraceEdgeIsr(1,level); // Capture physical PANEL, even during bridge suppression.
  lin08OnPanelEdge((uint32_t)esp_timer_get_time(),level);
  if (!lin2Active) return;
  ++lin2PanelEdges;
  // Keep forwarding latency for physical buttons as low as possible.
  // During virtual replacement only timestamp the separate PANEL bus.
  if (lin3SuppressForward) {
    ++lin2PanelReplyMasked;
    if (lin3PanelCaptureIsActive()) lin3PanelRxEdge((uint32_t)esp_timer_get_time(), level);
    return; // Only PANEL -> CAR is masked for a virtual 0x08 reply.
  }
  if (!level) {
    if (lin2Owner == 0) {
      lin2Owner = 2;
      lin2PanelDominantStarted = (uint32_t)esp_timer_get_time();
      linIramWrite(LIN1_PIN_TX_CAR,0);
      linMeterOnForward(measureEdgeAt);
      ++lin2PanelToCar;
    }
  } else if (lin2Owner == 2) {
    const uint32_t t = (uint32_t)esp_timer_get_time();
    const uint32_t duration = t-lin2PanelDominantStarted;
    if (duration >= 550 && duration <= 3000) {lin2LastBreakMaster = 2; lin2LastBreakUs = t;linMeterOnPanelBreak(t);}
    linIramWrite(LIN1_PIN_TX_CAR,1);
    linMeterOnForward(measureEdgeAt);
    lin2Owner = 0;
  }
  // Decode later, outside ISR; never delay the physical forwarding edges.
  if (lin3PanelCaptureIsActive()) lin3PanelRxEdge((uint32_t)esp_timer_get_time(), level);
}

static void lin2BridgeOff() {
  lin2Active = false;
  lin2OverrideArmed = false;
  lin2OverrideBusy = false;
  lin2FastPhase=0;
  lin3SuppressForward = false;
  gpio_intr_disable((gpio_num_t)LIN1_PIN_RX_CAR);
  gpio_intr_disable((gpio_num_t)LIN2_PIN_RX_PANEL);
  digitalWrite(LIN1_PIN_TX_CAR, HIGH);
  digitalWrite(LIN1_PIN_TX_PANEL, HIGH);
  lin2Owner = 0;
  // Keep transceivers in receive mode; re-enabling doesn't require a reset.
}

// Attempt once; an occupied bus is not a permanent error. In AUTO the
// periodic tick retries in milliseconds until a recessive interval occurs.
// No LIN3/CAN validation is required for forwarding original button presses.
static bool lin2BridgeOn() {
  if (!lin2Ready || lin2Active) return lin2Active;
  if (lin2OverrideBusy || lin3SuppressForward) return false;
  ++lin2AutoTryCount;
  if (gpio_get_level((gpio_num_t)LIN1_PIN_RX_CAR) == 0 ||
      gpio_get_level((gpio_num_t)LIN2_PIN_RX_PANEL) == 0) {
    ++lin2AutoIdleWaits;
    return false;
  }
  // Interrupt handlers are already installed. Ensure that old forwarding
  // ownership cannot hold either segment dominant when enabling them.
  gpio_intr_disable((gpio_num_t)LIN1_PIN_RX_CAR);
  gpio_intr_disable((gpio_num_t)LIN2_PIN_RX_PANEL);
  gpio_set_level((gpio_num_t)LIN1_PIN_TX_CAR, 1);
  gpio_set_level((gpio_num_t)LIN1_PIN_TX_PANEL, 1);
  lin2Owner = 0;
  lin2FastPhase = 0;
  lin2Active = true;
  gpio_intr_enable((gpio_num_t)LIN1_PIN_RX_CAR);
  gpio_intr_enable((gpio_num_t)LIN2_PIN_RX_PANEL);
  ++lin2AutoActivations;
  return true;
}

static void lin2BridgeSetup() {
  lin2BridgeOff();
  if (!lin1PortReady) {
    Serial.println("LIN2: LIN_CAR UART unavailable; proxy OFF");
    return;
  }
  // TXD must be HIGH before EN goes HIGH; avoid unwanted dominant pulse.
  digitalWrite(LIN1_PIN_TX_PANEL, HIGH);
  pinMode(LIN1_PIN_TX_PANEL, OUTPUT);
  pinMode(LIN2_PIN_RX_PANEL, INPUT_PULLUP);
  digitalWrite(LIN1_PIN_EN_PANEL, HIGH);
  delayMicroseconds(100); // transceiver mode transition
  // Do not accept an unknown existing service, which could be non-IRAM.
  // On mismatch retain the known 2.8.7 behavior, visibly flagged in telemetry.
  const bool sdkOk=linIramSdkAddressesOk();
  esp_err_t e = gpio_install_isr_service(sdkOk ? (ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL1) : 0);
  const bool installedHere=(e==ESP_OK);
  if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {
    Serial.printf("LIN2: gpio_install_isr_service FAIL %d\n", (int)e);
    digitalWrite(LIN1_PIN_EN_PANEL, LOW);
    return;
  }
  e = gpio_set_intr_type((gpio_num_t)LIN1_PIN_RX_CAR, GPIO_INTR_ANYEDGE);
  if (e == ESP_OK) e = gpio_set_intr_type((gpio_num_t)LIN2_PIN_RX_PANEL, GPIO_INTR_ANYEDGE);
  if (e == ESP_OK) e = gpio_isr_handler_add((gpio_num_t)LIN1_PIN_RX_CAR, lin2OnCarEdge, nullptr);
  if (e == ESP_OK) e = gpio_isr_handler_add((gpio_num_t)LIN2_PIN_RX_PANEL, lin2OnPanelEdge, nullptr);
  if (e != ESP_OK) {
    Serial.printf("LIN2: gpio ISR setup FAIL %d\n", (int)e);
    digitalWrite(LIN1_PIN_EN_PANEL, LOW);
    return;
  }
  linIramServiceActive = sdkOk && installedHere;
  lin2Ready = true;
  // Start at boot. If we caught a dominant LIN bit, lin2BridgeTick()
  // retries automatically; the driver never needs to push ACTIVATE.
  lin2BridgeOn();
  Serial.printf("LIN2 AUTO: IRAM GPIO service=%u, SDK address check=%u\n", (unsigned)linIramServiceActive, (unsigned)sdkOk);
}

static void lin2BridgeTick() {
  // Restart bridge automatically after busy power-on and after LIN3 faults.
  // Never cut across a virtual response still occupying the output.
  if (!lin2Active) {
    const uint32_t now = millis();
    if (lin2Ready && !lin2OverrideBusy && !lin3SuppressForward &&
        (uint32_t)(now - lin2AutoLastTryMs) >= LIN2_AUTO_RETRY_MS) {
      lin2AutoLastTryMs = now;
      lin2BridgeOn();
    }
    return;
  }
  if (lin3SuppressForward) return;
  const uint32_t now = millis();
  if (now == lin2LastTickMs) return;
  lin2LastTickMs = now;
  // A genuine LIN dominant low lasts much less than a few ms at 19.2kbit/s.
  // In case a rising-edge interrupt was lost, release the opposite TXD.
  // Run only if the source is now HIGH, i.e. real dominant pulse ended.
  if (lin2Owner == 1 && gpio_get_level((gpio_num_t)LIN1_PIN_RX_CAR) != 0) {
    lin2Owner = 0;
    gpio_set_level((gpio_num_t)LIN1_PIN_TX_PANEL, 1);
    ++lin2ForcedReleases;
  } else if (lin2Owner == 2 && gpio_get_level((gpio_num_t)LIN2_PIN_RX_PANEL) != 0) {
    lin2Owner = 0;
    gpio_set_level((gpio_num_t)LIN1_PIN_TX_CAR, 1);
    ++lin2ForcedReleases;
  }
}

static String lin2Json() {
  String j;
  j.reserve(240);
  j = "{\"ready\":";
  j += lin2Ready ? "true" : "false";
  j += ",\"active\":"; j += lin2Active ? "true" : "false";
  j += ",\"mode\":\"AUTO\"";
  j += ",\"autoActivations\":" + String(lin2AutoActivations);
  j += ",\"autoTryCount\":" + String(lin2AutoTryCount);
  j += ",\"autoIdleWaits\":" + String(lin2AutoIdleWaits);
  j += ",\"rearming\":"; j += (lin2Ready && !lin2Active) ? "true" : "false";
  j += ",\"carEdges\":" + String(lin2CarEdges);
  j += ",\"panelEdges\":" + String(lin2PanelEdges);
  j += ",\"carToPanel\":" + String(lin2CarToPanel);
  j += ",\"panelToCar\":" + String(lin2PanelToCar);
  j += ",\"forcedReleases\":" + String(lin2ForcedReleases);
  j += ",\"carForwardDuringGate\":" + String(lin2CarDuringGate);
  j += ",\"ownEchoIgnored\":" + String(lin2OwnEchoIgnored);
  j += ",\"panelReplyMasked\":" + String(lin2PanelReplyMasked);
  j += ",\"fastPid49\":" + String(lin2FastPid49Matches);
  j += ",\"fastRejects\":" + String(lin2FastRejects);
  j += ",\"fastMissed\":" + String(lin2FastMissed);
  j += ",\"carLevel\":" + String(gpio_get_level((gpio_num_t)LIN1_PIN_RX_CAR));
  j += ",\"panelLevel\":" + String(gpio_get_level((gpio_num_t)LIN2_PIN_RX_PANEL));
  j += "}";
  return j;
}
static void lin2RegisterRoutes() {
  server.on("/lin2/status", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", lin2Json());
  });
  // Old endpoints remain for compatibility, but AUTO does not permit a
  // permanent remote OFF: it would strand the physical buttons.
  server.on("/lin2/on", HTTP_POST, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send(lin2Ready ? 200 : 503, "text/plain; charset=utf-8",
      lin2Ready ? "Bridge AUTO: se conecteaza singur" : "LIN2: hardware indisponibil");
  });
  server.on("/lin2/off", HTTP_POST, []() {
    server.send(423, "text/plain; charset=utf-8",
      "Bridge AUTO permanent: oprirea manuala este dezactivata");
  });

}
