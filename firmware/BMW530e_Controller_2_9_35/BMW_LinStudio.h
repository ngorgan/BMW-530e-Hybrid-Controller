#pragma once
// BMW Shadow LIN1 — passive LIN_CAR discovery for ESP32-C6.
// NO UART TX peripheral, NO lin transmit, NO bridge, NO active button presses.
// Uses the already-designed TLIN1029A-Q1 on GPIO18 RX / GPIO19 TXD / GPIO10 EN.
// Requires Arduino-ESP32 3.x / ESP-IDF UART driver and running WebServer `server`.
// Imported after BMW_StatusLED.h and BMW_RemoteOTA.h from the main .ino.

#include <Arduino.h>
#include <driver/uart.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

static constexpr int LIN1_PIN_EN_CAR = 10;
static constexpr int LIN1_PIN_EN_PANEL = 11;
static constexpr int LIN1_PIN_TX_CAR = 19;
static constexpr int LIN1_PIN_TX_PANEL = 21;
static constexpr int LIN1_PIN_RX_CAR = 18;
static constexpr uart_port_t LIN1_UART = UART_NUM_1;

// The RAM buffer is only a rolling safety net. lin_collect.py continuously
// downloads events to disk, allowing arbitrarily long captures on the laptop.
static constexpr uint16_t LIN1_RING_CAP = 2048;
static constexpr uint16_t LIN1_MAX_HTTP_EVENTS = 320;

struct Lin1Record {
  uint32_t seq;
  uint32_t us;     // approximate event time; UART_BREAK may lag data timestamps
  uint8_t kind;   // D=data, B=break, F=framing, O=overflow, P=parity, M=marker
  uint8_t value;  // raw UART byte, or marker code
};

static Lin1Record lin1Ring[LIN1_RING_CAP];
static uint16_t lin1Head = 0;
static uint16_t lin1Count = 0;
static uint32_t lin1NextSeq = 0;
static uint32_t lin1Overwritten = 0;
static uint32_t lin1CaptureStartUs = 0;
static uint32_t lin1RxBytes = 0;
static uint32_t lin1Breaks = 0;
static uint32_t lin1SyncBytes = 0;
static uint32_t lin1FrameErrors = 0;
static uint32_t lin1BufferErrors = 0;
static uint32_t lin1LastRxMs = 0;
static uint32_t lin1Baud = 19200;
static bool lin1PortReady = false;
static bool lin1Capturing = false;
static QueueHandle_t lin1Queue = nullptr;
static bool lin1ExternalConsumer = false;  // LIN3 worker owns UART1 RX queue

static void lin1Record(uint8_t kind, uint8_t value, uint32_t tsUs) {
  if (!lin1Capturing) return;
  Lin1Record &r = lin1Ring[lin1Head];
  r.seq = ++lin1NextSeq;
  r.us = (uint32_t)(tsUs - lin1CaptureStartUs);
  r.kind = kind;
  r.value = value;
  lin1Head = (uint16_t)((lin1Head + 1) % LIN1_RING_CAP);
  if (lin1Count < LIN1_RING_CAP) ++lin1Count;
  else ++lin1Overwritten;
}

static void lin1ClearCapture() {
  lin1Head = 0;
  lin1Count = 0;
  lin1NextSeq = 0;
  lin1Overwritten = 0;
  lin1RxBytes = 0;
  lin1Breaks = 0;
  lin1SyncBytes = 0;
  lin1FrameErrors = 0;
  lin1BufferErrors = 0;
  lin1CaptureStartUs = micros();
}

static bool lin1SetBaud(uint32_t baud) {
  if (!lin1PortReady || lin1Capturing) return false;
  if (lin1ExternalConsumer && baud != 19200) return false;
  if (baud != 9600 && baud != 10400 && baud != 19200 && baud != 20000) return false;
  if (uart_set_baudrate(LIN1_UART, baud) != ESP_OK) return false;
  uart_flush_input(LIN1_UART);
  if (lin1Queue) xQueueReset(lin1Queue);
  lin1Baud = baud;
  return true;
}

static void linStudioSetup() {
  // TXD must be HIGH before entering normal mode. TLIN1029A-Q1's TXD
  // weak pulldown could otherwise pull the BMW LIN bus dominant on EN rise.
  digitalWrite(LIN1_PIN_EN_CAR, LOW);
  pinMode(LIN1_PIN_EN_CAR, OUTPUT);
  digitalWrite(LIN1_PIN_EN_PANEL, LOW);
  pinMode(LIN1_PIN_EN_PANEL, OUTPUT);
  digitalWrite(LIN1_PIN_TX_CAR, HIGH);
  pinMode(LIN1_PIN_TX_CAR, OUTPUT);
  digitalWrite(LIN1_PIN_TX_PANEL, HIGH);
  pinMode(LIN1_PIN_TX_PANEL, OUTPUT);
  // LIN_PANEL is deliberately disabled; only LIN_CAR is used in LIN1.

  uart_config_t cfg = {};
  cfg.baud_rate = (int)lin1Baud;
  cfg.data_bits = UART_DATA_8_BITS;
  cfg.parity = UART_PARITY_DISABLE;
  cfg.stop_bits = UART_STOP_BITS_1;
  cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  cfg.source_clk = UART_SCLK_DEFAULT;

  esp_err_t e = uart_param_config(LIN1_UART, &cfg);
  if (e == ESP_OK) e = uart_driver_install(LIN1_UART, 4096, 0, 32, &lin1Queue, 0);
  if (e == ESP_OK) {
    // Do not hand GPIO19 to UART TX. It remains a hard GPIO HIGH throughout.
    e = uart_set_pin(LIN1_UART, UART_PIN_NO_CHANGE, LIN1_PIN_RX_CAR,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  }
  if (e == ESP_OK) {
    uart_set_rx_timeout(LIN1_UART, 2);
    uart_set_rx_full_threshold(LIN1_UART, 16);
    lin1PortReady = true;
    digitalWrite(LIN1_PIN_EN_CAR, HIGH);
    Serial.printf("LIN1: RX only GPIO%d, TXD GPIO%d forced HIGH, EN GPIO%d HIGH; %lu baud; LIN_PANEL disabled\n",
                  LIN1_PIN_RX_CAR, LIN1_PIN_TX_CAR, LIN1_PIN_EN_CAR, (unsigned long)lin1Baud);
  } else {
    // Don't enable transceiver if UART couldn't initialize.
    digitalWrite(LIN1_PIN_EN_CAR, LOW);
    lin1PortReady = false;
    Serial.printf("LIN1: UART init FAILED: %s\n", esp_err_to_name(e));
  }
}

// Lightweight polling, capped to avoid starving the CAN and networking loops.
static void linStudioTick() {
  if (lin1ExternalConsumer || !lin1PortReady || !lin1Queue) return;
  uart_event_t ev;
  uint8_t raw[128];
  for (uint8_t iter = 0; iter < 14 && xQueueReceive(lin1Queue, &ev, 0) == pdTRUE; ++iter) {
    const uint32_t nowUs = micros();
    switch (ev.type) {
      case UART_DATA: {
        size_t todo = ev.size;
        while (todo > 0) {
          const size_t ask = todo > sizeof(raw) ? sizeof(raw) : todo;
          const int n = uart_read_bytes(LIN1_UART, raw, ask, 0);
          if (n <= 0) break;
          // UART delivers bytes in FIFO batches. Timestamps are approximate;
          // BREAK event may appear first in seq but later in us. Never sort CSV by us
          // alone. The raw data byte sequence and event seq are the primary evidence.
          const uint32_t charUs = (10000000UL + lin1Baud / 2) / lin1Baud;
          for (int i = 0; i < n; ++i) {
            uint32_t t = nowUs - (uint32_t)(n - i - 1) * charUs;
            lin1Record('D', raw[i], t);
            if (lin1Capturing) {
              ++lin1RxBytes;
              if (raw[i] == 0x55) ++lin1SyncBytes;
            }
          }
          lin1LastRxMs = millis();
          todo -= (size_t)n;
        }
        break;
      }
      case UART_BREAK:
        if (lin1Capturing) ++lin1Breaks;
        lin1Record('B', 0, nowUs);
        break;
      case UART_FRAME_ERR:
        if (lin1Capturing) ++lin1FrameErrors;
        lin1Record('F', 0, nowUs);
        break;
      case UART_PARITY_ERR:
        lin1Record('P', 0, nowUs);
        break;
      case UART_FIFO_OVF:
      case UART_BUFFER_FULL:
        if (lin1Capturing) ++lin1BufferErrors;
        lin1Record('O', 0, nowUs);
        uart_flush_input(LIN1_UART);
        xQueueReset(lin1Queue);
        break;
      default: break;
    }
  }
}

static String lin1StatusJson() {
  String j;
  j.reserve(390);
  j = "{\"mode\":\"SNIFFER / UART TX dezactivat; TXD HIGH\",\"ready\":";
  j += lin1PortReady ? "true" : "false";
  j += ",\"recording\":";
  j += lin1Capturing ? "true" : "false";
  j += ",\"baud\":" + String(lin1Baud);
  j += ",\"rx\":" + String(lin1RxBytes);
  j += ",\"sync55\":" + String(lin1SyncBytes);
  j += ",\"breaks\":" + String(lin1Breaks);
  j += ",\"frameErrors\":" + String(lin1FrameErrors);
  j += ",\"bufferErrors\":" + String(lin1BufferErrors);
  j += ",\"seq\":" + String(lin1NextSeq);
  j += ",\"overwritten\":" + String(lin1Overwritten);
  j += ",\"stored\":" + String(lin1Count);
  j += ",\"lastRxAgeMs\":" + String(lin1LastRxMs ? millis()-lin1LastRxMs : 0xFFFFFFFFUL);
  j += "}";
  return j;
}

static void lin1NoCache() {
  server.sendHeader("Cache-Control", "no-store");
}

static void handleLinStatus() {
  lin1NoCache();
  server.send(200, "application/json", lin1StatusJson());
}

static void handleLinStart() {
  if (!lin1PortReady) {
    server.send(503, "text/plain; charset=utf-8", "LIN UART nu este initializat.");
    return;
  }
  if (server.hasArg("baud")) {
    const uint32_t requested = strtoul(server.arg("baud").c_str(), nullptr, 10);
    if (!lin1Capturing && !lin1SetBaud(requested)) {
      server.send(400, "text/plain; charset=utf-8", "Baud invalid. Permise: 9600, 10400, 19200, 20000.");
      return;
    }
    if (lin1Capturing && requested != lin1Baud) {
      server.send(409, "text/plain; charset=utf-8", "Opreste captura pentru a schimba baud.");
      return;
    }
  }
  // Calling start again resets the recording. This is deliberate for sessions.
  lin1Capturing = false;
  uart_flush_input(LIN1_UART);
  if (lin1Queue) xQueueReset(lin1Queue);
  lin1ClearCapture();
  lin1Capturing = true;
  server.send(200, "text/plain; charset=utf-8", "Captura LIN pornita. Nicio transmisie LIN.");
}

static void handleLinStop() {
  linStudioTick();
  lin1Capturing = false;
  server.send(200, "text/plain; charset=utf-8", "Captura LIN oprita; RX ramane pasiv activ.");
}

static void handleLinMark() {
  if (!lin1Capturing) {
    server.send(409, "text/plain; charset=utf-8", "Porneste intai captura.");
    return;
  }
  const String label = server.arg("label");
  uint8_t marker = 0;
  if (label == "REPAUS") marker = 1;
  else if (label == "SPORT") marker = 2;
  else if (label == "COMFORT") marker = 3;
  else if (label == "ECO_PRO") marker = 4;
  else if (label == "EDRIVE") marker = 5;
  else if (label == "FINAL") marker = 6;
  else {
    server.send(400, "text/plain; charset=utf-8", "Marcaj necunoscut.");
    return;
  }
  lin1Record('M', marker, micros());
  server.send(200, "text/plain; charset=utf-8", "Marcaj: " + label);
}

static uint32_t lin1OldestSequence() {
  return lin1Count == 0 ? lin1NextSeq+1 : lin1NextSeq-lin1Count+1;
}

// Small incremental JSON pages: laptop collector polls this endpoint and
// writes every raw byte to a CSV, avoiding the RAM ring's finite duration.
static void handleLinEvents() {
  uint32_t after = server.hasArg("after") ?
    strtoul(server.arg("after").c_str(), nullptr, 10) : 0;
  int maxRows = server.hasArg("max") ? server.arg("max").toInt() : 180;
  if (maxRows < 1) maxRows = 1;
  if (maxRows > LIN1_MAX_HTTP_EVENTS) maxRows = LIN1_MAX_HTTP_EVENTS;
  const uint32_t oldest = lin1OldestSequence();
  String j;
  j.reserve((size_t)maxRows*27+120);
  j = "{\"oldest\":" + String(oldest) + ",\"latest\":" +
      String(lin1NextSeq) + ",\"events\":[";
  bool sep = false;
  int n = 0;
  uint16_t idx = (uint16_t)((lin1Head+LIN1_RING_CAP-lin1Count)%LIN1_RING_CAP);
  for (uint16_t i = 0; i < lin1Count && n < maxRows; ++i) {
    const Lin1Record &r = lin1Ring[idx];
    idx = (uint16_t)((idx+1)%LIN1_RING_CAP);
    if (r.seq <= after) continue;
    if (sep) j += ',';
    sep = true;
    j += "[";
    j += String(r.seq);
    j += ',';
    j += String(r.us);
    j += ",\"";
    j += (char)r.kind;
    j += "\",";
    j += String(r.value);
    j += ']';
    ++n;
  }
  j += "]}";
  lin1NoCache();
  server.send(200, "application/json", j);
}

static void handleLinExport() {
  // Download only after stopping, to prevent UART buffer loss during HTTP.
  if (lin1Capturing) {
    server.send(409, "text/plain; charset=utf-8", "Opreste captura inainte de export.");
    return;
  }
  lin1NoCache();
  server.sendHeader("Content-Disposition", "attachment; filename=BMW_Shadow_LIN1_RAM.csv");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv; charset=utf-8", "");
  server.sendContent("seq,us,kind,value_dec,value_hex\r\n");
  String chunk;
  chunk.reserve(500);
  uint16_t idx = (uint16_t)((lin1Head+LIN1_RING_CAP-lin1Count)%LIN1_RING_CAP);
  for (uint16_t i = 0; i < lin1Count; ++i) {
    const Lin1Record &r = lin1Ring[idx];
    idx = (uint16_t)((idx+1)%LIN1_RING_CAP);
    char hx[3];
    snprintf(hx, sizeof(hx), "%02X", r.value);
    chunk += String(r.seq) + ',' + String(r.us) + ',' + (char)r.kind + ',' + String(r.value) + ',' + hx + "\r\n";
    if (chunk.length() > 420) {
      server.sendContent(chunk);
      chunk = "";
    }
  }
  if (chunk.length()) server.sendContent(chunk);
  server.sendContent("");
}

static void linStudioRegisterRoutes() {
  server.on("/lin/status", HTTP_GET, handleLinStatus);
  server.on("/lin/start", HTTP_POST, handleLinStart);
  server.on("/lin/stop", HTTP_POST, handleLinStop);
  server.on("/lin/mark", HTTP_POST, handleLinMark);
  server.on("/lin/events", HTTP_GET, handleLinEvents);
  server.on("/lin/export", HTTP_GET, handleLinExport);
}
