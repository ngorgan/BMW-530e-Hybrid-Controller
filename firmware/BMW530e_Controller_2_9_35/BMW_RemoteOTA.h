// BMW Shadow 2.6 - staged signed OTA; no-positive-speed gate, not CAN activity gate.
// Network task: HTTPS download + ECDSA verify into INACTIVE OTA partition.
// CAN task (loop): forced persistence checkpoint, safety gate, boot selection.
// MQTT commands are not retained; a separate broker ACL restricts publication.
#pragma once

#include <HTTPClient.h>
#include <esp_heap_caps.h>
#include <stdlib.h>
#include "BMW_OTA_InstallGate.h"

static const char* REMOTE_FIRMWARE_URL =
    "";
static constexpr const char* REMOTE_COMMAND_TOPIC = "bmw/esp/ota/cmd";
static constexpr const char* REMOTE_STATUS_TOPIC = "bmw/esp/ota/status";
static constexpr size_t REMOTE_MAX_SIGNED_BYTES = 0x330000 + OTA_TRAILER_SIZE;
// A remote INSTALL is always explicitly authorized over MQTT. Before reboot,
// require 5 seconds with no observed positive speed; missing CAN is accepted
// unless speed>0 has been seen since the last verified stop. No P-gear assumption.
static BmwOtaInstallGate remoteInstallGate;

static volatile bool remoteDownloadRequested = false;
static volatile bool remoteInstallRequested = false;
static volatile bool remoteConfirmRequested = false;
static volatile bool remoteStatusChanged = true;
static uint32_t remoteStageLen = 0;
static char remoteStageHash[65] = {};
static char remoteStageVersion[48] = {};
static const esp_partition_t* remoteReadyPartition = nullptr;
static char remoteCurrentStatus[180] = "NET2R: astept comenzi";

static void remoteSetStatus(const char* message) {
  snprintf(remoteCurrentStatus, sizeof(remoteCurrentStatus), "%s", message);
  remoteStatusChanged = true;
  Serial.printf("BMW OTA remote: %s\n", message);
}

static bool remoteIsHexDigest(const String& s) {
  if (s.length() != 64) return false;
  for (unsigned i = 0; i < s.length(); ++i) {
    const char c = s[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
  }
  return true;
}

// MQTT payloads (never retained): D|signed_len|sha256_signed|version
//                               I|sha256_signed
//                               C|running_version
static void remoteOtaOnMqtt(char* topic, uint8_t* payload, unsigned int length) {
  if (strcmp(topic, REMOTE_COMMAND_TOPIC) != 0 || length < 2 || length > 180)
    return;
  char tmp[181] = {};
  memcpy(tmp, payload, length);
  String cmd(tmp);
  if (cmd.startsWith("D|")) {
    int p = cmd.indexOf('|', 2), q = p >= 0 ? cmd.indexOf('|', p + 1) : -1;
    if (p < 0 || q < 0) return;
    String lenS = cmd.substring(2, p);
    String shaS = cmd.substring(p + 1, q);
    String verS = cmd.substring(q + 1);
    if (lenS.length() < 4 || lenS.length() > 9 ||
        verS.isEmpty() || verS.length() > 44 || !remoteIsHexDigest(shaS))
      return;
    for (unsigned i=0; i<lenS.length(); ++i)
      if (lenS[i] < '0' || lenS[i] > '9') return;
    const unsigned long bytes = strtoul(lenS.c_str(), nullptr, 10);
    if (bytes < 1024 || bytes > REMOTE_MAX_SIGNED_BYTES) return;
    if (verS == String(FW_VERSION)) {
      remoteSetStatus("REFUZ: aceeasi versiune ruleaza deja"); return;
    }
    if (otaPendingVerify || otaUploadInProgress || remoteOtaBusy ||
        otaRestartAtMs != 0 || remoteDownloadRequested || remoteStageReady) {
      remoteSetStatus("REFUZ: OTA ocupat, neconfirmat sau deja descarcat"); return;
    }
    remoteStageLen = (uint32_t)bytes;
    snprintf(remoteStageHash, sizeof(remoteStageHash), "%s", shaS.c_str());
    snprintf(remoteStageVersion, sizeof(remoteStageVersion), "%s", verS.c_str());
    remoteDownloadRequested = true;
    remoteSetStatus("Comanda DOWNLOAD acceptata; verific HTTPS si semnatura");
  } else if (cmd.startsWith("I|")) {
    String sha = cmd.substring(2);
    if (remoteStageReady && !remoteOtaBusy &&
        sha.equals(String(remoteStageHash))) {
      if (!remoteInstallRequested) {
        remoteInstallRequested = true;
        remoteSetStatus("INSTALL autorizat; astept oprire CAN confirmata sau viteza zero 5 s");
      } else {
        remoteSetStatus("INSTALL deja autorizat; astept conditia de 5 s");
      }
    } else remoteSetStatus("INSTALL refuzat: firmware nepregatit/identificator invalid");
  } else if (cmd.startsWith("C|")) {
    const String version = cmd.substring(2);
    if (version == String(FW_VERSION) && otaPendingVerify)
      remoteConfirmRequested = true;
    else remoteSetStatus("CONFIRM refuzat: versiune sau stare OTA nepotrivita");
  }
}

static void remoteResetOtaOnFailure(const String& why) {
  if (otaHandleOpen) {
    esp_ota_abort(otaHandle);
    otaHandleOpen = false;
  }
  otaFreeHashContext();
  otaUploadInProgress = false;
  remoteOtaBusy = false;
  remoteStageReady = false;
  bmwLedSetRemoteReady(false);
  remoteReadyPartition = nullptr;
  String status = "DOWNLOAD esuat: " + why;
  remoteSetStatus(status.c_str());
}

static bool remoteStartSignedOtaWrite() {
  if (otaUploadInProgress || otaHandleOpen || remoteStageReady || otaPendingVerify)
    return false;
  otaTargetPartition = esp_ota_get_next_update_partition(nullptr);
  if (!otaTargetPartition || remoteStageLen > otaTargetPartition->size + OTA_TRAILER_SIZE)
    return false;
  otaTailLen = otaFirmwareBytes = otaReceivedBytes = 0;
  otaUploadFailed = false;
  if (linMeterOtaBegin(otaTargetPartition, OTA_SIZE_UNKNOWN, &otaHandle) != ESP_OK)
    return false;
  otaHandleOpen = true;
  otaUploadInProgress = true; // Also blocks concurrent LOCAL OTA upload.
  mbedtls_sha256_init(&otaImageSha);
  mbedtls_sha256_starts(&otaImageSha, 0);
  otaImageShaActive = true;
  return true;
}

static bool remoteVerifyAndStage() {
  if (!otaHandleOpen || !otaUploadInProgress || otaUploadFailed ||
      otaTailLen != OTA_TRAILER_SIZE ||
      memcmp(otaTail, OTA_TRAILER_MAGIC, 8) != 0 ||
      readLe32(otaTail+8) != OTA_SIGN_FORMAT ||
      readLe32(otaTail+12) != otaFirmwareBytes ||
      memcmp(otaTail+112, OTA_KEY_ID, 8) != 0) return false;
  for (size_t i=120; i<128; ++i) if (otaTail[i] != 0) return false;
  uint8_t calculated[32];
  mbedtls_sha256_finish(&otaImageSha, calculated);
  otaFreeHashContext();
  if (memcmp(calculated, otaTail+16, 32) != 0 ||
      !verifyOtaSignature(otaTail)) return false;
  // DO NOT set boot partition here: download != installation.
  if (linMeterOtaEnd(otaHandle) != ESP_OK) {
    otaHandleOpen = false; return false;
  }
  otaHandleOpen = false;
  remoteReadyPartition = otaTargetPartition;
  otaUploadInProgress = false;
  return true;
}

static void remoteDownloadSignedImage() {
  // Diagnostic OTA: exact failure cause + byte offset. No auto INSTALL.
  // Keeps previous firmware untouched until a separately authorized INSTALL.
  if (WiFi.status() != WL_CONNECTED || time(nullptr) < 1730000000 ||
      otaPendingVerify || otaUploadInProgress || remoteOtaBusy) return;
  remoteOtaBusy = true;
  remoteSetStatus("DOWNLOADING: HTTPS + verificare firmware semnat");

  WiFiClientSecure fwTls;
  fwTls.setCACert(NET_LE_ROOTS);
  fwTls.setTimeout(15000);
  HTTPClient http;
  http.setConnectTimeout(15000);
  http.setTimeout(15000);
  if (!http.begin(fwTls, REMOTE_FIRMWARE_URL)) {
    remoteResetOtaOnFailure("HTTPS begin"); return;
  }
  const int code = http.GET();
  const int contentLength = http.getSize();
  // Diagnostic if connection fails before the TLS ClientHello.
  if (code < 0) {
    Serial.printf("BMW OTA HTTPS fail: code=%d heap=%lu largest=%lu\n",
                  code,(unsigned long)ESP.getFreeHeap(),
                  (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
  }
  if (code != HTTP_CODE_OK || contentLength != (int)remoteStageLen) {
    http.end();
    String why = "HTTP=" + String(code) + " length=" + String(contentLength) +
                 " expected=" + String(remoteStageLen);
    remoteResetOtaOnFailure(why); return;
  }
  if (!remoteStartSignedOtaWrite()) {
    http.end(); remoteResetOtaOnFailure("esp_ota_begin/partitie inaccesibila"); return;
  }

  mbedtls_sha256_context whole;
  mbedtls_sha256_init(&whole);
  mbedtls_sha256_starts(&whole, 0);
  uint8_t buffer[2048];
  auto* stream = http.getStreamPtr();
  uint32_t remain = remoteStageLen;
  uint32_t lastProgressMs = millis();
  uint32_t lastReportBytes = 0;
  String failure;
  while (remain > 0) {
    if (otaUploadFailed) {
      failure = "flash: " + otaUploadMessage;
      break;
    }
    if (WiFi.status() != WL_CONNECTED) {
      failure = "WiFi deconectat";
      break;
    }
    // A zero-length read can be temporary between TLS records; do not
    // interpret it as EOF immediately. Guard against endless waiting.
    const int available = stream->available();
    if (available <= 0) {
      if (!stream->connected()) {
        failure = "HTTPS inchis de server";
        break;
      }
      if ((uint32_t)(millis() - lastProgressMs) > 20000UL) {
        failure = "timeout HTTPS 20 s fara octeti";
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    const size_t wanted = (size_t)min((uint32_t)sizeof(buffer), remain);
    const size_t request = min(wanted, (size_t)available);
    const int got = stream->read(buffer, request);
    if (got <= 0) {
      if ((uint32_t)(millis() - lastProgressMs) > 20000UL) {
        failure = "read HTTPS fara progres 20 s";
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    const size_t n = (size_t)got;
    if (n > remain) {
      failure = "HTTPS a depasit lungimea";
      break;
    }
    mbedtls_sha256_update(&whole, buffer, n);
    if (!otaFeedSignedBytes(buffer, n)) {
      failure = "flash: " + otaUploadMessage;
      if (otaUploadMessage.isEmpty()) failure = "flash: otaFeedSignedBytes failed";
      break;
    }
    remain -= (uint32_t)n;
    lastProgressMs = millis();
    const uint32_t received = remoteStageLen - remain;
    if (received - lastReportBytes >= 131072UL || remain == 0) {
      lastReportBytes = received;
      Serial.printf("BMW OTA transfer: %lu/%lu bytes, RAM %lu\n",
                    (unsigned long)received,
                    (unsigned long)remoteStageLen,
                    (unsigned long)ESP.getFreeHeap());
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  uint8_t fullHash[32];
  mbedtls_sha256_finish(&whole, fullHash);
  mbedtls_sha256_free(&whole);
  http.end();
  const uint32_t received = remoteStageLen - remain;
  if (!failure.isEmpty() || remain != 0) {
    if (failure.isEmpty()) failure = "transfer incomplet";
    failure += " la " + String(received) + "/" + String(remoteStageLen) + " B";
    Serial.printf("BMW OTA diagnosticul DOWNLOAD: %s\n", failure.c_str());
    remoteResetOtaOnFailure(failure); return;
  }
  char calculatedHex[65];
  for (int i=0; i<32; ++i) snprintf(calculatedHex+2*i, 3, "%02x", fullHash[i]);
  calculatedHex[64] = 0;
  if (strcmp(calculatedHex, remoteStageHash) != 0 ||
      !remoteVerifyAndStage()) {
    remoteResetOtaOnFailure("SHA256 fisier sau semnatura ECDSA invalida");
    return;
  }
  remoteStageReady = true;
  remoteOtaBusy = false;
  bmwLedSetRemoteReady(true);
  remoteSetStatus("READY: firmware valid in slotul inactiv; astept INSTALL");
}

static void remoteOtaNetworkTick(PubSubClient& mqtt, WiFiClientSecure& mqttTls) {
  if (remoteDownloadRequested) {
    remoteDownloadRequested = false;
    // Important on ESP32-C6: MQTT/TLS and firmware HTTPS must never keep
    // two full mbedTLS contexts alive simultaneously. CAN/LIN still runs
    // independently in the Arduino task. Reconnect MQTT after HTTPS finishes.
    netMqttConnected = false;
    if (mqtt.connected()) mqtt.disconnect();
    mqttTls.stop();
    Serial.printf("BMW OTA pre-HTTPS: heap=%lu largest=%lu\n",
                  (unsigned long)ESP.getFreeHeap(),
                  (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    remoteDownloadSignedImage();
  }
  if (remoteStatusChanged && mqtt.connected()) {
    if (mqtt.publish(REMOTE_STATUS_TOPIC, remoteCurrentStatus, true))
      remoteStatusChanged = false;
  }
}

static bool remoteCheckpointVerified() {
  if (wakeProcessingPending) return false; // unresolved boundary: protect pre-wake NVS
  savePersistentState(true);  // ONLY from main loop, not from network task.
  const float storedCycle = prefs.getFloat("dcyc", NAN);
  const float storedTarget = prefs.getFloat("dtarg", NAN);
  const int day = prefs.getInt("daykey", -999999);
  const uint32_t schema = prefs.getUInt("schema", 0);
  return isfinite(storedCycle) && isfinite(storedTarget) &&
         fabsf(storedCycle - algo.dCycle) <= 0.001f &&
         fabsf(storedTarget - algo.dTarget) <= 0.001f &&
         day == lastCycleServiceDay && schema == NVS_SCHEMA_VERSION;
}

// Called AFTER state machine and CAN processing in main Arduino loop.
static void remoteOtaMainLoop() {
  if (remoteConfirmRequested) {
    remoteConfirmRequested = false;
    refreshOtaRunningState();
    if (otaPendingVerify) {
      if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
        refreshOtaRunningState();
        remoteSetStatus("CONFIRMED: versiune noua marcata VALID");
      } else remoteSetStatus("CONFIRM esuat: ESP-IDF a refuzat");
    }
  }
  if (!remoteInstallRequested) {
    remoteInstallGate.reset();
    return;
  }
  if (!remoteStageReady || !remoteReadyPartition || otaUploadInProgress ||
      remoteOtaBusy || otaRestartAtMs != 0 || otaPendingVerify) {
    remoteInstallRequested = false;
    remoteInstallGate.reset();
    remoteSetStatus("INSTALL anulat: slot invalid/ocupat");
    return;
  }
  if (!otaRollbackBuildEnabled()) {
    remoteInstallRequested = false;
    remoteInstallGate.reset();
    remoteSetStatus("INSTALL BLOCAT: bootloader fara rollback activ");
    return;
  }

  // Missing CAN/speed is acceptable IF no positive speed was observed.
  // After any positive speed, missing CAN is NOT evidence of stopping;
  // require 5s fresh zero to clear the motion latch.
  const uint32_t now = millis();
  const bool speedFresh = car.speedValid && lastSpeedOk != 0 &&
      (uint32_t)(now - lastSpeedOk) <= FRESH_SPEED_MS;
  const BmwOtaGateMode previousMode = remoteInstallGate.mode;
  const bool readyToInstall = remoteInstallGate.update(
      now, lastAnyCanRx != 0, lastAnyCanRx,
      speedFresh, lastSpeedOk != 0, car.speed);

  if (remoteInstallGate.mode != previousMode) {
    switch (remoteInstallGate.mode) {
      case BmwOtaGateMode::NO_POSITIVE_SPEED:
        remoteSetStatus("INSTALL: nu s-a observat viteza pozitiva; confirm 5s (CAN optional)");
        break;
      case BmwOtaGateMode::SPEED_ZERO:
        remoteSetStatus("INSTALL asteapta: viteza CAN zero, 5 secunde");
        break;
      default:
        remoteSetStatus("INSTALL asteapta: viteza pozitiva sau oprire in curs de confirmare");
        break;
    }
  }
  if (!readyToInstall) return; // Keep the MQTT authorization queued.

  if (!remoteCheckpointVerified()) {
    remoteInstallRequested = false;
    remoteInstallGate.reset();
    remoteSetStatus("INSTALL BLOCAT: checkpoint NVS nereusit");
    return;
  }

  // Re-sample CAN after flash-backed checkpoint; a newly arriving speed
  // frame could have invalidated the stationary condition meanwhile.
  acquireVehicleData();
  const uint32_t commitNow = millis();
  const bool speedFreshAtCommit = car.speedValid && lastSpeedOk != 0 &&
      (uint32_t)(commitNow - lastSpeedOk) <= FRESH_SPEED_MS;
  if (!remoteInstallGate.update(commitNow, lastAnyCanRx != 0,
                                lastAnyCanRx, speedFreshAtCommit,
                                lastSpeedOk != 0, car.speed)) {
    remoteSetStatus("INSTALL amanat: conditia de 5 s s-a schimbat la checkpoint");
    return;
  }

  if (linMeterOtaBoot(remoteReadyPartition) != ESP_OK) {
    remoteInstallRequested = false;
    remoteInstallGate.reset();
    remoteSetStatus("INSTALL esuat: set_boot_partition");
    return;
  }
  remoteInstallRequested = false;
  remoteInstallGate.reset();
  bmwLedSetRemoteReady(false);
  remoteSetStatus("INSTALL aprobat: stare salvata, reboot in 2 secunde");
  otaRestartAtMs = millis() + 2000UL;
}

static void remoteOtaBootStatus() {
  if (otaPendingVerify)
    remoteSetStatus("PENDING_VERIFY: confirma explicit noua versiune de pe desktop");
}
