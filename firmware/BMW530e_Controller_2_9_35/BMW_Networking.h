// BMW530e Shadow 2.6 FIX2 - Networking NET2R.3 + remote LIN test channel
// This header is deliberately included AFTER CAN/LIN/algorithm declarations.
// LIN remote messages are queued and validated by the main loop; no direct CAN commands.
#pragma once

#include <WiFiClientSecure.h>
#include "BMW_Weather.h"
#include <PubSubClient.h>  // Install "PubSubClient" by Nick O'Leary (v2.8+)
#include <time.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

static constexpr const char* NET_HOST = "";
static constexpr uint16_t NET_PORT = 18883;
static constexpr const char* NET_MQTT_USER = "";
static constexpr const char* NET_DEFAULT_SSID = "";
static constexpr const char* NET_DEFAULT_WIFI_PASSWORD = "";
static constexpr const char* NET_STATUS_TOPIC = "bmw/esp/status";
static constexpr const char* NET_TELEMETRY_TOPIC = "bmw/esp/telemetry";
// MQTT packet health for root-cause analysis; no Flash writes.
static volatile uint32_t netTelemetryTooLargeCount=0;
static volatile uint32_t netTelemetryPublishFailCount=0;
static volatile uint32_t netOptionalDroppedCount=0;
static volatile uint32_t netContextPublishFailCount=0;

// Public, non-secret trust anchors. TLS hostname is verified against NET_HOST.
// No setInsecure(): certificates and NTP time are mandatory.
static const char NET_LE_ROOTS[] = R"BMWCERT(
-----BEGIN CERTIFICATE-----
MIIFazCCA1OgAwIBAgIRAIIQz7DSQONZRGPgu2OCiwAwDQYJKoZIhvcNAQELBQAw
TzELMAkGA1UEBhMCVVMxKTAnBgNVBAoTIEludGVybmV0IFNlY3VyaXR5IFJlc2Vh
cmNoIEdyb3VwMRUwEwYDVQQDEwxJU1JHIFJvb3QgWDEwHhcNMTUwNjA0MTEwNDM4
WhcNMzUwNjA0MTEwNDM4WjBPMQswCQYDVQQGEwJVUzEpMCcGA1UEChMgSW50ZXJu
ZXQgU2VjdXJpdHkgUmVzZWFyY2ggR3JvdXAxFTATBgNVBAMTDElTUkcgUm9vdCBY
MTCCAiIwDQYJKoZIhvcNAQEBBQADggIPADCCAgoCggIBAK3oJHP0FDfzm54rVygc
h77ct984kIxuPOZXoHj3dcKi/vVqbvYATyjb3miGbESTtrFj/RQSa78f0uoxmyF+
0TM8ukj13Xnfs7j/EvEhmkvBioZxaUpmZmyPfjxwv60pIgbz5MDmgK7iS4+3mX6U
A5/TR5d8mUgjU+g4rk8Kb4Mu0UlXjIB0ttov0DiNewNwIRt18jA8+o+u3dpjq+sW
T8KOEUt+zwvo/7V3LvSye0rgTBIlDHCNAymg4VMk7BPZ7hm/ELNKjD+Jo2FR3qyH
B5T0Y3HsLuJvW5iB4YlcNHlsdu87kGJ55tukmi8mxdAQ4Q7e2RCOFvu396j3x+UC
B5iPNgiV5+I3lg02dZ77DnKxHZu8A/lJBdiB3QW0KtZB6awBdpUKD9jf1b0SHzUv
KBds0pjBqAlkd25HN7rOrFleaJ1/ctaJxQZBKT5ZPt0m9STJEadao0xAH0ahmbWn
OlFuhjuefXKnEgV4We0+UXgVCwOPjdAvBbI+e0ocS3MFEvzG6uBQE3xDk3SzynTn
jh8BCNAw1FtxNrQHusEwMFxIt4I7mKZ9YIqioymCzLq9gwQbooMDQaHWBfEbwrbw
qHyGO0aoSCqI3Haadr8faqU9GY/rOPNk3sgrDQoo//fb4hVC1CLQJ13hef4Y53CI
rU7m2Ys6xt0nUW7/vGT1M0NPAgMBAAGjQjBAMA4GA1UdDwEB/wQEAwIBBjAPBgNV
HRMBAf8EBTADAQH/MB0GA1UdDgQWBBR5tFnme7bl5AFzgAiIyBpY9umbbjANBgkq
hkiG9w0BAQsFAAOCAgEAVR9YqbyyqFDQDLHYGmkgJykIrGF1XIpu+ILlaS/V9lZL
ubhzEFnTIZd+50xx+7LSYK05qAvqFyFWhfFQDlnrzuBZ6brJFe+GnY+EgPbk6ZGQ
3BebYhtF8GaV0nxvwuo77x/Py9auJ/GpsMiu/X1+mvoiBOv/2X/qkSsisRcOj/KK
NFtY2PwByVS5uCbMiogziUwthDyC3+6WVwW6LLv3xLfHTjuCvjHIInNzktHCgKQ5
ORAzI4JMPJ+GslWYHb4phowim57iaztXOoJwTdwJx4nLCgdNbOhdjsnvzqvHu7Ur
TkXWStAmzOVyyghqpZXjFaH3pO3JLF+l+/+sKAIuvtd7u+Nxe5AW0wdeRlN8NwdC
jNPElpzVmbUq4JUagEiuTDkHzsxHpFKVK7q4+63SM1N95R1NbdWhscdCb+ZAJzVc
oyi3B43njTOQ5yOf+1CceWxG1bQVs5ZufpsMljq4Ui0/1lvh+wjChP4kqKOJ2qxq
4RgqsahDYVvTH9w7jXbyLeiNdd8XM2w9U/t7y0Ff/9yi0GE44Za4rF2LN9d11TPA
mRGunUHBcnWEvgJBQl9nJEiU0Zsnvgc/ubhPgXRR4Xq37Z0j4r7g1SgEEzwxA57d
emyPxgcYxn/eR44/KJ4EBs+lVDR3veyJm+kXQ99b21/+jh5Xos1AnX5iItreGCc=
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIICGzCCAaGgAwIBAgIQQdKd0XLq7qeAwSxs6S+HUjAKBggqhkjOPQQDAzBPMQsw
CQYDVQQGEwJVUzEpMCcGA1UEChMgSW50ZXJuZXQgU2VjdXJpdHkgUmVzZWFyY2gg
R3JvdXAxFTATBgNVBAMTDElTUkcgUm9vdCBYMjAeFw0yMDA5MDQwMDAwMDBaFw00
MDA5MTcxNjAwMDBaME8xCzAJBgNVBAYTAlVTMSkwJwYDVQQKEyBJbnRlcm5ldCBT
ZWN1cml0eSBSZXNlYXJjaCBHcm91cDEVMBMGA1UEAxMMSVNSRyBSb290IFgyMHYw
EAYHKoZIzj0CAQYFK4EEACIDYgAEzZvVn4CDCuwJSvMWSj5cz3es3mcFDR0HttwW
+1qLFNvicWDEukWVEYmO6gbf9yoWHKS5xcUy4APgHoIYOIvXRdgKam7mAHf7AlF9
ItgKbppbd9/w+kHsOdx1ymgHDB/qo0IwQDAOBgNVHQ8BAf8EBAMCAQYwDwYDVR0T
AQH/BAUwAwEB/zAdBgNVHQ4EFgQUfEKWrt5LSDv6kviejM9ti6lyN5UwCgYIKoZI
zj0EAwMDaAAwZQIwe3lORlCEwkSHRhtFcP9Ymd70/aTSVaYgLXTWNLxBo1BfASdW
tL4ndQavEi51mI38AjEAi/V3bNTIZargCyzuFJ0nN6T5U6VR5CmD1/iQMVtCnwr1
/q4AaOeMSQ+2b1tbFfLn
-----END CERTIFICATE-----
)BMWCERT";

enum NetState : uint8_t {
  NET_WAIT_OTA = 0, NET_NEED_MQTT_PASSWORD, NET_STARTING,
  NET_WIFI_CONNECT, NET_WIFI_RETRY, NET_TIME_SYNC,
  NET_MQTT_CONNECT, NET_MQTT_RETRY, NET_ONLINE, NET_NO_MEMORY
};

static volatile uint8_t netStateValue = NET_STARTING;
static volatile bool netMqttConnected = false;
static volatile uint32_t netSentCount = 0;
static QueueHandle_t netQueue = nullptr;
static bool netTaskStarted = false;
static uint32_t netNextStartCheckMs = 0;
// Local 3-minute settings page may update credentials even while connected.
// Only the networking FreeRTOS task reads this flag and reconnects as needed.
static volatile bool netReloadConfigRequested = false;
static uint32_t netSampleTimerMs = 0;

static const char* netStateName() {
  switch (netStateValue) {
    case NET_WAIT_OTA: return "Inițializare rețea";
    case NET_NEED_MQTT_PASSWORD: return "Configurează parola MQTT în pagina locală";
    case NET_STARTING: return "Pornire rețea";
    case NET_WIFI_CONNECT: return "Conectare Wi-Fi hotspot";
    case NET_WIFI_RETRY: return "Wi-Fi indisponibil - reîncerc";
    case NET_TIME_SYNC: return "Sincronizare oră TLS";
    case NET_MQTT_CONNECT: return "Conectare MQTT/TLS";
    case NET_MQTT_RETRY: return "MQTT indisponibil - reîncerc";
    case NET_ONLINE: return "Conectat la self-hosted broker (MQTT/TLS)";
    case NET_NO_MEMORY: return "Memorie insuficientă pentru rețea";
    default: return "Necunoscut";
  }
}

// No credentials are included in /api, HTTP responses, or Serial logs.
static bool netCredentialsReady() {
  // Public snapshot: never provision or connect to a broker.
  return false;
  Preferences np;
  if (!np.begin("bmwnet", true)) return false;
  const bool ok = np.getString("mpass", "").length() > 0;
  np.end();
  return ok;
}

// Provision only during the 3-minute local configuration window. Internet
// may already be connected; saved credentials are reloaded by the net task.
static void handleNetworkSave() {
  if (!otaWindowOpen() || otaUploadInProgress) {
    server.send(403, "text/plain; charset=utf-8",
                "Configurarea rețelei este disponibilă doar în primele 3 minute după pornire.");
    return;
  }

  String ssid = server.arg("ssid");
  String wpass = server.arg("wpass");
  String mpass = server.arg("mpass");
  ssid.trim();

  if (ssid.length() == 0 || ssid.length() > 32 ||
      wpass.length() > 63 || mpass.length() > 128 ||
      (wpass.length() > 0 && wpass.length() < 8)) {
    server.send(400, "text/plain; charset=utf-8",
                "SSID invalid sau parolă Wi-Fi invalidă (8-63 caractere).");
    return;
  }

  Preferences np;
  if (!np.begin("bmwnet", false)) {
    server.send(500, "text/plain", "Eroare la accesarea NVS.");
    return;
  }
  np.putString("ssid", ssid);
  if (wpass.length() > 0) np.putString("wpass", wpass);
  if (mpass.length() > 0) np.putString("mpass", mpass);
  const bool hasMqttPassword = np.getString("mpass", "").length() > 0;
  np.end();
  netReloadConfigRequested = true;

  wpass = "";
  mpass = "";
  server.send(hasMqttPassword ? 200 : 422, "text/plain; charset=utf-8",
              hasMqttPassword
                ? "Setările au fost salvate. ESP32 încearcă imediat conexiunea la hotspot și MQTT; OTA local rămâne disponibil 3 minute."
                : "Wi-Fi salvat; introdu și parola MQTT configured account, apoi salvează din nou.");
}

struct NetSample {
  uint32_t upSec;
  float speedKmh;
  float socPct;
  float hvCurrentA;
  float hvPowerKw;
  // 2.7.29 passive K-CAN4 demand signals + measured shadow economy.
  float pedalCandidatePct,engineTorqueCandidateNm,gearboxTorqueNm;
  int8_t gearCan; // -1 = no fresh/valid 0x3F9
  bool shadowValid,shadowEvWindow,shadowSportWindow;
  uint8_t shadowWindowSeconds,shadowPedalCount,shadowTorqueCount;
  float shadowGrossKwh100,shadowRegenKwh100,shadowNetKwh100;
  float shadowPedalMeanPct,shadowPedalMaxPct;
  float shadowTorque1MeanNm,shadowTorque2MeanNm;
  bool shadowNetOnlyEnter,shadowNetOnlyHold;
  uint8_t glideStateValue;
  float odoKm;
  float cycleKm;
  float urbanCycleKm;
  // CAN 0x2CA B0, experimental exterior temperature; informational only.
  float obsAmbientC;
  int16_t obsAmbientRaw;
  bool obsAmbientValid;
  bool fuelDayActive;
  uint32_t fuelDayUl,fuelDayDistanceUnits;
  // Daily engineering stats: only average while moving; no door-to-door mean.
  int32_t dayKey;
  uint32_t dayWakeEpoch,daySleepEpoch,daySeenEpoch,dayPauseSec;
  bool dayPending; char dayDecision[27];
  uint32_t dayMovingMs;
  float dayObservedKm;
  float dayHvDrawKwh;
  float dayHvChargeDriveKwh;
  float dayHvRecoveryKwh, dayHvIceChargeKwh, dayHvUnknownKwh;
  float dayHvDrawMovingKwh,dayHvDrawStoppedKwh,dayHvDrawUnknownKwh;
  float dayEvIceoffKm,dayEvClassifiedKm,dayEvUnknownKm;
  bool dayEvIceoffPartial;
  float dayTempMeanC;
  uint32_t dayTempObservedMs;
  uint8_t dayStatsFlags;
  uint16_t archiveCount;
  bool archiveFull;
  bool archiveRecordValid;
  BmwDailyRecord archiveRecord;
  float trafficScore;
  uint16_t rpm;
  bool speedValid;
  bool socValid;
  bool hvValid;
  bool odoValid;
  bool rpmValid;
  bool hvCurrentValid;
  bool powerEstimated;
  float displayHvKw;
  uint32_t socAgeS,odoAgeS;
  // First GPS location of this boot, NOT current/live GPS position.
  bool startGpsValid;
  double startGpsLatitude, startGpsLongitude;
  uint32_t startGpsCapturedAtS;
  uint8_t startGpsAttempts,startGpsResult;
  bool startGpsZeroSeen;
  // Newest successful fix acquired at a true CAN zero-speed stop.
  bool lastStopGpsValid;
  double lastStopGpsLatitude, lastStopGpsLongitude;
  uint32_t lastStopGpsCapturedAtS, lastStopGpsSeq;
  uint32_t gpsStopsObserved, gpsStopQueries;
  char clockSource[22];
  char clockText[24];
  uint32_t rxSoc,rxOdo,rxRpmA5,rxRpmF3,rxHv,rxFine;
  char request[18];
  char traffic[20];
  char reason[110];
  float socTarget,eSoc,dTarget,vSport,vSportNormal,vSportActive,vEv,vMoving180,p20,p3,jamScore,hvAvg10;
  bool launchActive;
  uint16_t stops180;
  uint8_t adaptiveEvLevel,adaptiveSportLevel;
  uint16_t adaptiveSportEarly,adaptiveSportUseful;
  bool warmupActive;
  uint16_t adaptiveEarly,adaptiveUseful;
  bool walletValid,walletUnderFloor;
  float walletAvailableKwh,walletEvKwhKm,walletEvKmMax,walletEvFraction,
        walletCapKmh,walletFloorFraction;
  bool iceOn,iceWarm,thermalKnown;
  bool odoFresh,socFresh,canFresh,decisionReady;
};

static void setupNetworkBuffer() {
  netQueue = xQueueCreate(1, sizeof(NetSample));
  if (!netQueue) netStateValue = NET_NO_MEMORY;
}

// Called by the existing CAN/decision loop; nonblocking queue overwrite.
// Capture ONLY after CAN+algorithm update, with no cross-task access to car.
// Copy at a UTF-8 character boundary, even when a reason is truncated.
static void netCopyUtf8(char* dst, size_t cap, const String& src) {
  if (cap == 0) return;
  size_t n = src.length();
  if (n >= cap) {
    n = cap - 1;
    while (n > 0 && (((uint8_t)src[n] & 0xC0) == 0x80)) --n;
  }
  memcpy(dst, src.c_str(), n);
  dst[n] = '\0';
}

static void networkCaptureSample() {
  if (!netQueue) return;
  const uint32_t now = millis();
  if ((uint32_t)(now - netSampleTimerMs) < 1000UL) return;
  netSampleTimerMs = now;
  NetSample s = {};
  s.upSec = now / 1000UL;
  s.startGpsValid = bmwStartGpsValid;
  s.startGpsLatitude = bmwStartGpsLatitude;
  s.startGpsLongitude = bmwStartGpsLongitude;
  s.startGpsCapturedAtS = bmwStartGpsCapturedAtMs / 1000UL;
  s.startGpsAttempts=bmwTimeProbeAttempts;
  s.startGpsResult=bmwStartGpsResult;
  s.startGpsZeroSeen=bmwGpsZeroSpeedSeen;
  s.lastStopGpsValid = bmwLastStopGpsValid;
  s.lastStopGpsLatitude = bmwLastStopGpsLatitude;
  s.lastStopGpsLongitude = bmwLastStopGpsLongitude;
  s.lastStopGpsCapturedAtS = bmwLastStopGpsCapturedAtMs / 1000UL;
  s.lastStopGpsSeq = bmwLastStopGpsSeq;
  s.gpsStopsObserved = bmwGpsStop.stopsObserved;
  s.gpsStopQueries = bmwGpsStop.queries;
  s.speedKmh = car.speed;
  s.socPct = car.soc;
  s.hvCurrentA = car.hvCurrentA;
  s.hvPowerKw = car.hvPowerKw;
  s.pedalCandidatePct = (lastPedalOk && (uint32_t)(now-lastPedalOk)<=FRESH_PEDAL_MS)
      ? car.acceleratorPedalCandidatePct : NAN;
  s.engineTorqueCandidateNm = (lastEngineTorqueOk && (uint32_t)(now-lastEngineTorqueOk)<=FRESH_GEARBOX_TORQUE_MS)
      ? car.engineTorqueCandidateNm : NAN;
  s.gearboxTorqueNm = (lastGearboxTorqueOk && (uint32_t)(now-lastGearboxTorqueOk)<=FRESH_GEARBOX_TORQUE_MS)
      ? car.gearboxTorqueNm : NAN;
  s.gearCan = (lastGearOk && (uint32_t)(now-lastGearOk)<=FRESH_GEAR_MS)
      ? car.gearCandidate : -1;
  s.glideStateValue=(uint8_t)glideTrialState;
  s.shadowWindowSeconds=algo.request==REQUEST_SPORT?15:7;
  BmwShadowWindow sw;
  s.shadowValid=bmwShadowMonitor.window(now,s.shadowWindowSeconds*1000UL,sw) &&
      (algo.request==REQUEST_SPORT ? sw.allSportIce : sw.allIceOff);
  s.shadowEvWindow=s.shadowValid && sw.allIceOff;
  s.shadowSportWindow=s.shadowValid && sw.allSportIce;
  s.shadowGrossKwh100=s.shadowValid?sw.grossKwh100:NAN;
  s.shadowRegenKwh100=s.shadowValid?sw.regenKwh100:NAN;
  s.shadowNetKwh100=s.shadowValid?sw.netKwh100:NAN;
  s.shadowPedalMeanPct=s.shadowValid?sw.pedalMeanPct:NAN;
  s.shadowPedalMaxPct=s.shadowValid?sw.pedalMaxPct:NAN;
  s.shadowTorque1MeanNm=s.shadowValid?sw.torque1MeanNm:NAN;
  s.shadowTorque2MeanNm=s.shadowValid?sw.torque2MeanNm:NAN;
  s.shadowPedalCount=s.shadowValid?sw.pedalN:0;
  s.shadowTorqueCount=s.shadowValid?sw.torqueN:0;
  // Not an automated decision: simply mark disagreement between *existing*
  // 3/5 kWh/100 km reference values applied to gross vs measured HV net.
  s.shadowNetOnlyEnter=s.shadowEvWindow &&
      sw.grossKwh100>EV_ECONOMY_ENTER_KWH100 &&
      sw.netKwh100<=EV_ECONOMY_ENTER_KWH100;
  s.shadowNetOnlyHold=s.shadowEvWindow &&
      sw.grossKwh100>EV_ECONOMY_EXIT_KWH100 &&
      sw.netKwh100<=EV_ECONOMY_EXIT_KWH100;
  s.odoKm = car.odo;
  s.cycleKm = algo.dCycle;
  s.urbanCycleKm = algo.urbanBudget.urbanKm(algo.dCycle);
  // Snapshot in the CAN/algorithm task; network task never reads CAN state.
  s.obsAmbientValid = bmwObs.ambient.fresh(now) && isfinite(bmwObs.ambient.c);
  s.obsAmbientC = s.obsAmbientValid ? bmwObs.ambient.c : NAN;
  s.obsAmbientRaw = s.obsAmbientValid ? (int16_t)bmwObs.ambient.raw : -1;
  s.fuelDayActive = bmwDailyFuel.active;
  s.fuelDayUl = bmwDailyFuel.fuelUl;
  s.fuelDayDistanceUnits = bmwDailyFuel.distanceUnits;
  s.dayKey = bmwDayStats.currentKey;
  s.dayWakeEpoch=dailyLastWakeEpoch;s.daySleepEpoch=wakeSleepEpoch;
  s.daySeenEpoch=wakeSeenEpoch;s.dayPauseSec=lastSessionPauseSec;
  s.dayPending=wakeProcessingPending;
  netCopyUtf8(s.dayDecision,sizeof(s.dayDecision),String(dailyDecisionReason));
  s.dayMovingMs = bmwDayStats.movingMs;
  const BmwDailyRecord day = bmwDayStats.snapshot(algo.dCycle,bmwDailyFuel.fuelUl);
  s.dayObservedKm = day.measuredMovingKm;
  s.dayHvDrawKwh = day.hvDrawKwh;
  s.dayHvChargeDriveKwh = day.hvChargeDriveKwh;
  s.dayHvRecoveryKwh=day.hvRecoveryKwh;
  s.dayHvIceChargeKwh=day.hvIceChargeKwh;
  s.dayHvUnknownKwh=day.hvUnknownKwh;
  s.dayHvDrawMovingKwh=day.hvDrawMovingKwh;
  s.dayHvDrawStoppedKwh=day.hvDrawStoppedKwh;
  s.dayHvDrawUnknownKwh=day.hvDrawUnknownKwh;
  s.dayEvIceoffKm=bmwEvDistance.km();
  s.dayEvClassifiedKm=bmwEvDistance.classifiedKm();
  s.dayEvUnknownKm=bmwEvDistance.unknownKm();
  s.dayEvIceoffPartial=bmwEvDistance.incomplete(algo.dCycle);
  s.dayTempMeanC=day.ambientMeanC;
  s.dayTempObservedMs=day.ambientObservedMs;
  s.dayStatsFlags = bmwDayStats.flags;
  s.archiveCount = bmwDayStats.archivedCount();
  s.archiveFull = bmwDayStats.full();
  // Rotate archive summaries through the already-authorised telemetry topic.
  // Server will later ingest these idempotently into SQLite.
  // No NVS access or CAN access occurs on the networking task.
  s.archiveRecordValid = s.archiveCount > 0;
  if (s.archiveRecordValid) {
    const uint16_t idx = (uint16_t)((now / 5000UL) % s.archiveCount);
    s.archiveRecord = bmwDayStats.history.days[idx];
  }
  s.trafficScore = algo.cTraffic;
  s.rpm = car.rpm;
  s.socTarget=algo.socTarget;s.eSoc=algo.eSoc;s.dTarget=bmwAdaptiveDay.active(lastCycleServiceDay)?bmwAdaptiveDay.budgetKm:algo.dTarget;
  s.vSport=algo.vSport;s.vSportNormal=algo.vSportNormal;
  s.vSportActive=launchEvActive?launchReleaseKmh:algo.vSport;
  s.launchActive=launchEvActive;
  s.vEv=algo.vEv;s.vMoving180=algo.vMoving180;
  s.p20=algo.p20;s.p3=algo.p3;s.jamScore=algo.jamScore;
  s.stops180=algo.nStop;s.hvAvg10=algo.hvDischargeAvg10;
  s.walletValid=bmwWalletPlan.valid;
  s.walletUnderFloor=bmwWalletPlan.valid && bmwWalletPlan.undersuppliedAtFloor;
  s.walletAvailableKwh=bmwWalletPlan.availableKwh;
  s.walletEvKwhKm=bmwWalletPlan.evKwhPerKm;
  s.walletEvKmMax=bmwWalletPlan.evKmUpperBound;
  s.walletEvFraction=bmwWalletPlan.requestedDistanceFraction;
  s.walletCapKmh=bmwWalletPlan.ordinarySportCapKmh;
  s.walletFloorFraction=bmwWalletPlan.trafficDistanceAtFloor;
  s.adaptiveEvLevel=bmwAdaptiveEv.caution;
  s.adaptiveSportLevel=bmwAdaptiveEv.sportCaution;
  s.adaptiveSportEarly=bmwAdaptiveEv.earlySport;
  s.adaptiveSportUseful=bmwAdaptiveEv.usefulSport;
  s.warmupActive=bmwWarmup.active;
  s.adaptiveEarly=bmwAdaptiveEv.earlyReversals;
  s.adaptiveUseful=bmwAdaptiveEv.usefulEv;
  s.iceOn=car.rpmValid && car.rpmRaw>100U;s.iceWarm=algo.iceWarm;s.thermalKnown=algo.thermalKnown;
  s.socFresh=car.socValid;s.odoFresh=car.odoValid;
  s.canFresh=lastAnyCanRx!=0 && (uint32_t)(now-lastAnyCanRx)<=5000UL;
  s.decisionReady=!wakeProcessingPending && vehicleSession==SESSION_AWAKE && car.speedValid && car.socValid && car.odoValid && car.rpmValid;
  s.speedValid = car.speedValid;
  s.socValid = isfinite(car.soc) && lastSocOk != 0 &&
      (uint32_t)(now-lastSocOk)<=60000UL;
  s.socAgeS = lastSocOk ? (uint32_t)(now-lastSocOk)/1000UL : 0xffffffffUL;
  s.hvValid = car.hvValid;
  s.hvCurrentValid = car.hvCurrentValid;
  s.powerEstimated = !car.hvValid && car.hvCurrentValid;
  s.displayHvKw = car.hvValid ? car.hvPowerKw :
      (car.hvCurrentValid ? -350.0f*car.hvCurrentA/1000.0f : NAN);
  s.rxSoc=rxSoc;s.rxOdo=rxOdo;s.rxRpmA5=rxRpmA5;
  s.rxRpmF3=rxRpmF3;s.rxHv=rxHv;s.rxFine=rxFine;
  DateTimeValue networkDt; getDateTime(networkDt);
  netCopyUtf8(s.clockSource,sizeof(s.clockSource),String(bmwClockSource));
  netCopyUtf8(s.clockText,sizeof(s.clockText),dateTimeText(networkDt));
  s.odoValid = isfinite(car.odo) && lastOdoOk != 0;
  s.odoAgeS = lastOdoOk ? (uint32_t)(now-lastOdoOk)/1000UL : 0xffffffffUL;
  s.rpmValid = car.rpmValid;
  String r = requestName();
  String t = trafficStateName();
  netCopyUtf8(s.request, sizeof(s.request), r);
  netCopyUtf8(s.traffic, sizeof(s.traffic), t);
  netCopyUtf8(s.reason, sizeof(s.reason), algo.reason);
  xQueueOverwrite(netQueue, &s);
}

static void netEscapeJson(const char* src, char* dst, size_t cap) {
  if (cap == 0) return;
  size_t i = 0;
  for (; *src && i + 2 < cap; ++src) {
    unsigned char c = (unsigned char)*src;
    if (c == '\\' || c == '"') {
      if (i + 3 >= cap) break;
      dst[i++] = '\\'; dst[i++] = (char)c;
    } else if (c < 0x20) {
      dst[i++] = ' ';
    } else {
      dst[i++] = (char)c;
    }
  }
  dst[i] = '\0';
}

static void netFmtFloat(char* dst, size_t cap, bool valid, float f, int decimals) {
  if (!valid || !isfinite(f)) { snprintf(dst, cap, "null"); return; }
  snprintf(dst, cap, decimals == 0 ? "%.0f" : "%.2f", (double)f);
}

// Shared scratch: only the MQTT task, synchronous publish, never ISR.
// Keep the 2.9.17 packet limit; allow space for all optional diagnostics.
static constexpr size_t BMW_MQTT_PACKET_CAP = 5120;
static constexpr size_t BMW_MQTT_SAMPLE_CAP = 5088;
static constexpr size_t BMW_MQTT_TRACE_CAP = 5088;
static constexpr size_t BMW_MQTT_CONTEXT_CAP = 3000;
static char bmwMqttJson[BMW_MQTT_SAMPLE_CAP];
static_assert(BMW_MQTT_TRACE_CAP <= sizeof(bmwMqttJson), "trace cap");
static_assert(BMW_MQTT_CONTEXT_CAP <= sizeof(bmwMqttJson), "context cap");
// MQTT_MAX_HEADER_SIZE=5, topic length prefix=2, topic=17 bytes.
static_assert(sizeof(bmwMqttJson)+5+2+sizeof("bmw/esp/telemetry")-1 <= BMW_MQTT_PACKET_CAP, "MQTT packet cap");
static bool netPublishSample(PubSubClient& mqtt, const NetSample& s) {
  char speed[20], rpm[20], soc[20], current[20], power[20], odo[20], cyc[20], ctr[20];
  char startLat[26], startLon[26], stopLat[26], stopLon[26];
  // Invalid startup fix: always publish null (prevents stale coordinates
  // after a new boot). A valid fix is frozen for the entire boot.
  if (s.startGpsValid && isfinite(s.startGpsLatitude) && isfinite(s.startGpsLongitude)) {
    snprintf(startLat,sizeof(startLat),"%.6f",s.startGpsLatitude);
    snprintf(startLon,sizeof(startLon),"%.6f",s.startGpsLongitude);
  } else {
    snprintf(startLat,sizeof(startLat),"null");
    snprintf(startLon,sizeof(startLon),"null");
  }
  if (s.lastStopGpsValid && isfinite(s.lastStopGpsLatitude) && isfinite(s.lastStopGpsLongitude)) {
    snprintf(stopLat,sizeof(stopLat),"%.6f",s.lastStopGpsLatitude);
    snprintf(stopLon,sizeof(stopLon),"%.6f",s.lastStopGpsLongitude);
  } else {
    snprintf(stopLat,sizeof(stopLat),"null");
    snprintf(stopLon,sizeof(stopLon),"null");
  }
  netFmtFloat(speed, sizeof(speed), s.speedValid, s.speedKmh, 2);
  if (s.rpmValid) snprintf(rpm, sizeof(rpm), "%u", (unsigned)s.rpm);
  else snprintf(rpm, sizeof(rpm), "null");
  netFmtFloat(soc, sizeof(soc), s.socValid, s.socPct, 2);
  netFmtFloat(current, sizeof(current), s.hvCurrentValid, s.hvCurrentA, 2);
  netFmtFloat(power, sizeof(power), (s.hvValid||s.powerEstimated), s.displayHvKw, 2);
  netFmtFloat(odo, sizeof(odo), s.odoValid, s.odoKm, 0);
  netFmtFloat(cyc, sizeof(cyc), true, s.cycleKm, 2);
  netFmtFloat(ctr, sizeof(ctr), true, s.trafficScore, 2);
  char reason[226], mode[40], traffic[44];
  netEscapeJson(s.reason, reason, sizeof(reason));
  netEscapeJson(s.request, mode, sizeof(mode));
  netEscapeJson(s.traffic, traffic, sizeof(traffic));

  char sTarget[24],eSoc[24],dTarget[24],vSport[24],vSportNormal[24],vSportActive[24],vEv[24],
       vMoving[24],p20[24],p3[24],jam[24],hvAvg[24];
  netFmtFloat(sTarget,sizeof(sTarget),true,s.socTarget,2);
  netFmtFloat(eSoc,sizeof(eSoc),true,s.eSoc,2);
  netFmtFloat(dTarget,sizeof(dTarget),true,s.dTarget,2);
  netFmtFloat(vSport,sizeof(vSport),true,s.vSport,2);
  netFmtFloat(vSportNormal,sizeof(vSportNormal),true,s.vSportNormal,2);
  netFmtFloat(vSportActive,sizeof(vSportActive),true,s.vSportActive,2);
  netFmtFloat(vEv,sizeof(vEv),true,s.vEv,2);
  netFmtFloat(vMoving,sizeof(vMoving),true,s.vMoving180,2);
  netFmtFloat(p20,sizeof(p20),true,s.p20,2);
  netFmtFloat(p3,sizeof(p3),true,s.p3,2);
  netFmtFloat(jam,sizeof(jam),true,s.jamScore,2);
  netFmtFloat(hvAvg,sizeof(hvAvg),isfinite(s.hvAvg10),s.hvAvg10,2);
  char* const payload = bmwMqttJson;
  constexpr size_t cap = BMW_MQTT_SAMPLE_CAP;
  int n = snprintf(payload, cap,
    "{\"fw\":\"%s\",\"reset_reason\":%d,\"mqtt_stack_min\":%lu,\"uptime_s\":%lu,\"speed_kmh\":%s,"
    "\"rpm\":%s,\"soc_pct\":%s,\"hv_a\":%s,\"hv_kw\":%s,"
    "\"odo_km\":%s,\"cycle_km\":%s,\"urban_cycle_km\":%.3f,\"c_traffic\":%s,"
    "\"soc_age_s\":%lu,\"odo_age_s\":%lu,\"hv_power_estimated\":%s,"
    "\"clock_source\":\"%s\",\"clock_local\":\"%s\","
    "\"start_gps_valid\":%s,\"start_latitude_deg\":%s,"
    "\"start_longitude_deg\":%s,\"start_gps_uptime_s\":%lu,"
    "\"start_gps_attempts\":%u,\"start_gps_result\":%u,\"start_gps_zero_seen\":%s,"
    "\"gps_last_stop_valid\":%s,\"gps_last_stop_latitude_deg\":%s,"
    "\"gps_last_stop_longitude_deg\":%s,\"gps_last_stop_uptime_s\":%lu,"
    "\"gps_last_stop_seq\":%lu,\"gps_stops_observed\":%lu,\"gps_stop_queries\":%lu,"
    "\"rx_soc\":%lu,\"rx_odo\":%lu,\"rx_rpm_a5\":%lu,"
    "\"rx_rpm_f3\":%lu,\"rx_hv\":%lu,\"rx_fine\":%lu,"
    "\"request\":\"%s\",\"traffic\":\"%s\",\"reason\":\"%s\","
    "\"soc_target_pct\":%s,\"e_soc_pct\":%s,\"d_target_km\":%s,"
    "\"v_sport_kmh\":%s,\"v_sport_normal_kmh\":%s,\"v_sport_active_kmh\":%s,"
    "\"launch_active\":%s,\"v_ev_kmh\":%s,\"v_moving_180_kmh\":%s,"
    "\"p20\":%s,\"p3\":%s,\"jam_score\":%s,\"hv_avg_10_kw\":%s,"
    "\"stops_180\":%u,\"ice_on\":%s,\"ice_warm\":%s,"
    "\"thermal_known\":%s,\"soc_fresh\":%s,\"odo_fresh\":%s,\"can_fresh\":%s,\"decision_ready\":%s,"
    "\"adaptive_ev_level\":%u,\"adaptive_ev_extra_ms\":%u,"
    "\"adaptive_ev_early\":%u,\"adaptive_ev_useful\":%u,"
    "\"adaptive_sport_level\":%u,\"adaptive_sport_early\":%u,"
    "\"adaptive_sport_useful\":%u,\"warmup_active\":%s}",
    FW_VERSION, bmwBootResetReason,
    (unsigned long)uxTaskGetStackHighWaterMark(nullptr), (unsigned long)s.upSec, speed, rpm, soc,
    current, power, odo, cyc, (double)s.urbanCycleKm, ctr,
    (unsigned long)s.socAgeS,(unsigned long)s.odoAgeS,
    s.powerEstimated ? "true":"false",s.clockSource,s.clockText,
    s.startGpsValid ? "true":"false",startLat,startLon,
    (unsigned long)s.startGpsCapturedAtS,
    (unsigned)s.startGpsAttempts,(unsigned)s.startGpsResult,
    s.startGpsZeroSeen ? "true" : "false",
    s.lastStopGpsValid ? "true" : "false",stopLat,stopLon,
    (unsigned long)s.lastStopGpsCapturedAtS,
    (unsigned long)s.lastStopGpsSeq,
    (unsigned long)s.gpsStopsObserved,(unsigned long)s.gpsStopQueries,
    (unsigned long)s.rxSoc,(unsigned long)s.rxOdo,
    (unsigned long)s.rxRpmA5,(unsigned long)s.rxRpmF3,
    (unsigned long)s.rxHv,(unsigned long)s.rxFine,
    mode, traffic, reason,
    sTarget,eSoc,dTarget,vSport,vSportNormal,vSportActive,
    s.launchActive?"true":"false",vEv,vMoving,p20,p3,jam,hvAvg,
    (unsigned)s.stops180,(s.rpmValid?(s.iceOn?"true":"false"):"null"),s.iceWarm?"true":"false",
    s.thermalKnown?"true":"false",s.socFresh?"true":"false",
    s.odoFresh?"true":"false",s.canFresh?"true":"false",
    s.decisionReady?"true":"false",
    (unsigned)s.adaptiveEvLevel,(unsigned)s.adaptiveEvLevel*BmwAdaptiveEv::STEP_MS,
    (unsigned)s.adaptiveEarly,(unsigned)s.adaptiveUseful,
    (unsigned)s.adaptiveSportLevel,(unsigned)s.adaptiveSportEarly,
    (unsigned)s.adaptiveSportUseful,s.warmupActive?"true":"false");
  if (n < 0 || n >= (int)cap) {++netTelemetryTooLargeCount;return false;}
  // Same metric as local ESP32 dashboard: liters divided by D_cycle
  // (0x2BB fine distance corrected by 0x330), NOT by raw fine-only km.
  const float dayAvg=(s.fuelDayActive && isfinite(s.cycleKm) && s.cycleKm>0.02f)
    ? (float)((double)s.fuelDayUl/10000.0/(double)s.cycleKm):NAN;
  char avgBuf[22];netFmtFloat(avgBuf,sizeof(avgBuf),isfinite(dayAvg),dayAvg,2);
  char ambBuf[22],ambRawBuf[16];
  netFmtFloat(ambBuf,sizeof(ambBuf),s.obsAmbientValid,s.obsAmbientC,2);
  if(s.obsAmbientValid)snprintf(ambRawBuf,sizeof(ambRawBuf),"%d",(int)s.obsAmbientRaw);
  else snprintf(ambRawBuf,sizeof(ambRawBuf),"null");
  // Extend the existing normal MQTT telemetry: BMW Live does not need
  // another topic or any broker ACL changes.
  const int a=snprintf(payload+n-1,cap-(size_t)(n-1),
    ",\"fuel_day_active\":%s,\"fuel_day_l\":%.4f,"
    "\"fuel_day_km\":%.3f,\"fuel_day_l100\":%s,"
    "\"obs_ambient_c\":%s,\"obs_ambient_raw\":%s}",
    s.fuelDayActive?"true":"false",(double)s.fuelDayUl/1000000.0,
    (double)s.fuelDayDistanceUnits/100000.0,avgBuf,ambBuf,ambRawBuf);
  if(a<0 || (size_t)a>=cap-(size_t)(n-1)){++netTelemetryTooLargeCount;return false;}
  // Append the only cycle speed average: km covered while monitored /
  // time actually moving; stop lights and parked time do not count.
  const double hoursMoving = (double)s.dayMovingMs / 3600000.0;
  const double movingSpeed = hoursMoving > 0.00027778
    ? (double)s.dayObservedKm / hoursMoving : NAN;
  char dayAvgBuf[24];
  if (isfinite(movingSpeed)) snprintf(dayAvgBuf,sizeof(dayAvgBuf),"%.2f",movingSpeed);
  else snprintf(dayAvgBuf,sizeof(dayAvgBuf),"null");
  const size_t used=strlen(payload);
  const int b=snprintf(payload+used-1,cap-(used-1),
    ",\"day_key\":%ld,\"day_moving_s\":%lu,\"day_avg_moving_kmh\":%s,"
    "\"day_stats_partial\":%s,\"day_stats_gaps\":%s,"
    "\"day_archive_count\":%u,\"day_archive_full\":%s,\"day_hv_out_kwh\":%.4f,\"day_hv_in_drive_kwh\":%.4f,"
    "\"day_hv_recovery_kwh\":%.4f,\"day_hv_ice_charge_kwh\":%.4f,\"day_hv_unknown_kwh\":%.4f,"
    "\"day_charge_split_partial\":%s,\"day_energy_partial\":%s,\"day_hv_gaps\":%s}",
    (long)s.dayKey,(unsigned long)(s.dayMovingMs/1000UL),dayAvgBuf,
    (s.dayStatsFlags&BMW_STATS_PARTIAL)?"true":"false",
    (s.dayStatsFlags&BMW_STATS_CAN_GAPS)?"true":"false",
    (unsigned)s.archiveCount,s.archiveFull?"true":"false",
    (double)s.dayHvDrawKwh,(double)s.dayHvChargeDriveKwh,
    (double)s.dayHvRecoveryKwh,(double)s.dayHvIceChargeKwh,(double)s.dayHvUnknownKwh,
    (s.dayStatsFlags&BMW_STATS_CLASS_PARTIAL)?"true":"false",
    (s.dayStatsFlags&BMW_STATS_ENERGY_PARTIAL)?"true":"false",
    (s.dayStatsFlags&BMW_STATS_HV_GAPS)?"true":"false");
  if (b<0 || (size_t)b>=cap-(used-1)) {++netTelemetryTooLargeCount;return false;}
  // 2.7.21 gross electric consumption /100 km plus temperature and HV discharge split.
  char electricBuf[24], tempMeanBuf[24];
  if(isfinite(s.dayHvDrawKwh) && isfinite(s.cycleKm) && s.cycleKm>0.02f)
    snprintf(electricBuf,sizeof(electricBuf),"%.2f",(double)s.dayHvDrawKwh*100.0/(double)s.cycleKm);
  else snprintf(electricBuf,sizeof(electricBuf),"null");
  if(isfinite(s.dayTempMeanC))snprintf(tempMeanBuf,sizeof(tempMeanBuf),"%.2f",(double)s.dayTempMeanC);
  else snprintf(tempMeanBuf,sizeof(tempMeanBuf),"null");
  const size_t usedNew=strlen(payload);
  const int k=snprintf(payload+usedNew-1,cap-(usedNew-1),
    ",\"day_hv_draw_moving_kwh\":%.4f,\"day_hv_draw_stopped_kwh\":%.4f,"
    "\"day_hv_draw_unknown_kwh\":%.4f,\"day_hv_gross_kwh_100\":%s,"
    "\"day_temp_mean_c\":%s,\"day_temp_observed_s\":%lu,"
    "\"day_draw_split_partial\":%s,\"day_temp_partial\":%s}",
    (double)s.dayHvDrawMovingKwh,(double)s.dayHvDrawStoppedKwh,
    (double)s.dayHvDrawUnknownKwh,electricBuf,tempMeanBuf,
    (unsigned long)(s.dayTempObservedMs/1000UL),
    (s.dayStatsFlags&BMW_STATS_DRAW_PARTIAL)?"true":"false",
    (s.dayStatsFlags&BMW_STATS_TEMP_PARTIAL)?"true":"false");
  if(k<0 || (size_t)k>=cap-(usedNew-1)){++netTelemetryTooLargeCount;return false;}
  // 2.7.28: cumulative RPM=0 distance, measured on the ESP rather than
  // reconstructed from sparse MQTT samples. No new topic or network task.
  const size_t evTail=strlen(payload);
  const int e=snprintf(payload+evTail-1,cap-(evTail-1),
      ",\"day_ev_iceoff_km\":%.5f,\"day_ev_classified_km\":%.5f,"
      "\"day_ev_unknown_km\":%.5f,\"day_ev_iceoff_partial\":%s}",
      (double)s.dayEvIceoffKm,(double)s.dayEvClassifiedKm,
      (double)s.dayEvUnknownKm,s.dayEvIceoffPartial?"true":"false");
  if(e<0 || (size_t)e>=cap-(evTail-1)){++netTelemetryTooLargeCount;return false;}
  // 2.7.30: CAN gear and both torque candidates always travel in normal 1-Hz
  // telemetry (also persisted as JSON by the desktop). Never substitute 0
  // for missing/invalid CAN data. Unrelated day/archive counters are intact.
  char t1Always[22],t2Always[22],gearAlways[8];
  netFmtFloat(t1Always,sizeof(t1Always),isfinite(s.engineTorqueCandidateNm),s.engineTorqueCandidateNm,2);
  netFmtFloat(t2Always,sizeof(t2Always),isfinite(s.gearboxTorqueNm),s.gearboxTorqueNm,2);
  if(s.gearCan>=1 && s.gearCan<=8)snprintf(gearAlways,sizeof(gearAlways),"%d",(int)s.gearCan);
  else snprintf(gearAlways,sizeof(gearAlways),"null");
  const size_t gTail=strlen(payload);
  const int g=snprintf(payload+gTail-1,cap-(gTail-1),
    ",\"gear_can\":%s,\"engine_torque_candidate_nm\":%s,\"gearbox_torque_nm\":%s}",
    gearAlways,t1Always,t2Always);
  if(g<0 || (size_t)g>=cap-(gTail-1)){++netTelemetryTooLargeCount;return false;}
  // 2.7.26 wallet diagnostics on existing telemetry topic (no new ACL/topic).
  char walletE[22],walletC[22],walletKm[22],walletF[22],walletCap[22],walletFloor[22];
  netFmtFloat(walletE,sizeof(walletE),isfinite(s.walletAvailableKwh),s.walletAvailableKwh,2);
  netFmtFloat(walletC,sizeof(walletC),isfinite(s.walletEvKwhKm),s.walletEvKwhKm,2);
  netFmtFloat(walletKm,sizeof(walletKm),isfinite(s.walletEvKmMax),s.walletEvKmMax,2);
  netFmtFloat(walletF,sizeof(walletF),isfinite(s.walletEvFraction),s.walletEvFraction,2);
  netFmtFloat(walletCap,sizeof(walletCap),isfinite(s.walletCapKmh),s.walletCapKmh,2);
  netFmtFloat(walletFloor,sizeof(walletFloor),isfinite(s.walletFloorFraction),s.walletFloorFraction,2);
  const size_t walletTail=strlen(payload);
  const int w=snprintf(payload+walletTail-1,cap-(walletTail-1),
      ",\"energy_wallet_valid\":%s,\"energy_wallet_under_floor\":%s,"
      "\"energy_wallet_available_kwh\":%s,\"energy_wallet_ev_kwh_km\":%s,"
      "\"energy_wallet_ev_km_max\":%s,\"energy_wallet_ev_fraction\":%s,"
      "\"energy_wallet_speed_cap\":%s,\"energy_wallet_traffic_floor_frac\":%s}",
      s.walletValid?"true":"false",s.walletUnderFloor?"true":"false",
      walletE,walletC,walletKm,walletF,walletCap,walletFloor);
  if(w<0 || (size_t)w>=cap-(walletTail-1)){++netTelemetryTooLargeCount;return false;}
  // One archived record per ~5 seconds; replay makes connectivity gaps safe
  // until the separate server-side acknowledgement feature is deployed.
  if (s.archiveRecordValid) {
    const BmwDailyRecord& q=s.archiveRecord;
    const float speed=q.movingAvgKmh(), l100=q.fuelL100();
    char av[24],fc[24],out[24],in[24],recov[24],ice[24],unknown[24];
    char drawM[24],drawS[24],drawU[24],electric[24],temp[24];
    auto numText=[](char* dst,size_t n,float val){
      if(isfinite(val))snprintf(dst,n,"%.4f",(double)val);
      else snprintf(dst,n,"null");
    };
    numText(drawM,sizeof(drawM),q.hvDrawMovingKwh);
    numText(drawS,sizeof(drawS),q.hvDrawStoppedKwh);
    numText(drawU,sizeof(drawU),q.hvDrawUnknownKwh);
    numText(electric,sizeof(electric),q.electricGrossKwh100());
    numText(temp,sizeof(temp),q.ambientMeanC);
    if(isfinite(q.hvDrawKwh))snprintf(out,sizeof(out),"%.4f",(double)q.hvDrawKwh);
    else snprintf(out,sizeof(out),"null");
    if(isfinite(q.hvChargeDriveKwh))snprintf(in,sizeof(in),"%.4f",(double)q.hvChargeDriveKwh);
    else snprintf(in,sizeof(in),"null");
    if(isfinite(q.hvRecoveryKwh))snprintf(recov,sizeof(recov),"%.4f",(double)q.hvRecoveryKwh);
    else snprintf(recov,sizeof(recov),"null");
    if(isfinite(q.hvIceChargeKwh))snprintf(ice,sizeof(ice),"%.4f",(double)q.hvIceChargeKwh);
    else snprintf(ice,sizeof(ice),"null");
    if(isfinite(q.hvUnknownKwh))snprintf(unknown,sizeof(unknown),"%.4f",(double)q.hvUnknownKwh);
    else snprintf(unknown,sizeof(unknown),"null");
    if(isfinite(speed))snprintf(av,sizeof(av),"%.2f",(double)speed);
    else snprintf(av,sizeof(av),"null");
    if(isfinite(l100))snprintf(fc,sizeof(fc),"%.2f",(double)l100);
    else snprintf(fc,sizeof(fc),"null");
    const size_t tail=strlen(payload);
    const int c=snprintf(payload+tail-1,cap-(tail-1),
      ",\"day_archive_record\":{\"day_key\":%ld,\"distance_km\":%.3f,"
      "\"moving_s\":%lu,\"mean_moving_kmh\":%s,\"fuel_l\":%.4f,"
      "\"consumption_l100\":%s,\"partial\":%s,\"can_gaps\":%s,\"hv_out_kwh\":%s,\"hv_in_drive_kwh\":%s,"
      "\"hv_recovery_kwh\":%s,\"hv_ice_charge_kwh\":%s,\"hv_unknown_kwh\":%s,\"charge_split_partial\":%s,"
      "\"energy_partial\":%s,\"hv_gaps\":%s,"
      "\"hv_draw_moving_kwh\":%s,\"hv_draw_stopped_kwh\":%s,"
      "\"hv_draw_unknown_kwh\":%s,\"electric_gross_kwh_100\":%s,"
      "\"temp_mean_c\":%s,\"temp_observed_s\":%lu,"
      "\"draw_split_partial\":%s,\"temp_partial\":%s}}",
      (long)q.dayKey,(double)q.distanceKm,(unsigned long)(q.movingMs/1000UL),av,
      (double)q.fuelUl/1000000.0,fc,
      (q.flags&BMW_STATS_PARTIAL)?"true":"false",
      (q.flags&BMW_STATS_CAN_GAPS)?"true":"false",out,in,
      recov,ice,unknown,(q.flags&BMW_STATS_CLASS_PARTIAL)?"true":"false",
      (q.flags&BMW_STATS_ENERGY_PARTIAL)?"true":"false",
      (q.flags&BMW_STATS_HV_GAPS)?"true":"false",
      drawM,drawS,drawU,electric,temp,(unsigned long)(q.ambientObservedMs/1000UL),
      (q.flags&BMW_STATS_DRAW_PARTIAL)?"true":"false",
      (q.flags&BMW_STATS_TEMP_PARTIAL)?"true":"false");
    if(c<0 || (size_t)c>=cap-(tail-1)) {++netTelemetryTooLargeCount;return false;}
  }
  // Observational 2.7.29 fields on the existing topic. null means stale,
  // too short, a CAN gap, ICE/mode change, or speed below existing 20 km/h.
  char pedal[22],gross[22],regen[22],net[22];
  char pedalAvg[22],pedalMax[22],t1Avg[22],t2Avg[22];
  netFmtFloat(pedal,sizeof(pedal),isfinite(s.pedalCandidatePct),s.pedalCandidatePct,2);
  netFmtFloat(gross,sizeof(gross),s.shadowValid,s.shadowGrossKwh100,2);
  netFmtFloat(regen,sizeof(regen),s.shadowValid,s.shadowRegenKwh100,2);
  netFmtFloat(net,sizeof(net),s.shadowValid,s.shadowNetKwh100,2);
  netFmtFloat(pedalAvg,sizeof(pedalAvg),s.shadowValid,s.shadowPedalMeanPct,2);
  netFmtFloat(pedalMax,sizeof(pedalMax),s.shadowValid,s.shadowPedalMaxPct,2);
  netFmtFloat(t1Avg,sizeof(t1Avg),s.shadowValid,s.shadowTorque1MeanNm,2);
  netFmtFloat(t2Avg,sizeof(t2Avg),s.shadowValid,s.shadowTorque2MeanNm,2);
  const size_t shTail=strlen(payload);
  const int sh=snprintf(payload+shTail-1,cap-(shTail-1),
    ",\"pedal_candidate_pct\":%s,\"shadow_window_s\":%u,"
    "\"shadow_ev_valid\":%s,\"shadow_sport_valid\":%s,\"shadow_gross_kwh100\":%s,"
    "\"shadow_regen_kwh100\":%s,\"shadow_net_kwh100\":%s,"
    "\"shadow_pedal_avg_pct\":%s,\"shadow_pedal_max_pct\":%s,"
    "\"shadow_torque1_avg_nm\":%s,\"shadow_torque2_avg_nm\":%s,"
    "\"shadow_pedal_n\":%u,\"shadow_torque_n\":%u,"
    "\"shadow_net_only_enter\":%s,\"shadow_net_only_hold\":%s,"
    "\"glide_trial_state_id\":%u}",
    pedal,(unsigned)s.shadowWindowSeconds,
    s.shadowEvWindow?"true":"false",s.shadowSportWindow?"true":"false",
    gross,regen,net,pedalAvg,pedalMax,t1Avg,t2Avg,
    (unsigned)s.shadowPedalCount,(unsigned)s.shadowTorqueCount,
    s.shadowNetOnlyEnter?"true":"false",s.shadowNetOnlyHold?"true":"false",
    (unsigned)s.glideStateValue);
  // Never sacrifice the established 2.7.28 packet or the rotating 45-day
  // archive record to optional experimental diagnostics. Oversize samples
  // still publish all pre-existing fields, with the original closing brace.
  if(sh<0 || (size_t)sh>=cap-(shTail-1)) {
    ++netOptionalDroppedCount;
    payload[shTail-1]='}';
    payload[shTail]='\0';
  }
  // Optional daily diagnostics; never replace the established telemetry.
  const size_t dayTail=strlen(payload);
  if(dayTail>0 && payload[dayTail-1]=='}') {
    const int d=snprintf(payload+dayTail-1,cap-dayTail+1,
      ",\"day_pending\":%s,\"day_decision\":\"%s\",\"day_wake_epoch\":%lu,"
      "\"day_sleep_epoch\":%lu,\"day_seen_epoch\":%lu,\"day_pause_s\":%lu}",
      s.dayPending?"true":"false",s.dayDecision,(unsigned long)s.dayWakeEpoch,
      (unsigned long)s.daySleepEpoch,(unsigned long)s.daySeenEpoch,(unsigned long)s.dayPauseSec);
    if(d<0 || (size_t)d>=cap-dayTail+1) {
      payload[dayTail-1]='}';payload[dayTail]='\0';
    }
  }
  // Weather/calendar are transmitted in a SEPARATE, small packet on the
  // SAME telemetry topic. The large legacy 1-Hz packet stays unchanged.
  // Older dashboards ignore that packet (it deliberately has no "fw").
  const bool published=mqtt.publish(NET_TELEMETRY_TOPIC,payload,false);
  if(!published)++netTelemetryPublishFailCount;
  return published;
}

// Shadow 2.8.3 -- an independent MQTT context packet avoids the 3930-byte
// legacy telemetry ceiling. It contains NO "fw" key by design: dashboards
// predating 2.8.3 safely ignore it rather than replacing all live CAN values.
// This function runs ONLY in the low-priority network task (never LIN ISR).
static bool netPublishCycleContext(PubSubClient& mqtt,const NetSample& s) {
  const BmwCycleContext ctx=bmwContextForDayKey(s.dayKey);
  const bool hasStop=s.lastStopGpsValid && isfinite(s.lastStopGpsLatitude) && isfinite(s.lastStopGpsLongitude);
  const bool hasStart=s.startGpsValid && isfinite(s.startGpsLatitude) && isfinite(s.startGpsLongitude);
  const double lat=hasStop?s.lastStopGpsLatitude:s.startGpsLatitude;
  const double lon=hasStop?s.lastStopGpsLongitude:s.startGpsLongitude;
  const uint32_t gpsAt=hasStop?s.lastStopGpsCapturedAtS:s.startGpsCapturedAtS;
  const uint32_t gpsMaxAgeS=(hasStop && s.speedValid && isfinite(s.speedKmh) &&
      s.speedKmh<=1.5f)?43200UL:1200UL; // parked: same GPS fix remains usable
  const bool gpsFresh=(hasStop||hasStart) && s.upSec>=gpsAt && s.upSec-gpsAt<=gpsMaxAgeS;
  const BmwWeatherReading& wx=bmwWeatherLatest;
  // The geocoded locality is a display/statistics label, not a weather gate.
  // A new GPS point far from the weather sample invalidates the old weather.
  const bool gpsMatchesWeather=(hasStop||hasStart) &&
      bmwCityDistanceKm(lat,lon,wx.lat,wx.lon)<=15.0f;
  const bool weatherFresh=wx.valid && gpsMatchesWeather &&
      gpsFresh && s.upSec>=wx.lastOkUptimeMs/1000UL && s.upSec-wx.lastOkUptimeMs/1000UL<=3600UL;
  const bool cachedCity=gpsFresh && bmwGeocodeCacheValid &&
      bmwCityDistanceKm(lat,lon,bmwGeocodeCacheLat,bmwGeocodeCacheLon)<1.0f;
  const char* zone=weatherFresh?wx.urbanZone:(cachedCity?bmwGeocodeCacheName:"UNKNOWN");
  char wt[24],wp[24],wr[24],ws[24],wc[24],ww[24];
  netFmtFloat(wt,sizeof(wt),weatherFresh,wx.temperatureC,2);
  netFmtFloat(wp,sizeof(wp),weatherFresh,wx.precipitation15mMm,3);
  netFmtFloat(wr,sizeof(wr),weatherFresh,wx.rain15mMm,3);
  netFmtFloat(ws,sizeof(ws),weatherFresh,wx.snowfall15mCm,3);
  netFmtFloat(wc,sizeof(wc),weatherFresh,wx.cloudCoverPct,1);
  netFmtFloat(ww,sizeof(ww),weatherFresh,wx.windSpeedKmh,1);
  // Independently publishable context packet, never appended to the full
  // archive records, CAN diagnostics and LIN measurement. Avoid String heap.
  char* const payload = bmwMqttJson;
  constexpr size_t cap = BMW_MQTT_CONTEXT_CAP;
  const int n=snprintf(payload,cap,
    "{\"kind\":\"cycle_context\",\"schema\":1,\"fw_context\":\"%s\","
    "\"day_key\":%ld,\"context_uptime_s\":%lu,"
    "\"cycle_weekday\":%u,\"cycle_weekend\":%s,\"cycle_working\":%s,\"cycle_holiday\":%s,"
    "\"cycle_holiday_name\":\"%s\",\"urban_zone\":\"%s\","
    "\"context_gps_valid\":%s,\"context_gps_age_s\":%lu,"
    "\"weather_source\":\"open-meteo-current-15min\",\"weather_valid\":%s,"
    "\"weather_seq\":%lu,\"weather_observed_unix\":%lu,"
    "\"weather_urban_zone\":\"%s\",\"weather_temperature_c\":%s,"
    "\"weather_code\":%d,\"weather_precip_15min_mm\":%s,"
    "\"weather_rain_15min_mm\":%s,\"weather_snowfall_15min_cm\":%s,"
    "\"weather_cloud_pct\":%s,\"weather_wind_kmh\":%s,"
    "\"weather_latitude_deg\":%.6f,\"weather_longitude_deg\":%.6f,"
    "\"weather_state\":\"%s\",\"weather_http_code\":%d,\"weather_attempt_count\":%lu,"
    "\"weather_failure_count\":%lu,\"geocode_failure_count\":%lu,"
    "\"wx_dns\":%d,\"wx_ip\":\"%s\",\"wx_dns_ms\":%lu,\"wx_http\":%d,\"wx_tls\":%d,\"wx_tls_text\":\"%s\",\"wx_heap\":%lu,\"wx_largest\":%lu,\"wx_heap_after\":%lu,\"wx_largest_after\":%lu,\"wx_epoch\":%lu,\"wx_get_ms\":%lu,\"wx_stack\":%lu,"
    "\"geo_dns\":%d,\"geo_ip\":\"%s\",\"geo_dns_ms\":%lu,\"geo_http\":%d,\"geo_tls\":%d,\"geo_tls_text\":\"%s\",\"geo_heap\":%lu,\"geo_largest\":%lu,\"geo_heap_after\":%lu,\"geo_largest_after\":%lu,\"geo_epoch\":%lu,\"geo_get_ms\":%lu,\"geo_stack\":%lu,"
    "\"mqtt_telemetry_oversize\":%lu,\"mqtt_telemetry_publish_fail\":%lu,"
    "\"mqtt_optional_dropped\":%lu,\"mqtt_context_publish_fail\":%lu}",
    FW_VERSION,(long)s.dayKey,(unsigned long)s.upSec,
    (unsigned)ctx.weekday,ctx.weekend?"true":"false",(!ctx.weekend&&!ctx.holiday)?"true":"false",ctx.holiday?"true":"false",
    ctx.holidayName,zone,gpsFresh?"true":"false",gpsFresh?(unsigned long)(s.upSec-gpsAt):0UL,
    weatherFresh?"true":"false",(unsigned long)wx.seq,(unsigned long)wx.observedUnix,
    wx.urbanZone,wt,weatherFresh?(int)wx.weatherCode:-1,wp,wr,ws,wc,ww,
    weatherFresh?wx.lat:0.0,weatherFresh?wx.lon:0.0,
    bmwWeatherState,bmwWeatherHttpCode,(unsigned long)bmwWeatherAttemptCount,
    (unsigned long)bmwWeatherFailureCount,(unsigned long)bmwGeocodeFailureCount,
    bmwWxDiag.dns,bmwWxDiag.ip,(unsigned long)bmwWxDiag.dnsMs,bmwWxDiag.http,bmwWxDiag.tls,bmwWxDiag.tlsText,(unsigned long)bmwWxDiag.heap,(unsigned long)bmwWxDiag.largest,(unsigned long)bmwWxDiag.heapAfter,(unsigned long)bmwWxDiag.largestAfter,(unsigned long)bmwWxDiag.epoch,(unsigned long)bmwWxDiag.getMs,(unsigned long)bmwWxDiag.stack,
    bmwGeoDiag.dns,bmwGeoDiag.ip,(unsigned long)bmwGeoDiag.dnsMs,bmwGeoDiag.http,bmwGeoDiag.tls,bmwGeoDiag.tlsText,(unsigned long)bmwGeoDiag.heap,(unsigned long)bmwGeoDiag.largest,(unsigned long)bmwGeoDiag.heapAfter,(unsigned long)bmwGeoDiag.largestAfter,(unsigned long)bmwGeoDiag.epoch,(unsigned long)bmwGeoDiag.getMs,(unsigned long)bmwGeoDiag.stack,
    (unsigned long)netTelemetryTooLargeCount,(unsigned long)netTelemetryPublishFailCount,
    (unsigned long)netOptionalDroppedCount,(unsigned long)netContextPublishFailCount);
  if(n<0 || n>=(int)cap)return false;
  const bool published=mqtt.publish(NET_TELEMETRY_TOPIC,payload,false);
  if(!published)++netContextPublishFailCount;
  return published;
}

// Implemented in BMW_RemoteOTA.h (included after networking + LED).
static void remoteOtaOnMqtt(char* topic, uint8_t* payload, unsigned int length);
static void remoteOtaNetworkTick(PubSubClient& mqtt, WiFiClientSecure& mqttTls);
// Implemented in BMW_RemoteLIN.h (included after LIN3).
static void remoteLinOnMqtt(char* topic, uint8_t* payload, unsigned int length);
static void remoteLinNetworkTick(PubSubClient& mqtt);
static void networkCombinedOnMqtt(char* topic, uint8_t* payload, unsigned int length) {
  if (strcmp(topic, "bmw/esp/lin/cmd") == 0) remoteLinOnMqtt(topic, payload, length);
  else if(strcmp(topic,CAN10_CMD_TOPIC)==0) can10OnMqtt(topic,payload,length);
  else remoteOtaOnMqtt(topic, payload, length);
}


static void logicTraceNetworkTick(PubSubClient& mqtt);
static void networkTask(void*) {
  netStateValue = NET_STARTING;
  Preferences np;
  if (!np.begin("bmwnet", true)) {
    netStateValue = NET_NEED_MQTT_PASSWORD;
    vTaskDelete(nullptr); return;
  }
  String ssid = np.getString("ssid", NET_DEFAULT_SSID);
  String wifiPass = np.getString("wpass", NET_DEFAULT_WIFI_PASSWORD);
  String mqttPass = np.getString("mpass", "");
  np.end();
  if (ssid.isEmpty() || mqttPass.isEmpty()) {
    netStateValue = NET_NEED_MQTT_PASSWORD;
    vTaskDelete(nullptr); return;
  }

  // Wi-Fi AP+STA was enabled in setupWeb() from boot. AP may change channel
  // when STA associates to the hotspot; its browser clients can reconnect.
  WiFiClientSecure tls;
  tls.setCACert(NET_LE_ROOTS);
  PubSubClient mqtt(tls);
  mqtt.setServer(NET_HOST, NET_PORT);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(6);
  mqtt.setBufferSize(BMW_MQTT_PACKET_CAP);
  mqtt.setCallback(networkCombinedOnMqtt);

  char clientId[32];
  snprintf(clientId, sizeof(clientId), "bmw-c6-%06lx",
           (unsigned long)(ESP.getEfuseMac() & 0xFFFFFFULL));

  bool ntpStarted = false;
  NetSample weatherCandidate={};
  bool weatherCandidateValid=false;
  bool firstContextPacket=true;
  uint32_t lastContextPacketMs=0;
  for (;;) {
    if (netReloadConfigRequested) {
      netReloadConfigRequested = false;
      Preferences updated;
      if (updated.begin("bmwnet", true)) {
        ssid = updated.getString("ssid", NET_DEFAULT_SSID);
        wifiPass = updated.getString("wpass", NET_DEFAULT_WIFI_PASSWORD);
        mqttPass = updated.getString("mpass", "");
        updated.end();
      }
      mqtt.disconnect();
      tls.stop();
      netMqttConnected = false;
      WiFi.disconnect(false, false); // keep AP and saved NVS settings
      ntpStarted = false;
      if (ssid.isEmpty() || mqttPass.isEmpty()) {
        netStateValue = NET_NEED_MQTT_PASSWORD;
        vTaskDelay(pdMS_TO_TICKS(1000));
        continue;
      }
    }

    // Keep the signed local OTA upload responsive: no new network handshake
    // and no MQTT publishes while the HTTP upload is in progress.
    if (otaUploadInProgress || otaRestartAtMs != 0) {
      if (mqtt.connected()) mqtt.disconnect();
      tls.stop();
      netMqttConnected = false;
      vTaskDelay(pdMS_TO_TICKS(250));
      continue;
    }

    if (WiFi.status() != WL_CONNECTED) {
      netMqttConnected = false;
      mqtt.disconnect();
      tls.stop();
      netStateValue = NET_WIFI_CONNECT;
      WiFi.begin(ssid.c_str(), wifiPass.c_str());
      const uint32_t start = millis();
      while (WiFi.status() != WL_CONNECTED &&
             (uint32_t)(millis() - start) < 15000UL) {
        vTaskDelay(pdMS_TO_TICKS(250));
      }
      if (WiFi.status() != WL_CONNECTED) {
        netStateValue = NET_WIFI_RETRY;
        vTaskDelay(pdMS_TO_TICKS(5000));
        continue;
      }
      ntpStarted = false;
    }

    // TLS validation needs a trustworthy wall clock. This NEVER updates the
    // vehicle algorithm's separate getDateTime() STUB.
    if (time(nullptr) < 1730000000) {
      netStateValue = NET_TIME_SYNC;
      if (!ntpStarted) {
        configTime(0, 0, "pool.ntp.org", "time.google.com");
        ntpStarted = true;
      }
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    if (!mqtt.connected()) {
      netMqttConnected = false;
      netStateValue = NET_MQTT_CONNECT;
      if (!mqtt.connect(clientId, NET_MQTT_USER, mqttPass.c_str(),
                        NET_STATUS_TOPIC, 1, true, "offline")) {
        netStateValue = NET_MQTT_RETRY;
        tls.stop();
        vTaskDelay(pdMS_TO_TICKS(5000));
        continue;
      }
      mqtt.subscribe("bmw/esp/ota/cmd", 1);
      mqtt.subscribe("bmw/esp/lin/cmd", 0);
      mqtt.subscribe(CAN10_CMD_TOPIC,0);
      mqtt.publish(NET_STATUS_TOPIC, "online", true);
      mqtt.publish("bmw/test", "BMW ESP32 ONLINE", false); // NET2 test beacon
      netMqttConnected = true;
      netStateValue = NET_ONLINE;
      firstContextPacket=true;
    }

    mqtt.loop();
    // Downloading HTTPS runs only in this network task, never in CAN loop.
    remoteOtaNetworkTick(mqtt, tls);
    remoteLinNetworkTick(mqtt);
    linTraceNetworkTick(mqtt);
    linMeterNetworkTickCurrent(mqtt);
    can10NetworkTick(mqtt);
    logicTraceNetworkTick(mqtt);
    if (!mqtt.connected()) {
      netMqttConnected = false;
      netStateValue = NET_MQTT_RETRY;
      continue;
    }

    NetSample sample;
    // No 100-ms sleep while streaming high-rate edge data.
    const TickType_t waitTicks=(linTraceActive || linTraceBuffered() || can10Active || can10Buffered()) ? pdMS_TO_TICKS(3) : pdMS_TO_TICKS(20);
    if (xQueueReceive(netQueue, &sample, waitTicks) == pdTRUE) {
      weatherCandidate=sample;
      weatherCandidateValid=true;
      if (netPublishSample(mqtt, sample)) ++netSentCount;
      const uint32_t nowContextMs=millis();
      if(firstContextPacket || (uint32_t)(nowContextMs-lastContextPacketMs)>=15000UL) {
        // Retry on following cycles if this publish fails; never block LIN.
        if(netPublishCycleContext(mqtt,sample))firstContextPacket=false;
        lastContextPacketMs=nowContextMs;
      }
    }
    if (!remoteOtaBusy && !otaPendingVerify && !otaUploadInProgress)
      lin08RawNetworkTick(mqtt);
    // Only the networking task contacts the weather provider, once per
    // 15 minutes; this is never run by CAN/algorithm or LIN tasks.
    if (weatherCandidateValid && !remoteOtaBusy && !otaPendingVerify &&
        !otaUploadInProgress && !linTraceActive && !can10Active) {
      const NetSample& g=weatherCandidate;
      const bool validGps=g.lastStopGpsValid||g.startGpsValid;
      if (validGps) {
        const double lat=g.lastStopGpsValid?g.lastStopGpsLatitude:g.startGpsLatitude;
        const double lon=g.lastStopGpsValid?g.lastStopGpsLongitude:g.startGpsLongitude;
        const uint32_t gpsAt=g.lastStopGpsValid?g.lastStopGpsCapturedAtS:g.startGpsCapturedAtS;
        const bool stillParked=g.lastStopGpsValid && g.speedValid &&
            isfinite(g.speedKmh) && g.speedKmh<=1.5f;
        const uint32_t before=bmwWeatherAttemptCount;
        bmwWeatherMaybeFetch(lat,lon,nullptr,gpsAt,millis(),
            stillParked?43200UL:1200UL);
        // Publish on next fresh sample, including failures; do not reuse an
        // uptime captured before the HTTPS call finished.
        if(before!=bmwWeatherAttemptCount) firstContextPacket=true;
      }
    }
  }
}

// NET2: no 180-second delay. Internet starts alongside local AP, including
// PENDING_VERIFY. If password is provisioned later, next loop starts the task.
static void networkStartIfReady() {
  // Public snapshot: networking remains disabled even with existing NVS credentials.
  return;
  if (netTaskStarted || !netQueue || otaUploadInProgress ||
      otaRestartAtMs != 0) return;
  // NVS is flash-backed; never open it every iteration of the CAN loop.
  if ((int32_t)(millis() - netNextStartCheckMs) < 0) return;
  netNextStartCheckMs = millis() + 1500UL;
  if (!netCredentialsReady()) {
    netStateValue = NET_NEED_MQTT_PASSWORD;
    return;
  }
  netTaskStarted = true;
  if (xTaskCreate(networkTask, "bmw_mqtt", 16384, nullptr, 1, nullptr)
      != pdPASS) {
    netStateValue = NET_NO_MEMORY;
    netTaskStarted = false;
  }
}
