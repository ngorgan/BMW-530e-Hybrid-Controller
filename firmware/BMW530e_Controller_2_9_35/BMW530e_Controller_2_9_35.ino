/*
  BMW 530e G30 - Adaptive Hybrid Energy Management, public review snapshot
  ESP32-C6 + CAN transceiver
  K-CAN4 via iDrive: 500 kbit/s, standard 11-bit CAN
  TX GPIO6, RX GPIO7

  IMPORTANT:
  - AUTO-LIN ON automatically at boot, no expiry; gates stop commands when CAN/LIN invalid.
  - CAN LISTEN_ONLY except a bounded read-only ATM02 D0E1 clock query.
  - No periodic OBD scan. One GPS/time UDS read at each validated stop.
  - Public snapshot: no Wi-Fi, MQTT, remote control or OTA.

  Validated K-CAN4 sources:
    0x1A1 B2-B3 LE /64       = vehicle speed km/h
    0x3AD B5 /2              = displayed/usable SOC %
    0x112 B0-B1 LE           = HV current: (raw-8192)/10 A
    0x112 B2-B3 LE           = HV voltage candidate: raw/10 V (unverified)
    P_HV = -U*I/1000         = + discharge, - charge/regen
    0x2BB B2-B3 LE           = fine distance counter, delta modulo 65536 /100000 km
    0x330 B0-B2 LE           = integer odometer km
    0x0A5 B5-B6 LE *0.4      = RPM (sole source); 0x0F3 RX count only

  Ambient CAN 0x2CA affects adaptive EV START and normal speed cap;
  coolant 0x3F9 B4 (candidate) drives experimental WARMUP; oil informational.
  Fuel CAN 0x2C4 drives downhill ECONOMY.
  Clock: BMW ATM02 D0E1 when GPS valid, NTP fallback, then ATM02 RTC.
  K-CAN4 remains LISTEN_ONLY except for bounded D0E1 at each stop
  at a validated zero-speed stop; then LISTEN_ONLY is restored.
*/

#include <Arduino.h>
#include "BMW_RequestedMode.h" // Type must precede generated .ino prototypes.
#include "BMW_ModeIntent.h"
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include "driver/twai.h"

#include <esp_err.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include "BMW_LinTiming.h"
#include "BMW_LinMeter.h"  // 2.8.2: passive LIN/Flash profiler, no IRAM enable
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <mbedtls/sha256.h>
#include <mbedtls/ecp.h>
#include <mbedtls/ecdsa.h>
#include <mbedtls/bignum.h>
#include <HTTPClient.h>
#include <time.h>
#include <stdlib.h>
#include "BMW_GpsClockParser.h"
#include "BMW_GpsStopScheduler.h" // 2.7.35: single ATM02 request per real stop
#include "BMW_DailyPause.h" // Post-power-loss morning pause correction
#include "BMW_CanCapture10.h"  // Must precede acquireVehicleData()
#include "BMW_CanObservers.h"  // Passive CAN observations; thermal candidates feed WARMUP
#include "BMW_Warmup.h" // 2.9.12 experimental cold-weather mode preference
#include "BMW_DailyFuel.h"  // Daily fuel and paired distance, independent of drive control
#include "BMW_EvDistance.h" // Passive RPM=0 distance from fine CAN deltas
#include "BMW_DailyStats.h" // 2.7.17 daily movement time + NVS 45-day journal
#include "BMW_GearObserver.h" // 2.7.30 passive candidate gear 0x3F9
#include "BMW_TorqueObserver.h" // 2.7.22 passive candidate 0x0A5 gearbox torque
#include "BMW_ShadowObservation.h" // 2.7.29 pedal, torque and HV shadow windows
#include "BMW_AdaptiveEv.h" // 2.7.24 feedback learned only from completed AUTO-LIN
#include "BMW_EnergyWallet.h" // 2.7.26 distance-weighted energy wallet
#include "BMW_BootSync.h" // 2.7.27 fresh-RPM startup, no assumed EV LIN press

// Forward declaration: Arduino preprocessing must not emit a prototype
// referencing OTA_TRAILER_SIZE before the constant is defined.
bool verifyOtaSignature(const uint8_t* trailer);

// -------------------------- CAN --------------------------
static constexpr gpio_num_t CAN_TX = GPIO_NUM_6;
static constexpr gpio_num_t CAN_RX = GPIO_NUM_7;

// Hardware PCB KiCad v4.2: ESP32-C6 IO22 (module U1 pad 20)
// drives U2 MCP2562FD STBY (pin 8). R5 10k pulls STBY HIGH
// at boot: HIGH = standby; LOW = normal high-speed CAN receiver.
// This control is separate from the TWAI controller's operating mode.
static constexpr uint8_t CAN_STBY_PIN = 22;

static void bmwCanTransceiverNormal() {
  // Set output latch LOW BEFORE changing pin direction to avoid a HIGH pulse.
  digitalWrite(CAN_STBY_PIN, LOW);
  pinMode(CAN_STBY_PIN, OUTPUT);
}


// -------------------------- Wi-Fi ------------------------
const char* AP_SSID = "";
const char* AP_PASS = "";
WebServer server(80);

// -------------------------- Firmware / local OTA ------------------
static constexpr const char* FW_VERSION = "2.9.35";
// Capture once, before networking; immutable throughout this boot.
static int bmwBootResetReason = 0;

// Local development OTA window: 3 minutes from every boot.
static constexpr uint32_t OTA_WINDOW_MS = 180000UL;

// Signed .bin format used by this project.
// The browser still uploads one .bin file, but that file contains:
//   [ordinary Arduino firmware image] + [128-byte BMW OTA signature trailer]
//
// Signature: ECDSA P-256 over SHA-256 of:
//   magic || format_version || firmware_length || firmware_sha256 || key_id
//
// The private signing key NEVER lives in the ESP32.
// Only this public key is embedded in firmware.
static constexpr size_t OTA_TRAILER_SIZE = 128;
static const uint8_t OTA_TRAILER_MAGIC[8] = {'B','M','W','O','T','A','1','2'};
static constexpr uint32_t OTA_SIGN_FORMAT = 1;

static const uint8_t OTA_PUBLIC_KEY[65] = {};

static const uint8_t OTA_KEY_ID[8] = {};

// Keep newly booted OTA firmware in PENDING_VERIFY until the user explicitly
// presses "CONFIRMĂ VERSIUNEA" in the web UI.
extern "C" bool verifyRollbackLater(void) {
  return true;
}

// -------------------------- Persistence ------------------
Preferences prefs;

// OTA boot state.
uint32_t otaBootStartedMs = 0;
bool otaPendingVerify = false;
esp_ota_img_states_t otaRunningState = ESP_OTA_IMG_UNDEFINED;

// OTA upload session.
const esp_partition_t* otaTargetPartition = nullptr;
esp_ota_handle_t otaHandle = 0;
bool otaHandleOpen = false;
bool otaUploadInProgress = false;
bool otaUploadFailed = false;
String otaUploadMessage = "Niciun upload";
int otaUploadHttpStatus = 200;

uint8_t otaTail[OTA_TRAILER_SIZE];
size_t otaTailLen = 0;
size_t otaFirmwareBytes = 0;
size_t otaReceivedBytes = 0;

mbedtls_sha256_context otaImageSha;
bool otaImageShaActive = false;

uint32_t otaRestartAtMs = 0;

// -------------------------- Constants v1.0 ---------------
// Reference of the INITIAL energy curve, not a rolling distance limit.
// The SOC target declines continuously from 100% at day start to 10% at
// 100 km, then stays at 10% for ANY longer service day: 100, 145, 210 ...
// Never restart or artificially raise the target at the 100 km crossing.
// The NVS key 'dtarg' is retained for compatibility, fixed at 100 km.
static constexpr float TARGET_BLOCK_KM = 100.0f;

// Sanity limit only, not a driving strategy limit.
static constexpr float TARGET_SANITY_MAX_KM = 10000.0f;

static constexpr float BASE_SPEED = 42.0f; // legacy pre-cap base; 2.7.15 SPORT is capped by adaptive energy/temp policy
static constexpr float SOC_GAIN = 0.8f;
static constexpr float SOC_CORR_MIN = -12.0f;
static constexpr float SOC_CORR_MAX = +12.0f;

static constexpr float SPORT_MIN = 25.0f;
static constexpr float SPORT_MAX = 60.0f;
// Normal high-speed thresholds retain their original 10 km/h gap;
// 15..30 km/h use the paired hysteresis in BMW_LaunchStrategy.h.

static constexpr uint32_t TRAFFIC_WINDOW_SEC = 180;
static constexpr float OIL_WARM_C = 50.0f;
static constexpr float OIL_COLD_HYST_C = 45.0f;
static constexpr float COOLANT_WARM_C = 60.0f;
static constexpr float COOLANT_COLD_HYST_C = 55.0f;


// Decision confirmation.
// The original base 5 seconds stays unchanged for EV->SPORT and SPORT->EV.
// In 2.7.24 only normal SPORT->EV may require extra adaptive time after
// proven premature AUTO COMFORT transmissions. Confirmed 5-second downtrend
// still provides its earlier preconfirmation. BMW may start ICE by itself.
static constexpr uint32_t MODE_SWITCH_CONFIRM_MS = 5000;

// Normal traction-demand adapter uses the existing HV 10-second smoothing.
// Unlike v2.7.8, small HV power alone NEVER sets V_SPORT=255: that high-speed
// exception belongs only to the independently verified EV economy latch
// (electric consumption in kWh/100 km, including distance actually traveled).
static constexpr float DEMAND_FREE_MAX = 0.02f;
static constexpr float DEMAND_EXTENSION_END = 0.10f;
static constexpr float DEMAND_MAX_BONUS_KMH = 60.0f;
static constexpr float DEMAND_FREE_VSPORT_KMH = 255.0f;
static constexpr float HV_FREE_DISCHARGE_KW = 3.0f;
static constexpr float HV_FULL_DEMAND_KW = 10.0f;
static constexpr float HV_BRIEF_DRAW_ALLOW_SEC = 5.0f;

// HV power rolling statistics.
static constexpr uint32_t HV_POWER_HISTORY_MS = 10000UL;
static constexpr uint32_t HV_POWER_SAMPLE_PERIOD_MS = 100UL;
static constexpr uint16_t HV_POWER_HISTORY_SAMPLES = 256;

// v2.7.10: recognize downhill/coasting economically in SPORT from the validated
// 0x2C4 fuel counter over 15 s AND the speed trajectory (not HV charging,
// which may be generated by ICE). EV is accepted only after the ICE actually
// turns off and low HV energy per distance is confirmed during the trial.
static constexpr float GLIDE_FUEL_MAX_L100 = 2.0f;
static constexpr uint32_t GLIDE_SPORT_OBSERVE_MS = 15000UL;
static constexpr uint32_t GLIDE_TRIAL_EVAL_MS = 15000UL;
static constexpr uint32_t GLIDE_TRIAL_MAX_MS = 20000UL;
static constexpr uint32_t GLIDE_RETRY_COOLDOWN_MS = 60000UL;
static constexpr float EV_ECONOMY_ENTER_KWH100 = 3.0f;
static constexpr float EV_ECONOMY_EXIT_KWH100 = 5.0f;
static constexpr uint32_t EV_ECONOMY_EXIT_CONFIRM_MS = 9000UL;

// Traffic classification / stop detection.
static constexpr float STOP_ENTER_KMH = 0.5f;
static constexpr float STOP_REARM_KMH = 3.0f;

// A continuous isolated standstill longer than this is treated as a special
// LONG STOP (railway crossing, temporary roadworks signal, exceptional light),
// not automatically as congestion.
static constexpr uint16_t LONG_STOP_SEC = 90;

static constexpr float JAM_ENTER_SCORE = 0.50f;
static constexpr float JAM_EXIT_SCORE = 0.38f;

// JAM must be sustained stop-go traffic, not the first manoeuvres after
// leaving a parking place. Traffic display still uses the full 180 s window,
// but JAM evidence is deliberately more recent and requires confidence.
static constexpr uint16_t JAM_EVIDENCE_WINDOW_SEC = 90;
static constexpr uint16_t JAM_WARMUP_AFTER_RESET_SEC = 45;
static constexpr uint8_t JAM_MIN_RECENT_STOPS = 3;
static constexpr uint16_t JAM_MIN_RECENT_MOVING_SAMPLES = 15;
static constexpr uint16_t JAM_LAST_STOP_MAX_AGE_SEC = 35;

// Electric launch override.
// Any real stop gets an EV launch, independent of the normal SOC/speed logic.
// The normal algorithm resumes after the car has accelerated coherently.
static constexpr uint16_t LAUNCH_STOP_CONFIRM_SEC = 2;
// 2.7.11: electric launch threshold is recalculated from the REAL SOC
// trajectory and outside temperature at each confirmed stop, then frozen
// until that launch ends. The hard minimum is 15 km/h.
static constexpr uint32_t LAUNCH_ICE_INTENT_CONFIRM_MS = 5000UL;

// Persistent-layout version 3 is retained. v2.3 keeps the same stored
// cycle/session fields, but forces the single continuous AUTO strategy.
static constexpr uint32_t NVS_SCHEMA_VERSION = 5;

// Charge recognition.
// In v2.0 a full charge during the day does NOT start a new 100 km cycle.
// Any significant charge inside the current day is treated as intermediate
// energy; the new daily cycle is created by the morning-session rule below.
static constexpr float CHARGE_MIN_RISE = 4.0f;
static constexpr float CHARGE_MAX_ODO_DELTA = 0.3f;

// -------------------------- v2.2 session / day clock ------------------
// The car-session manager is the boundary between two real uses of the car.
// A data silence longer than this means that the previous driving session has
// ended. When the car wakes, transient traffic/timer state is rebuilt from zero.
static constexpr uint32_t SESSION_SLEEP_TIMEOUT_MS = 15000UL;

// Fallback when ECUs remain diagnostically awake for a long parked/charging
// period. After 30 minutes continuously at 0 km/h with RPM=0 we close the
// driving session even if OBD replies continue. This is mainly for overnight
// charging. The next session wakes on real activity (movement or ICE start).
static constexpr uint32_t SESSION_PARKED_TIMEOUT_MS =
    30UL * 60UL * 1000UL;

// A new base cycle begins at the first vehicle wake after 03:00 local time,
// provided the car has been inactive for at least 3 hours, and only once per
// service day. A "service day" runs from 03:00 to 02:59 the next calendar day.
static constexpr uint8_t DAILY_CYCLE_HOUR = 3;
static constexpr uint32_t DAILY_MIN_PAUSE_SEC = 3UL * 60UL * 60UL;

// Temporary clock adapter for v2.0.
// getDateTime() is the ONLY function the algorithm calls. For now it returns
// a simulated local clock that starts at 06:00:00 when the ESP32 boots.
// Later we replace only the body of getDateTime() with the validated BMW read.
static constexpr uint16_t STUB_TIME_YEAR = 2026;
static constexpr uint8_t STUB_TIME_MONTH = 1;
static constexpr uint8_t STUB_TIME_DAY = 1;
static constexpr uint8_t STUB_TIME_HOUR = 6;

// Temporary read-only DKOMBI time probe.
// It scans a limited 0x40xx DID range slowly, only while the car is stationary.
// Positive replies are printed on USB Serial; after the first pass, positive
// DIDs are polled again so changing payloads are easy to spot.
static constexpr bool TIME_PROBE_ENABLED = false;
static constexpr uint16_t TIME_PROBE_DID_START = 0x4000;
static constexpr uint16_t TIME_PROBE_DID_END = 0x40FF;
static constexpr uint32_t TIME_PROBE_INTERVAL_MS = 3000UL;
static constexpr uint8_t TIME_PROBE_MAX_POSITIVE = 64;

// -------------------------- Driver override / LIN control ------------------
//
// Final safe architecture is an INLINE LIN GATEWAY, not a second slave wired
// in parallel with the existing button module.
//
// Two LIN transceivers are therefore reserved:
//   CAR/MASTER side : RXD -> GPIO18, TXD <- GPIO19
//   BUTTON side     : RXD -> GPIO20, TXD <- GPIO21
//
// CAN already uses GPIO6/7. USB uses GPIO12/13 on ESP32-C6 DevKitC-1.
// The four LIN GPIOs below are intentionally kept away from those.
//
// IMPORTANT: protocol bytes/PID/checksum are not known yet. Therefore physical
// LIN injection remains hard-disabled. The whole permission/priority/output
// state machine is implemented now; step 3 only has to replace the protocol
// adapter functions after we sniff genuine button traffic.
static constexpr gpio_num_t LIN_CAR_RX = GPIO_NUM_18;
static constexpr gpio_num_t LIN_CAR_TX = GPIO_NUM_19;
static constexpr gpio_num_t LIN_BUTTON_RX = GPIO_NUM_20;
static constexpr gpio_num_t LIN_BUTTON_TX = GPIO_NUM_21;

// Temporary development transport.
//
// The LIN wires are not connected to the vehicle yet, so v2.2 actively emits
// harmless DUMMY frames on the reserved CAR-side TX pin. These are NOT claimed
// to be valid BMW LIN frames; they exist only so the whole output path is live
// end-to-end before step 3.
//
// Later, after we sniff the real BMW protocol, DUMMY mode is removed and the
// same control gate will call the validated LIN adapter instead.
static constexpr uint32_t LIN_BAUD_DISCOVERY = 19200UL;
static constexpr bool LIN_DUMMY_TX_ENABLED = false;
static constexpr bool LIN_PROTOCOL_VALIDATED = false;
static constexpr bool LIN_REAL_TX_ENABLED = false;
// This is an installation safety invariant.  Do not deploy a build with active LIN TX.
static_assert(!LIN_DUMMY_TX_ENABLED && !LIN_PROTOCOL_VALIDATED && !LIN_REAL_TX_ENABLED,
              "LIN1_CAR must be receive-only");

// Until the genuine master schedule is decoded, one logical LIN poll is
// simulated every 50 ms. The state machine is already one-cycle delayed:
// response N uses the panel value cached after cycle N-1.
static constexpr uint32_t LIN_LOGICAL_POLL_MS = 50UL;

// Development-only dummy response bytes.
// C0 = nothing pressed, C1 = SPORT, C2 = COMFORT/EV, C3 = ECO PRO.
static constexpr uint8_t LIN_DUMMY_NONE    = 0xC0;
static constexpr uint8_t LIN_DUMMY_COM1    = 0xC1;
static constexpr uint8_t LIN_DUMMY_COM2    = 0xC2;
static constexpr uint8_t LIN_DUMMY_ECOPRO  = 0xC3;

// Any genuine SPORT/COMFORT press gets priority and blocks automation for
// 3 seconds after release. ECO PRO is latched and blocks automation until a
// genuine SPORT/COMFORT request or a completely new vehicle session.
static constexpr uint32_t DRIVER_PRIORITY_HOLDOFF_MS = 3000UL;

// -------------------------- Types -------------------------
// Legacy storage compatibility only. Runtime strategy is always AUTO continuous.
enum UserMode : uint8_t {
  MODE_URBAN = 0,
  MODE_LONG_TRIP = 1
};

// RequestedMode is declared in BMW_RequestedMode.h (before Arduino auto-prototypes).

enum CyclePhase : uint8_t {
  PHASE_NORMAL = 0
};

enum TrafficState : uint8_t {
  TRAFFIC_FLUID = 0,
  TRAFFIC_SLOW = 1,
  TRAFFIC_JAM = 2,
  TRAFFIC_LONG_STOP = 3
};

enum VehicleSessionState : uint8_t {
  SESSION_UNKNOWN = 0,
  SESSION_AWAKE = 1,
  SESSION_SLEEP = 2
};

enum DriverButtonEvent : uint8_t {
  DRIVER_BUTTON_NONE = 0,
  DRIVER_BUTTON_SPORT = 1,
  DRIVER_BUTTON_COMFORT = 2,
  DRIVER_BUTTON_ECO_PRO = 3
};

enum LinVirtualCommand : uint8_t {
  LIN_CMD_NONE = 0,
  LIN_CMD_COM1_SPORT = 1,
  LIN_CMD_COM2_EV_COMFORT = 2
};

enum GlideTrialState : uint8_t {
  GLIDE_IDLE = 0,
  GLIDE_EV_TRIAL = 1,
  GLIDE_COOLDOWN = 2
};

struct DateTimeValue {
  bool valid = false;
  bool fromVehicle = false;  // false while v2.0 uses the temporary 06:00 stub
  uint16_t year = 0;
  uint8_t month = 0;
  uint8_t day = 0;
  uint8_t hour = 0;
  uint8_t minute = 0;
  uint8_t second = 0;
  uint32_t epochLocal = 0;   // local-wall-clock epoch used only for differences/day keys
};

// Manual forward declarations.
//
// Arduino's .ino preprocessor normally generates function prototypes
// automatically. With user-defined enum parameter types it can place those
// prototypes before the enum definitions, which makes RequestedMode/UserMode
// appear "not declared" even though they are declared below in the sketch.
// Declaring these two prototypes explicitly AFTER the enum definitions avoids
// that preprocessor problem on Arduino-ESP32 3.3.12.
BmwModeIntent bmwModeIntent;
void setRequest(RequestedMode r, const String &why, bool normalEv=false, bool normalSport=false,
                BmwModeIntent::Kind kind=BmwModeIntent::HOLD);
void setUserMode(UserMode m);

// External interfaces:
//
//   1) getDateTime()              -> still temporary 06:00 boot stub
//   2) readButtonPanelRequest()   -> future physical 3-button slave
//   3) respondToCarMaster()       -> future exact BMW LIN response
//
// getPropulsionDemand() is implemented from passive K-CAN4 HV power.
float getPropulsionDemand();
#include "BMW_StopRecovery.h"
// Host-tested rolling consumption/speed analyzer (no CAN TX or LIN side effects).
#include "BMW_GlideLogic.h"
#include "BMW_SocReserve.h"
#include "BMW_EnergyPlan.h"
#include "BMW_UrbanBudget.h"
#include "BMW_DailyPlan.h"
#include "BMW_LaunchStrategy.h"
#include "BMW_LaunchManeuver.h" // 2.7.34: shared launch + normal SPORT easing gate
#include "BMW_SportEntry.h"
#include "BMW_DriverAcceleration.h" // 2.7.34: measured 5 s acceleration intent (no SOC prerequisite)
#include "BMW_ThresholdLatch.h" // 2.7.33: defer normal threshold adoption until real drive event
#include "BMW_SportThreshold.h" // 2.7.15: coherent SOC-dependent normal SPORT cap
#include "BMW_SpeedTrend.h"
#include "BMW_EvTransition.h"

// Forward declarations for the HV power-history globals.
//
// Two helper functions are intentionally defined early in this .ino, before
// the actual storage definitions that appear later with the K-CAN4 telemetry
// state. C++ therefore needs these declarations before the helpers can refer
// to the ring buffer.
extern float hvPowerHistKw[HV_POWER_HISTORY_SAMPLES];
extern uint32_t hvPowerHistMs[HV_POWER_HISTORY_SAMPLES];
extern uint16_t hvPowerHistHead;
extern uint16_t hvPowerHistCount;

bool highDrawSecondsWindow(uint32_t windowMs,
                           float thresholdKw,
                           float &secondsOut,
                           uint32_t &spanOutMs,
                           uint16_t &sampleCountOut) {
  secondsOut = NAN;
  spanOutMs = 0;
  sampleCountOut = 0;

  if (hvPowerHistCount == 0) return false;

  const uint32_t now = millis();

  uint16_t highCount = 0;
  uint32_t oldestTs = 0;
  uint32_t newestTs = 0;

  uint16_t oldest =
      (hvPowerHistHead +
       HV_POWER_HISTORY_SAMPLES -
       hvPowerHistCount) %
      HV_POWER_HISTORY_SAMPLES;

  for (uint16_t i = 0;
       i < hvPowerHistCount;
       i++) {

    uint16_t idx =
        (oldest + i) %
        HV_POWER_HISTORY_SAMPLES;

    uint32_t ts =
        hvPowerHistMs[idx];

    if ((uint32_t)(now - ts) >
        windowMs) {
      continue;
    }

    if (sampleCountOut == 0) {
      oldestTs = ts;
    }

    newestTs = ts;
    sampleCountOut++;

    if (hvPowerHistKw[idx] >
        thresholdKw) {
      highCount++;
    }
  }

  if (sampleCountOut < 2) return false;

  spanOutMs =
      newestTs - oldestTs;

  if (spanOutMs <
      (windowMs * 7UL / 10UL)) {
    return false;
  }

  // History is decimated to 10 Hz maximum. Ratio-based conversion stays valid
  // even if actual frame cadence is slightly lower.
  float fraction =
      (float)highCount /
      (float)sampleCountOut;

  secondsOut =
      fraction *
      (spanOutMs / 1000.0f);

  return true;
}

void updateHvPowerStats();
bool highDrawSecondsSince(uint32_t startMs,
                          float thresholdKw,
                          float &secondsOut,
                          uint32_t &spanOutMs,
                          uint16_t &sampleCountOut) {
  secondsOut = NAN;
  spanOutMs = 0;
  sampleCountOut = 0;

  if (hvPowerHistCount == 0) return false;

  uint16_t highCount = 0;
  uint32_t oldestTs = 0;
  uint32_t newestTs = 0;

  uint16_t oldest =
      (hvPowerHistHead +
       HV_POWER_HISTORY_SAMPLES -
       hvPowerHistCount) %
      HV_POWER_HISTORY_SAMPLES;

  for (uint16_t i = 0;
       i < hvPowerHistCount;
       i++) {

    uint16_t idx =
        (oldest + i) %
        HV_POWER_HISTORY_SAMPLES;

    uint32_t ts =
        hvPowerHistMs[idx];

    if ((int32_t)(ts - startMs) < 0) {
      continue;
    }

    if (sampleCountOut == 0) {
      oldestTs = ts;
    }

    newestTs = ts;
    sampleCountOut++;

    if (hvPowerHistKw[idx] >
        thresholdKw) {
      highCount++;
    }
  }

  if (sampleCountOut < 2) return false;

  spanOutMs =
      newestTs - oldestTs;

  float fraction =
      (float)highCount /
      (float)sampleCountOut;

  secondsOut =
      fraction *
      (spanOutMs / 1000.0f);

  return true;
}

void updateGlideTrialState();
// Uses fresh PID49 mode confirmation, not a local TX acknowledgement.
uint8_t bmwModeConfirmedForGlide();
DriverButtonEvent readButtonPanelRequest();
bool respondToCarMaster(DriverButtonEvent response);
const char* driverButtonName(DriverButtonEvent e);
DriverButtonEvent requestedModeToButton(RequestedMode r);

// Additional explicit prototypes required by the Arduino .ino preprocessor.
// Without these, Arduino may auto-generate prototypes before the enum
// definitions and compilation fails with "RequestedMode/DriverButtonEvent
// does not name a type".
RequestedMode physicalButtonToRequestedMode(DriverButtonEvent e);
uint8_t dummyByteForButton(DriverButtonEvent response);
void processCachedPhysicalPanel(uint32_t now,
                                DriverButtonEvent cached,
                                DriverButtonEvent &response);

void linControlTick();
void resetLinControlState(const String &why);

int64_t daysFromCivil(int y, unsigned m, unsigned d);
void civilFromDays(int64_t z, int &y, unsigned &m, unsigned &d);
uint32_t makeLocalEpoch(uint16_t year,
                        uint8_t month,
                        uint8_t day,
                        uint8_t hour,
                        uint8_t minute,
                        uint8_t second);
void localEpochToDateTime(uint32_t epoch, DateTimeValue &dt);
bool getDateTime(DateTimeValue &dt);
String dateTimeText(const DateTimeValue &dt);
int32_t serviceDayKey(const DateTimeValue &dt);
bool dateTimeIsAfterDailyBoundary(const DateTimeValue &dt);

bool startNewDailyCycle(const DateTimeValue &dt, const String &why);
uint32_t computePauseAcrossWake(const DateTimeValue &nowDt);
bool maybeStartDailyCycle(const DateTimeValue &dt);
static bool repairDecember7Cycle(const DateTimeValue &now);

void clearTrafficHistory();
void resetTransientDriveState(const String &why);
static void autoLinSessionSleep(uint32_t now);
static void autoLinSessionWake(uint32_t now);

struct VehicleData {
  float speed = NAN;

  uint16_t rpm = 0;
  uint16_t rpmRaw = 0;
  float gearboxTorqueNm = NAN; // experimental G29 bit layout 0x0A5; passive only
  float engineTorqueCandidateNm = NAN; // 0x0A5 B2/B3, candidate only
  int8_t gearCandidate = -1; // 0x3F9 B6 low nibble, unknown -1; CAN report, not proven engaged
  float acceleratorPedalCandidatePct = NAN; // 0x0D9 B2/B3, candidate only

  // Displayed/usable SOC from K-CAN4 0x3AD B5 / 2.
  float soc = NAN;

  // Internal SME SOC is NOT decoded on K-CAN4 yet.
  float socInternal = NAN;

  // Integer odometer from 0x330.
  float odo = NAN;

  // Fine travelled distance accumulated from 0x2BB since controller boot.
  // algo.dCycle is accumulated separately and persisted across sessions.
  float fineDistanceKm = 0.0f;

  // HV battery telemetry from 0x112.
  float hvCurrentA = NAN;   // negative = discharge, positive = charge
  float hvVoltageV = NAN;
  float hvPowerKw = NAN;    // positive = battery discharge, negative = charge/regen

  // Not decoded yet on K-CAN4.
  float coolantTemp = NAN;
  float oilTemp = NAN;
  float ambientTemp = NAN;

  bool speedValid = false;
  bool rpmValid = false;
  bool socValid = false;
  bool odoValid = false;
  bool fineDistanceValid = false;
  bool hvValid = false;
  bool hvCurrentValid = false;

  bool coolantValid = false;
  bool oilValid = false;
  bool ambientValid = false;
};

struct AlgoState {
  UserMode mode = MODE_URBAN;
  RequestedMode request = REQUEST_EV;
  bool normalSportHysteresis = false;
  bool normalEvHysteresis = false; // Mark only normal SPORT->EV decisions for feedback.
  CyclePhase phase = PHASE_NORMAL;

  float odoCycleStart = NAN;
  float dCycle = 0.0f;
  BmwUrbanBudget urbanBudget; // separate distance used only by energy planning
  float dTarget = TARGET_BLOCK_KM; // immutable NVS reference, real 100 km
  float effectiveSocReferenceKm = TARGET_BLOCK_KM; // only weekday SOC curve

  float socTarget = 100.0f;
  float eSoc = 0.0f;
  float cSoc = 0.0f;

  float propulsionDemand = 1.0f;                 // 0.0...1.0 derived from HV power
  float cDemand = 0.0f;                            // km/h added to threshold
  float vSportBase = BASE_SPEED;                   // before demand correction
  float vSport = BASE_SPEED;
  float vSportNormal = BASE_SPEED; // normal capped threshold before launch pair override
  float vEv = BASE_SPEED - 10.0f;

  float vAvg180 = 0.0f;       // door-to-door: includes stops; display/telemetry only
  float vMoving180 = 0.0f;    // average only while actually moving (>0.5 km/h)
  float p20 = 0.0f;           // fraction of MOVING samples below 20 km/h
  float p3 = 0.0f;            // fraction of MOVING samples in creep band 0.5...3 km/h
  uint16_t nStop = 0;
  float varV = 0.0f;
  float jamScore = 0.0f;
  float cTraffic = 0.0f;
  TrafficState trafficState = TRAFFIC_FLUID;

  bool iceOn = false;
  bool iceWarm = false;
  bool thermalKnown = false;

  // HV power diagnostics used by the high-speed EV/downhill logic.
  float hvDischargeAvg10 = NAN;
  float hvNetAvg5 = NAN;
  float hvHighDrawSec10 = NAN;
  bool hvDischargeAvg10Valid = false;
  bool hvNetAvg5Valid = false;
  bool hvHighDrawSec10Valid = false;

  uint8_t shortCyclesLong = 0;

  String reason = "BOOT";
};

VehicleData car;
AlgoState algo;
BmwBootSync bmwBootSync; // reset on every physical driving session
BmwWarmup bmwWarmup; // independent 85/90 C hysteresis, session-local
BmwDailyFuelMeter bmwDailyFuel; // Observation only; never drives automatic SPORT/COMFORT.
static BmwDailyPlan bmwAdaptiveDay;
static BmwPlanCanWake bmwPlanCanWake;
static uint32_t bmwPlanSavedCheck=0, bmwPlanSaveAt=0;
static float wakePlanInitialSoc=NAN;
BmwDailyStats bmwDayStats; // Engineering statistics only; never alters EV/ICE or LIN.
BmwAdaptiveEv bmwAdaptiveEv; // Adaptive ICE->EV confirmation; resets each driving session.
BmwEnergyWallet bmwEnergyWallet; // Last EV moving kWh/km, not a second SOC sensor
BmwEnergyWallet::Plan bmwWalletPlan; // Exposed for diagnostics and MQTT
BmwThresholdLatch bmwThresholdLatch; // Freeze ordinary threshold pair between stop/real ICE edges
uint32_t bmwWalletLastTrafficSampleMs = UINT32_MAX; // 1 Hz, no LIN/CAN loop overload

// -------------------------- Traffic history ---------------
static constexpr uint16_t TRAFFIC_SAMPLES = TRAFFIC_WINDOW_SEC; // 1 Hz
float speedHist[TRAFFIC_SAMPLES];
float odoHist[TRAFFIC_SAMPLES];
uint32_t timeHistMs[TRAFFIC_SAMPLES];
bool histValid[TRAFFIC_SAMPLES];
uint16_t histHead = 0;
uint16_t histCount = 0;
uint32_t lastTrafficSampleMs = 0;
uint32_t trafficHistoryStartMs = 0;

// Preserve the PRE-STOP traffic context across a real, awake >=90 s red light.
// Recover it after the stop until 15 seconds of new MOVING observations exist.
BmwStopRecovery stopTrafficRecovery;

// Current continuous standstill episode.
// v2.0 measures it from millis(), not by counting valid samples.
uint32_t stationarySinceMs = 0;
uint32_t currentStationarySec = 0;
bool longStopActive = false;

// -------------------------- Vehicle session manager --------
VehicleSessionState vehicleSession = SESSION_UNKNOWN;
uint32_t sessionSleepStartedMs = 0;
uint32_t lastSessionPauseSec = 0;
bool wakeProcessingPending = false;
bool wakeWasInitial = false;
// Wake can precede NTP/ATM02 time by minutes. Keep the monotonic wake
// timestamp and defer cross-power-loss pause calculation until real time.
uint32_t wakeStartedMs = 0;
bool wakePauseAwaitingClock = false;
static uint32_t dailyLastWakeEpoch=0;
static const char* dailyDecisionReason="BOOT";
uint32_t parkedIdleSinceMs = 0;
bool sessionSleepByParkedIdle = false;

// Last service-day key for which the base 100 km cycle was reset.
// INT32_MIN means "not initialized yet".
int32_t lastCycleServiceDay = INT32_MIN;

// Sleep checkpoint used to detect charging between two vehicle sessions.
// It is persisted so the design also works across an ESP reboot once the
// real BMW date/time source replaces the temporary clock.
float persistedSleepSoc = NAN;
float persistedSleepOdo = NAN;
uint32_t persistedSleepEpoch = 0;

// Last known local wall-clock checkpoint. With the real BMW clock this is a
// fallback for pause estimation if ESP power is lost before SLEEP is detected.
uint32_t persistedLastSeenEpoch = 0;

// -------------------------- Temporary BMW time probe -------
uint16_t timeProbeDid = TIME_PROBE_DID_START;
uint32_t lastTimeProbeMs = 0;
bool timeProbeInitialScanDone = false;
uint16_t timeProbePositiveDids[TIME_PROBE_MAX_POSITIVE];
uint8_t timeProbePositiveCount = 0;
uint8_t timeProbePollIndex = 0;
String timeProbeStatus = "DEZACTIVAT: K-CAN4 LISTEN_ONLY";

// -------------------------- Driver panel / LIN bridge state --
//
// Logical topology:
//   BMW MASTER  <->  ESP32  <->  ORIGINAL 3-BUTTON SLAVE
//
// On master poll N we answer immediately from already cached information.
// Only AFTER that response do we sample/query the physical button slave.
// That new value is used on master poll N+1.
//
// Therefore a real driver action has exactly one logical-cycle latency, but
// can never electrically collide with our automatic response.
bool ecoOverrideLatch = false;

DriverButtonEvent panelCachedForNextMaster = DRIVER_BUTTON_NONE;
DriverButtonEvent panelLastRead = DRIVER_BUTTON_NONE;
DriverButtonEvent masterResponseNow = DRIVER_BUTTON_NONE;
DriverButtonEvent lastDriverButton = DRIVER_BUTTON_NONE;

uint32_t lastDriverButtonEventMs = 0;
uint32_t lastLinLogicalCycleMs = 0;
uint32_t linLogicalPollCount = 0;

bool controlInterventionAllowed = false;
String controlGateStatus = "SHADOW: fara actionare";
String ecoProSource = "LATCH OFF / PANEL READ STUB";
String driverInputSource = "PANEL READ STUB = NONE";
String linControlStatus = "SHADOW: LIN TX dezactivat";

// Tracks the logical drive mode that we believe we last requested/forwarded.
// An automatic pulse is emitted only when algo.request differs from this state.
bool commandedModeKnown = false;
RequestedMode commandedMode = REQUEST_EV;

// Development UART used only by the DUMMY car-master response adapter.
// USB Serial remains the diagnostic stream.
// LIN_CAR TXD remains a GPIO driven HIGH; no Serial TX device exists in CAR build.
uint8_t linDummySequence = 0;

// High-priority electric launch state.
// requestBeforeLaunch remembers what the algorithm wanted before the stop.
bool launchEvActive = false;
RequestedMode requestBeforeLaunch = REQUEST_EV;
float launchReleaseKmh = BmwLaunchStrategy::BASE_KMH;
float launchBaseKmh = BmwLaunchStrategy::BASE_KMH;
BmwLaunchIntent launchIceIntent;
BmwLaunchIntent normalIceIntent; // 5 s ICE preconfirmation, independent of speed crossing
BmwLaunchManeuver launchManeuver; // EV START and ordinary EV->SPORT, across the full 5 s confirmation
BmwDriverAcceleration driverAcceleration; // 0x0D9 + 0x199, preconfirmed real acceleration
// Freeze the *pair* that actually won at the end of an EV launch until SPORT
// ends. This prevents an immediate contradictory V_EV from the normal manager.
bool launchThresholdPairActive = false;
float launchThresholdPairSportKmh = BmwLaunchStrategy::BASE_KMH;
float launchThresholdPairEvKmh = BmwLaunchStrategy::returnEvKmh(BmwLaunchStrategy::BASE_KMH);
BmwSpeedTrend speedDowntrend;
BmwEvMotion bmwEvMotion;
BmwEvPreparation bmwEvPrep;
BmwEvAfterReturn bmwEvAfterReturn;
static bool bmwHandleEvConfirmation(uint32_t now);
static bool bmwHandleWarmup(uint32_t now);
static bool bmwReconcileOrdinaryIntent(uint32_t now);
static bool bmwSelectedSport(uint32_t now);

// -------------------------- Passive K-CAN4 acquisition ------
//
// No request scheduling exists in v2.6. We only timestamp frames received from
// K-CAN4 and expire them if they stop arriving.
uint32_t lastSpeedOk = 0;
uint32_t lastRpmOk = 0;
uint32_t lastGearboxTorqueOk = 0;
uint32_t lastEngineTorqueOk = 0;
uint32_t lastGearOk = 0;
uint32_t lastPedalOk = 0;
uint32_t lastLongAccelOk = 0;
uint16_t longAccelRaw = 0; // 0x199 B2/B3; zero ~0x7F00, physical scaling unverified
#include "BMW_SocStability.h"
static BmwSocStability bmwSocStability;
uint32_t lastSocOk = 0;
uint32_t lastOdoOk = 0;
uint32_t lastFineDistanceOk = 0;
uint32_t lastHvOk = 0;
uint32_t lastHvCurrentOk = 0;
uint32_t lastAnyCanRx = 0;

// Temperatures remain unknown until real K-CAN4 decoders are found.
uint32_t lastCoolantOk = 0;
uint32_t lastOilOk = 0;
uint32_t lastAmbientOk = 0;

static constexpr uint32_t FRESH_SPEED_MS = 800;
static constexpr uint32_t FRESH_RPM_MS = 500; // A5 only, no F3 refresh
static constexpr uint32_t FRESH_GEARBOX_TORQUE_MS = 500;
static constexpr uint32_t FRESH_GEAR_MS = 4000; // 0x3F9 sparse; null after timeout
static constexpr uint32_t FRESH_PEDAL_MS = 500;
static constexpr uint32_t FRESH_LONG_ACCEL_MS = 500;
static constexpr uint32_t FRESH_SOC_MS = BmwSocStability::FRESH_MS; // intermittent 0x3AD, guarded by age
static constexpr uint32_t FRESH_HV_MS = 1500;
static constexpr uint32_t FRESH_FINE_DISTANCE_MS = 2500;
static constexpr uint32_t FRESH_ODO_MS = 120000; // 0x330 is sparse; 0x2BB is high-rate distance
static constexpr uint32_t FRESH_TEMP_MS = 10000;

static uint32_t rxSoc=0,rxOdo=0,rxRpmA5=0,rxRpmF3=0,rxHv=0,rxFine=0;
// 0x2BB fine-distance counter state.
BmwEvDistance bmwEvDistance;
bool fineCounterInitialized = false;
uint16_t lastFineCounterRaw = 0;
uint32_t lastFineCounterMs = 0;

// Migration/recovery state for distance continuity.
bool legacyDistanceMigrationPending = false;
bool odoRecoveryPending = false;

// FIX2: schema 4 could contain a nonsense dCycle because the old diagnostic
// odometer baseline (~9,xxx km) was subtracted from the new absolute 0x330
// odometer (~203,xxx km).  If detected, repair once at first wake.
bool badKcanDistanceRepairPending = false;

// HV power history (decimated to 10 Hz maximum).
float hvPowerHistKw[HV_POWER_HISTORY_SAMPLES];
uint32_t hvPowerHistMs[HV_POWER_HISTORY_SAMPLES];
bool hvPowerHistMoving[HV_POWER_HISTORY_SAMPLES];
uint32_t lastHvStandstillSampleMs = 0;
uint16_t hvPowerHistHead = 0;
uint16_t hvPowerHistCount = 0;
uint32_t lastHvPowerHistInsertMs = 0;

// Downhill observation, active EV trial and EV-only economy protection.
GlideTrialState glideTrialState = GLIDE_IDLE;
uint32_t glideTrialStartedMs = 0;
uint32_t glideCooldownUntilMs = 0;
String glideStatus = "IDLE";
BmwGlideHistory glideHistory;
BmwShadowMonitor bmwShadowMonitor; // 2.7.29 passive; never drives LIN
bool evEconomyLatch = false;
// Net credit only while continuing a successful downhill test.
bool evEconomyNetEligible = false;
uint32_t evEconomyExitSinceMs = 0;

// -------------------------- Decision timing ----------------
BmwSportEntry bmwSportEntry;


// -------------------------- Persistence checkpoint ---------
float persistedSocCheckpoint = NAN;
float persistedOdoCheckpoint = NAN;
float lastPersistDcycle = -999.0f;
uint32_t lastPersistMs = 0;

// -------------------------- Charge detection ---------------
// Baseline for a charging event while the vehicle remains awake.
float chargeBaseSoc = NAN;
float chargeBaseOdo = NAN;
uint32_t chargeStillSince = 0;

// -------------------------- Helpers ------------------------
template<typename T>
T clampVal(T x, T lo, T hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

String modeName() {
  return "AUTO CONTINUU";
}

String requestName() {
  return algo.request == REQUEST_EV ? "EV / COMFORT" : "SPORT Individual";
}

String phaseName() {
  return "NORMAL";
}

String trafficStateName() {
  switch (algo.trafficState) {
    case TRAFFIC_JAM:       return "JAM / STOP-GO";
    case TRAFFIC_LONG_STOP: return "LONG STOP";
    case TRAFFIC_SLOW:      return "LENT";
    default:                return "FLUID";
  }
}

bool isValidTemp(float t) {
  return !isnan(t) && t > -60.0f && t < 180.0f;
}

String vehicleSessionName() {
  switch (vehicleSession) {
    case SESSION_AWAKE: return "AWAKE";
    case SESSION_SLEEP: return "SLEEP";
    default:            return "UNKNOWN";
  }
}

// -------------------------- v2.0 Date/time abstraction ------
//
// This block is deliberately isolated. The rest of the algorithm NEVER knows
// whether time comes from the temporary stub, from DKOMBI, BDC or another ECU.
//
// For v2.0 getDateTime() starts at 06:00:00 on ESP32 boot and then advances
// with millis(). Once the BMW time source is validated, only getDateTime()
// needs to be replaced.

int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy =
      (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe =
      yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return (int64_t)era * 146097 + (int64_t)doe - 719468;
}

void civilFromDays(int64_t z, int &y, unsigned &m, unsigned &d) {
  z += 719468;
  const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  const unsigned doe = (unsigned)(z - era * 146097);
  const unsigned yoe =
      (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  y = (int)yoe + (int)era * 400;
  const unsigned doy =
      doe - (365 * yoe + yoe / 4 - yoe / 100);
  const unsigned mp = (5 * doy + 2) / 153;
  d = doy - (153 * mp + 2) / 5 + 1;
  m = mp + (mp < 10 ? 3 : -9);
  y += (m <= 2);
}

uint32_t makeLocalEpoch(uint16_t year,
                        uint8_t month,
                        uint8_t day,
                        uint8_t hour,
                        uint8_t minute,
                        uint8_t second) {
  int64_t days = daysFromCivil(year, month, day);
  int64_t epoch =
      days * 86400LL +
      (int64_t)hour * 3600LL +
      (int64_t)minute * 60LL +
      second;

  if (epoch < 0) return 0;
  if (epoch > 0xFFFFFFFFLL) return 0xFFFFFFFFUL;
  return (uint32_t)epoch;
}

void localEpochToDateTime(uint32_t epoch, DateTimeValue &dt) {
  uint32_t secDay = epoch % 86400UL;
  int64_t dayIndex = epoch / 86400UL;

  int y = 0;
  unsigned m = 0, d = 0;
  civilFromDays(dayIndex, y, m, d);

  dt.year = (uint16_t)y;
  dt.month = (uint8_t)m;
  dt.day = (uint8_t)d;
  dt.hour = (uint8_t)(secDay / 3600UL);
  secDay %= 3600UL;
  dt.minute = (uint8_t)(secDay / 60UL);
  dt.second = (uint8_t)(secDay % 60UL);
  dt.epochLocal = epoch;
  dt.valid = true;
}

// Two independent values from the same ATM02 D0E1 read. GPS is trusted
// only with a plausible location/fix; otherwise the vehicle RTC timestamp
// is a lower-priority fallback. Seconds advance on the ESP monotonic clock.
static time_t bmwGpsUtc = 0, bmwRtcUtc = 0;
static uint32_t bmwGpsSetMs = 0, bmwRtcSetMs = 0;
static uint8_t bmwTimeProbeAttempts = 0; // Legacy 8-bit diagnostic, saturated at 255
// Every REAL 0x1A1 zero-speed episode is eligible for one read-only ATM02
// D0E1 query, after 2 seconds of confirmed standstill. A nonzero frame rearms
// for the next stop; no duplicate requests at a long red light.
static BmwGpsStopScheduler bmwGpsStop;
static bool bmwGpsZeroSpeedSeen = false; // Backward-compatible ever-seen flag
static const uint32_t BMW_GPS_FRESH_ZERO_MS = 2500UL;
// Original first valid location per ESP32 boot: immutable, for compatibility.
static uint8_t bmwStartGpsResult=0; // 0 not tried, 1 running, 2 TWAI normal failed, 3 D0E1 failed, 4 parse failed, 5 no fix, 6 accepted, 7 CAN restore failed
static bool bmwStartGpsValid = false;
static double bmwStartGpsLatitude = NAN, bmwStartGpsLongitude = NAN;
static uint32_t bmwStartGpsCapturedAtMs = 0;
// Independent, replaceable location from the MOST RECENT valid stop fix.
// Failed/no-fix reads retain the previous fix and its original timestamp.
static bool bmwLastStopGpsValid = false;
static double bmwLastStopGpsLatitude = NAN, bmwLastStopGpsLongitude = NAN;
static uint32_t bmwLastStopGpsCapturedAtMs = 0;
static uint32_t bmwLastStopGpsSeq = 0;
static bool bmwTimeProbeBusy = false;
static const char* bmwClockSource = "UNAVAILABLE";

static void bmwEnsureBucharestTimezone() {
  // Arduino configTime() may reset TZ to UTC after setup() has run.
  const char* desired="EET-2EEST,M3.5.0/3,M10.5.0/4";
  const char* current=getenv("TZ");
  if (!current || strcmp(current,desired)!=0) {
    setenv("TZ",desired,1);
    tzset();
  }
}

static bool clockEpochPlausible(time_t t) {
  return t >= (time_t)1767225600 && t < (time_t)2082758400; // 2026-2035
}

bool getDateTime(DateTimeValue &dt) {
  bmwEnsureBucharestTimezone();
  dt = DateTimeValue{};
  time_t actualUtc = 0;
  const uint32_t now = millis();
  const time_t ntpUtc = time(nullptr);
  // Priority: verified Internet clock > ATM02 GPS UTC > ATM02 RTC UTC.
  // No code here writes the ATM02 time into the OS clock; time(nullptr)
  // therefore remains the SNTP/system source, independent of BMW fallbacks.
  if (clockEpochPlausible(ntpUtc)) {
    actualUtc = ntpUtc;
    bmwClockSource = "INTERNET_NTP";
  } else if (clockEpochPlausible(bmwGpsUtc) &&
             (uint32_t)(now - bmwGpsSetMs) < 86400000UL) {
    actualUtc = bmwGpsUtc + (uint32_t)(now-bmwGpsSetMs)/1000UL;
    bmwClockSource = "BMW_GPS";
  } else if (clockEpochPlausible(bmwRtcUtc) &&
             (uint32_t)(now-bmwRtcSetMs) < 86400000UL) {
    actualUtc = bmwRtcUtc + (uint32_t)(now-bmwRtcSetMs)/1000UL;
    bmwClockSource = "BMW_RTC_D0E1";
  } else {
    bmwClockSource = "UNAVAILABLE";
    return false; // Never fabricate a 06:00 timestamp and reset dCycle.
  }
  struct tm localTm = {};
  if (!localtime_r(&actualUtc, &localTm)) return false;
  localEpochToDateTime(makeLocalEpoch((uint16_t)localTm.tm_year+1900,
      (uint8_t)localTm.tm_mon+1,(uint8_t)localTm.tm_mday,
      (uint8_t)localTm.tm_hour,(uint8_t)localTm.tm_min,
      (uint8_t)localTm.tm_sec),dt);
  dt.fromVehicle = strcmp(bmwClockSource,"BMW_GPS")==0 ||
                   strcmp(bmwClockSource,"BMW_RTC_D0E1")==0;
  return true;
}

String dateTimeText(const DateTimeValue &dt) {
  if (!dt.valid) return "—";

  char b[24];
  snprintf(
      b, sizeof(b),
      "%04u-%02u-%02u %02u:%02u:%02u",
      (unsigned)dt.year,
      (unsigned)dt.month,
      (unsigned)dt.day,
      (unsigned)dt.hour,
      (unsigned)dt.minute,
      (unsigned)dt.second);
  return String(b);
}

int32_t serviceDayKey(const DateTimeValue &dt) {
  if (!dt.valid) return INT32_MIN;

  // Shift local wall-clock time by 3 hours. After the shift, a simple
  // calendar-day index exactly represents the 03:00 -> 02:59 service day.
  int64_t shifted = (int64_t)dt.epochLocal -
                    (int64_t)DAILY_CYCLE_HOUR * 3600LL;

  if (shifted < 0) return INT32_MIN;
  return (int32_t)(shifted / 86400LL);
}

bool dateTimeIsAfterDailyBoundary(const DateTimeValue &dt) {
  if (!dt.valid) return false;
  return dt.hour >= DAILY_CYCLE_HOUR;
}

// -------------------------- TWAI low-level -----------------
bool sendFrame(uint32_t id, const uint8_t* data, uint8_t len) {
  twai_message_t msg = {};
  msg.identifier = id;
  msg.extd = 0;
  msg.rtr = 0;
  msg.data_length_code = len;
  memcpy(msg.data, data, len);
  return twai_transmit(&msg, pdMS_TO_TICKS(20)) == ESP_OK;
}

bool recvFrame(twai_message_t &msg, uint32_t timeoutMs) {
  return twai_receive(&msg, pdMS_TO_TICKS(timeoutMs)) == ESP_OK;
}

void clearRxQueue(uint32_t maxMs = 5) {
  uint32_t t0 = millis();
  twai_message_t m;
  while (millis() - t0 < maxMs) {
    if (!recvFrame(m, 0)) break;
  }
}

// -------------------------- OBD-II generic -----------------
bool obdReadPid(uint8_t pid, uint8_t *payload, uint8_t &payloadLen, uint32_t timeoutMs = 80) {
  clearRxQueue();

  uint8_t req[8] = {0x02, 0x01, pid, 0, 0, 0, 0, 0};
  if (!sendFrame(0x7DF, req, 8)) return false;

  uint32_t t0 = millis();
  twai_message_t m;

  while (millis() - t0 < timeoutMs) {
    if (!recvFrame(m, 5)) continue;

    if (m.identifier >= 0x7E8 && m.identifier <= 0x7EF && m.data_length_code >= 4) {
      if (m.data[1] == 0x41 && m.data[2] == pid) {
        uint8_t n = m.data[0];
        if (n < 3) return false;
        payloadLen = ((uint8_t)(n - 2) < 5) ? (uint8_t)(n - 2) : 5;
        for (uint8_t i = 0; i < payloadLen; i++) {
          payload[i] = m.data[3 + i];
        }
        return true;
      }
    }
  }
  return false;
}

bool readSpeed(float &v) {
  uint8_t p[5], n = 0;
  if (!obdReadPid(0x0D, p, n) || n < 1 || p[0] == 0xFF) return false;
  v = (float)p[0];
  return true;
}

bool readRPM(uint16_t &rpm) {
  uint8_t p[5], n = 0;
  if (!obdReadPid(0x0C, p, n) || n < 2) return false;
  uint16_t raw = ((uint16_t)p[0] << 8) | p[1];
  rpm = raw / 4;
  return true;
}

bool readCoolant(float &t) {
  uint8_t p[5], n = 0;
  if (!obdReadPid(0x05, p, n) || n < 1) return false;
  t = (float)p[0] - 40.0f;
  return true;
}

bool readOil(float &t) {
  uint8_t p[5], n = 0;
  if (!obdReadPid(0x5C, p, n) || n < 1) return false;
  t = (float)p[0] - 40.0f;
  return true;
}

bool readAmbient(float &t) {
  uint8_t p[5], n = 0;
  if (!obdReadPid(0x46, p, n) || n < 1) return false;
  t = (float)p[0] - 40.0f;
  return true;
}

// -------------------------- BMW addressed UDS --------------
// BMW diagnostic transport used on 0x6F1.
//
// Short response:
//   F1 LL <UDS payload...>
//
// Multi-frame response:
//   F1 10 LL <first 5 payload bytes>
//   tester sends flow control:
//   DEST 30 00 00 00 00 00 00
//   then:
//   F1 21 <next payload bytes...>
//   F1 22 ...
//
// The ECU may also first answer:
//   F1 03 7F 22 78
// = UDS "Response Pending".  We must wait for the real reply.
// This is important for SME DDC4 and mandatory for DKOMBI 4010,
// whose validated answer is segmented.

bool bmwReadUds(uint8_t dest,
                uint16_t responseId,
                const uint8_t *requestPayload,
                uint8_t requestLen,
                uint8_t *out,
                uint8_t &outLen,
                uint8_t outMax,
                uint32_t timeoutMs = 600) {
  outLen = 0;
  if (requestLen == 0 || requestLen > 6 || outMax == 0) return false;

  clearRxQueue();

  uint8_t req[8] = {0};
  req[0] = dest;
  req[1] = requestLen;
  for (uint8_t i = 0; i < requestLen; i++) {
    req[2 + i] = requestPayload[i];
  }

  if (!sendFrame(0x6F1, req, 8)) return false;

  uint32_t deadline = millis() + timeoutMs;
  const uint32_t absoluteDeadline = millis() + 2500UL;
  uint8_t expectedSeq = 1;
  uint8_t totalLen = 0;
  bool collecting = false;

  twai_message_t m;

  while ((int32_t)(deadline - millis()) > 0 &&
         (int32_t)(absoluteDeadline - millis()) > 0) {
    if (!recvFrame(m, 10)) continue;
    if (m.identifier != responseId || m.data_length_code < 3) continue;
    if (m.data[0] != 0xF1) continue;

    // ---------- Short/single frame ----------
    // F1 LL payload...
    if (m.data[1] <= 0x0F) {
      uint8_t len = m.data[1];
      if (len == 0 || (2 + len) > m.data_length_code) continue;

      // UDS negative response: 7F <service> <NRC>
      if (len >= 3 && m.data[2] == 0x7F) {
        // NRC 0x78 = Response Pending: keep waiting.
        if (m.data[4] == 0x78) {
          // Give the ECU a fresh full timeout from the pending response.
          deadline = millis() + timeoutMs;
          continue;
        }
        return false;
      }

      if (len > outMax) return false;
      for (uint8_t i = 0; i < len; i++) out[i] = m.data[2 + i];
      outLen = len;
      return true;
    }

    // ---------- First frame ----------
    // F1 10 LL <first 5 payload bytes>
    if ((m.data[1] & 0xF0) == 0x10) {
      totalLen = m.data[2];
      if (totalLen == 0 || totalLen > outMax) return false;

      outLen = 0;
      for (uint8_t i = 3; i < m.data_length_code && outLen < totalLen; i++) {
        out[outLen++] = m.data[i];
      }

      // BMW flow control goes back to 0x6F1:
      // DEST 30 00 00 00 00 00 00
      uint8_t fc[8] = {dest, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      if (!sendFrame(0x6F1, fc, 8)) return false;

      collecting = true;
      expectedSeq = 1;

      if (outLen >= totalLen) {
        outLen = totalLen;
        return true;
      }
      continue;
    }

    // ---------- Consecutive frame ----------
    // F1 2N <up to 6 more payload bytes>
    if (collecting && (m.data[1] & 0xF0) == 0x20) {
      uint8_t seq = m.data[1] & 0x0F;
      if (seq != (expectedSeq & 0x0F)) {
        return false;
      }

      for (uint8_t i = 2; i < m.data_length_code && outLen < totalLen; i++) {
        out[outLen++] = m.data[i];
      }

      expectedSeq++;

      if (outLen >= totalLen) {
        outLen = totalLen;
        return true;
      }
    }
  }

  return false;
}

bool bmwReadDid(uint8_t dest,
                uint16_t responseId,
                uint16_t did,
                uint8_t *dataOut,
                uint8_t &dataLen,
                uint8_t dataMax,
                uint32_t timeoutMs = 600) {
  uint8_t reqPayload[3] = {
    0x22,
    (uint8_t)(did >> 8),
    (uint8_t)(did & 0xFF)
  };

  uint8_t uds[96];
  uint8_t udsLen = 0;

  if (!bmwReadUds(dest, responseId,
                  reqPayload, 3,
                  uds, udsLen, sizeof(uds),
                  timeoutMs)) {
    return false;
  }

  // Positive ReadDataByIdentifier response:
  // 62 DID_H DID_L <data...>
  if (udsLen < 3 ||
      uds[0] != 0x62 ||
      uds[1] != (uint8_t)(did >> 8) ||
      uds[2] != (uint8_t)(did & 0xFF)) {
    return false;
  }

  dataLen = udsLen - 3;
  if (dataLen > dataMax) return false;

  for (uint8_t i = 0; i < dataLen; i++) {
    dataOut[i] = uds[3 + i];
  }
  return true;
}

bool readSMESocDisplayed(float &soc) {
  // SME DDBC = SOC afisat/utilizabil de BMW.
  //
  // Validat pe masina:
  // UDS complet: 62 DD BC 03 E8 03 16 00 AA
  // raw = 0x03E8 = 1000 -> 100.0 %
  //
  // IMPORTANT:
  // Acesta este SOC-ul corect pentru algoritmul nostru 100% -> 10%,
  // deoarece se afla pe aceeasi scala cu SOC-ul vazut de sofer.
  uint8_t data[12], n = 0;

  if (!bmwReadDid(0x07, 0x607, 0xDDBC,
                  data, n, sizeof(data), 800) ||
      n < 2) {
    return false;
  }

  uint16_t raw = ((uint16_t)data[0] << 8) | data[1];
  soc = raw / 10.0f;

  return soc >= 0.0f && soc <= 100.0f;
}

bool readSMESocInternal(float &socInternal) {
  // SME DDC4 = SOC intern/electrochimic.
  //
  // Validat pe masina:
  // UDS complet: 62 DD C4 1E 9E 01
  // raw = 0x1E9E = 7838 -> 78.38 %
  //
  // Acesta NU se compara direct cu SOC_target 100...10%.
  // Il pastram doar ca telemetrie tehnica.
  uint8_t data[8], n = 0;

  if (!bmwReadDid(0x07, 0x607, 0xDDC4,
                  data, n, sizeof(data), 600) ||
      n < 2) {
    return false;
  }

  uint16_t raw = ((uint16_t)data[0] << 8) | data[1];
  socInternal = raw / 100.0f;

  if (n >= 3 && data[2] != 0x01) return false;

  return socInternal >= 0.0f && socInternal <= 100.0f;
}

bool readDKOMBI4010(float &odoKm) {
  // Validated DKOMBI 4010 transaction:
  // TX 6F1: 60 03 22 40 10 00 00 00
  // RX 660: F1 10 07 62 40 10 00 01
  // FC 6F1: 60 30 00 00 00 00 00 00
  // RX 660: F1 21 7C 50 FF FF FF FF
  //
  // Complete UDS:
  //   62 40 10 00 01 7C 50
  // data = 00 01 7C 50
  // raw = 97360 -> 9736.0 km
  uint8_t data[8], n = 0;

  if (!bmwReadDid(0x60, 0x660, 0x4010,
                  data, n, sizeof(data), 600) ||
      n < 4) {
    return false;
  }

  uint32_t raw =
      ((uint32_t)data[0] << 24) |
      ((uint32_t)data[1] << 16) |
      ((uint32_t)data[2] << 8)  |
      (uint32_t)data[3];

  odoKm = raw / 10.0f;

  // We use differences, so the absolute counter only has to be sane.
  return odoKm >= 0.0f && odoKm < 10000000.0f;
}

// -------------------------- Vehicle acquisition ------------
//
// v2.6: strictly passive K-CAN4 receive/decode. No diagnostic requests.

static void expireStaleRpm(uint32_t now) {
  // Keep the last sample internally, but never treat expired RPM as ICE off.
  if (lastRpmOk == 0 || (uint32_t)(now - lastRpmOk) > FRESH_RPM_MS) {
    if (car.rpmValid) bmwEvDistance.observe(0, false, car.rpmRaw);
    car.rpmValid = false;
  }
}

void expireStaleSignals(uint32_t now) {
  if (lastSpeedOk == 0 || now - lastSpeedOk > FRESH_SPEED_MS) {
    car.speedValid = false;
  }

  expireStaleRpm(now);

  bmwSocStability.expire(now);
  if (!bmwSocStability.valid || lastSocOk == 0 || now - lastSocOk > FRESH_SOC_MS) {
    car.socValid = false;
  }

  if (lastHvOk == 0 || now - lastHvOk > FRESH_HV_MS)
    car.hvValid = false;
  if (lastHvCurrentOk == 0 || now - lastHvCurrentOk > FRESH_HV_MS)
    car.hvCurrentValid = false;

  if (lastFineDistanceOk == 0 ||
      now - lastFineDistanceOk > FRESH_FINE_DISTANCE_MS) {
    car.fineDistanceValid = false;
  }

  if (lastOdoOk == 0 || now - lastOdoOk > FRESH_ODO_MS) {
    car.odoValid = false;
  }

  // K-CAN4 engine-temperature decoders are not known yet.
  car.coolantValid = false;
  car.oilValid = false;
  car.ambientValid = false;
  car.coolantTemp = NAN;
  car.oilTemp = NAN;
  car.ambientTemp = NAN;

  // Internal SME SOC is not decoded on K-CAN4.
  car.socInternal = NAN;
}

void pushHvPowerHistory(uint32_t now, float powerKw) {
  if (lastHvPowerHistInsertMs != 0 &&
      (uint32_t)(now - lastHvPowerHistInsertMs) <
          HV_POWER_SAMPLE_PERIOD_MS) {
    return;
  }

  lastHvPowerHistInsertMs = now;

  hvPowerHistKw[hvPowerHistHead] = powerKw;
  hvPowerHistMs[hvPowerHistHead] = now;
  const bool moving = car.speedValid && isfinite(car.speed) &&
                      car.speed > STOP_ENTER_KMH;
  hvPowerHistMoving[hvPowerHistHead] = moving;
  if (car.speedValid && !moving) lastHvStandstillSampleMs = now;

  hvPowerHistHead =
      (hvPowerHistHead + 1) % HV_POWER_HISTORY_SAMPLES;

  if (hvPowerHistCount < HV_POWER_HISTORY_SAMPLES) {
    hvPowerHistCount++;
  }
}

void decodeFineDistanceCounter(uint16_t raw, uint32_t now) {
  if (!fineCounterInitialized) {
    fineCounterInitialized = true;
    lastFineCounterRaw = raw;
    lastFineCounterMs = now;
    car.fineDistanceValid = true;
    lastFineDistanceOk = now;
    return;
  }

  uint32_t dtMs = now - lastFineCounterMs;
  uint16_t deltaRaw =
      (uint16_t)(raw - lastFineCounterRaw);  // modulo 65536

  lastFineCounterRaw = raw;
  lastFineCounterMs = now;

  // Counter resolution: 1 unit = 1/100000 km.
  float deltaKm = deltaRaw / 100000.0f;

  // A discontinuity or long receive gap can hide one or more complete wraps.
  // Never invent distance in that case: rebase and let 0x330 provide coarse
  // continuity recovery after a reboot/session boundary.
  bool plausible =
      dtMs <= 5000UL &&
      deltaKm <= 0.25f;

  if (plausible) {
    car.fineDistanceKm += deltaKm;
    algo.dCycle += deltaKm;
    algo.urbanBudget.observe(deltaKm, car.speedValid && lastSpeedOk != 0 &&
      (uint32_t)(now - lastSpeedOk) <= FRESH_SPEED_MS, car.speed);
    bmwDailyFuel.addDistance(deltaRaw); // Paired distance includes ICE + EV, from fuel start.
    const bool freshRpm = car.rpmValid && lastRpmOk != 0 &&
      (uint32_t)(now - lastRpmOk) <= FRESH_RPM_MS;
    bmwEvDistance.observe(deltaRaw, freshRpm, car.rpmRaw);
  } else {
    bmwEvDistance.gap(); // Do not infer ICE state across missing fine-CAN data.
  }

  car.fineDistanceValid = true;
  lastFineDistanceOk = now;
}

void decodeKcanFrame(const twai_message_t &m, uint32_t now) {
  // Any received CAN frame disqualifies the bench/no-CAN OTA route,
  // including RTR/extended frames which are ignored by the car decoder.
  // Reserve 0 as the sentinel for "no frame observed since boot".
  lastAnyCanRx = now ? now : 1U;
  if (m.extd || m.rtr) return;

  // Independent, experimental observers. These never write car.* or algo.*.
  const uint64_t acceptedBefore=bmwObs.fuelTotalUl;
  bmwObs.onFrame(m.identifier, m.data, m.data_length_code, now);
  if(m.identifier==0x2C4 && m.data_length_code>=2){
    // First frame is baseline only. Starting here avoids counting the D_cycle
    // distance already accumulated earlier in this day on an OTA update.
    bool justStarted=false;
    if(bmwObs.fuelSeen && !bmwDailyFuel.active){
      bmwDailyFuel.beginAfterFirstFuelFrame(lastCycleServiceDay);
      justStarted=true;
    }
    // At a same-boot 03:00 day reset, do not count the delta attached
    // to the first new fuel frame: that frame establishes the new baseline.
    const uint64_t accepted=bmwObs.fuelTotalUl-acceptedBefore;
    if(!justStarted && accepted && accepted<=UINT32_MAX)
      bmwDailyFuel.addFuel((uint32_t)accepted);
  }

  switch (m.identifier) {
    case 0x1A1: {
      if (m.data_length_code < 4) break;

      uint16_t raw =
          (uint16_t)m.data[2] |
          ((uint16_t)m.data[3] << 8);

      car.speed = raw / 64.0f;
      car.speedValid =
          car.speed >= 0.0f && car.speed < 350.0f;

      if (car.speedValid) {
        lastSpeedOk = now;
        // Stop events come ONLY from fresh 0x1A1 speed frames. A new
        // nonzero speed re-arms the next stop; a persistent zero does not.
        const bool newlyStopped = raw == 0 && !bmwGpsStop.stopped;
        bmwGpsStop.observeSpeedRaw(raw, now);
        if (newlyStopped) {
          bmwGpsZeroSpeedSeen = true;
          Serial.printf("ATM02 STOP GPS: CAN speed=0; stop #%lu at %lu ms; wait 2s\n",
                        (unsigned long)bmwGpsStop.stopsObserved, (unsigned long)now);
        }
      }
      break;
    }

    case 0x3AD: {
      ++rxSoc;
      if (m.data_length_code < 6) break;

      car.socValid = bmwSocStability.observe(m.data[5], now);
      if (car.socValid) {
        car.soc = bmwSocStability.accepted / 2.0f;
        lastSocOk = now;
      }
      break;
    }

    case 0x112: {
      ++rxHv;
      if (m.data_length_code < 4) break;

      uint16_t rawI =
          (uint16_t)m.data[0] |
          ((uint16_t)m.data[1] << 8);

      uint16_t rawU =
          (uint16_t)m.data[2] |
          ((uint16_t)m.data[3] << 8);

      car.hvCurrentA =
          ((int32_t)rawI - 8192) / 10.0f;
      car.hvCurrentValid = isfinite(car.hvCurrentA) &&
          car.hvCurrentA > -500.0f && car.hvCurrentA < 500.0f;
      if (car.hvCurrentValid) lastHvCurrentOk = now;

      car.hvVoltageV =
          rawU / 10.0f;

      car.hvPowerKw =
          -car.hvVoltageV * car.hvCurrentA / 1000.0f;

      car.hvValid =
          car.hvVoltageV > 200.0f &&
          car.hvVoltageV < 500.0f &&
          car.hvCurrentA > -500.0f &&
          car.hvCurrentA < 500.0f;

      if (car.hvValid) {
        lastHvOk = now;
        pushHvPowerHistory(now, car.hvPowerKw);
      }
      break;
    }

    case 0x2BB: {
      ++rxFine;
      if (m.data_length_code < 4) break;

      uint16_t raw =
          (uint16_t)m.data[2] |
          ((uint16_t)m.data[3] << 8);

      decodeFineDistanceCounter(raw, now);
      break;
    }

    case 0x330: {
      ++rxOdo;
      if (m.data_length_code < 3) break;

      uint32_t raw =
          (uint32_t)m.data[0] |
          ((uint32_t)m.data[1] << 8) |
          ((uint32_t)m.data[2] << 16);

      car.odo = (float)raw;
      car.odoValid =
          raw < 10000000UL;

      if (car.odoValid) lastOdoOk = now;
      break;
    }

    case 0x0F3: {
      // Diagnostic reception counter ONLY. F3 never supplies or refreshes RPM.
      ++rxRpmF3;
      break;
    }

    case 0x199: {
      if (m.data_length_code < 4) break;
      const uint16_t raw = (uint16_t)m.data[2] | ((uint16_t)m.data[3] << 8);
      // Plausibility only; no assertion of m/s^2 scaling.
      if (raw >= 30000U && raw <= 35000U) {
        longAccelRaw = raw;
        lastLongAccelOk = now ? now : 1U;
      } else {
        lastLongAccelOk = 0U;
      }
      break;
    }

    case 0x0D9: {
      if (m.data_length_code < 4) break;
      const float candidate = bmwPedalCandidatePct(m.data[2],m.data[3]);
      if (isfinite(candidate) && candidate >= 0.0f && candidate <= 100.0f) {
        car.acceleratorPedalCandidatePct = candidate;
        lastPedalOk = now;
      }
      break;
    }

    case 0x3F9: {
      if (m.data_length_code < 7) break;
      car.gearCandidate = bmwGearCandidate(m.data[6]);
      // Do not keep a previous digit for neutral/park/unknown codes.
      lastGearOk = car.gearCandidate >= 1 ? (now ? now : 1U) : 0U;
      break;
    }

    case 0x0A5: {
      ++rxRpmA5;
      if (m.data_length_code < 7) break;

      car.rpmRaw =
          (uint16_t)m.data[5] |
          ((uint16_t)m.data[6] << 8);

      float rpmF =
          car.rpmRaw * 0.4f;

      car.rpm =
          (uint16_t)clampVal(
              (int)lroundf(rpmF),
              0,
              12000);

      car.rpmValid = true;
      lastRpmOk = now;
      // Same valid 0x0A5 frame: torque sign distinguishes probable
      // drivetrain regeneration from ICE-driven HV charging. Experimental.
      car.gearboxTorqueNm = bmwGearboxTorqueNm(m.data[3], m.data[4]);
      car.engineTorqueCandidateNm = bmwEngineTorqueCandidateNm(m.data[2],m.data[3]);
      lastGearboxTorqueOk = now;
      lastEngineTorqueOk = now;
      break;
    }

    default:
      break;
  }
}

void acquireVehicleData() {
  twai_message_t m;
  uint16_t drained = 0;

  // Drain the receive queue every loop. Accept-all is intentional during
  // development; only the validated IDs above are decoded.
  while (drained < 256 &&
         twai_receive(&m, 0) == ESP_OK) {
    can10OnFrame(m);
    decodeKcanFrame(m, millis());
    drained++;
  }

  // Read the clock AFTER RX decode: lastXXXOk may be newer than the clock
  // captured on entry. Subtracting unsigned would otherwise underflow.
  expireStaleSignals(millis());
}

// -------------------------- Persistence --------------------
// A boundary can be decided long after CAN begins. Retain the pre-wake totals
// independently of the live counters so the late decision does not lose a trip.
struct BmwWakeBaseline {
  BmwDailyRecord stats{};
  BmwDailyFuelMeter fuel{};
  BmwEvDistance ev{};
  float odo=NAN;
  float fineKm=0;
  bool useCumulativeDistance=false;
  double excluded=0;
  double ambientWeighted=0;
};
static BmwWakeBaseline wakeBase;
static uint32_t wakeSleepEpoch=0, wakeSeenEpoch=0;
static void captureWakeBaseline(float odo) {
  wakeBase.stats=bmwDayStats.snapshot(algo.dCycle,bmwDailyFuel.fuelUl);
  wakeBase.fuel=bmwDailyFuel;
  wakeBase.ev=bmwEvDistance;
  wakeBase.odo=odo;
  wakeBase.fineKm=car.fineDistanceKm;
  wakeBase.useCumulativeDistance=false;
  wakeBase.excluded=algo.urbanBudget.excludedKm;
  wakeBase.ambientWeighted=bmwDayStats.ambientWeightedCMs;
  wakeSleepEpoch=persistedSleepEpoch;
  wakeSeenEpoch=persistedLastSeenEpoch;
}

// Passive timing context. This classifier has no influence on the vehicle state.
static BmwLinTiming bmwLinTiming;
static uint32_t bmwLinTimingOverwritten(); // counter is defined in LIN08 module below
static uint32_t bmwLinTimingContext();
static BmwLinTiming::Token bmwLinTimingOpBegin();
static void bmwLinTimingOpEnd(unsigned kind, BmwLinTiming::Token token);
static uint32_t bmwLinTimingContext() {
  const uint32_t now=millis();
  uint32_t c=0;
  if(now<10000U)c|=BmwLinTiming::BOOT;
  if(vehicleSession!=SESSION_AWAKE)c|=BmwLinTiming::NOT_AWAKE;
  if(!lastAnyCanRx || now-lastAnyCanRx>1000U)c|=BmwLinTiming::CAN_STALE;
  if(!car.speedValid || !car.socValid || !car.rpmValid || !car.hvValid ||
     !lastSpeedOk || now-lastSpeedOk>FRESH_SPEED_MS ||
     !lastRpmOk || now-lastRpmOk>FRESH_RPM_MS ||
     !lastHvOk || now-lastHvOk>FRESH_HV_MS ||
     !lastSocOk || now-lastSocOk>FRESH_SOC_MS)c|=BmwLinTiming::CORE_INVALID;
  if(wakeProcessingPending)c|=BmwLinTiming::WAKE_PENDING;
  if(wakeStartedMs && now-wakeStartedMs<10000U)c|=BmwLinTiming::RECENT_WAKE;
  return c;
}
static BmwLinTiming::Token bmwLinTimingOpBegin() {
  return bmwLinTiming.begin((uint32_t)esp_timer_get_time(),bmwLinTimingOverwritten(),bmwLinTimingContext());
}
static void bmwLinTimingOpEnd(unsigned kind,BmwLinTiming::Token token) {
  bmwLinTiming.finish(kind,token,(uint32_t)esp_timer_get_time(),bmwLinTimingOverwritten());
}

// New NVS record: budget, start context, history and SOC baseline are one blob.
static void loadAdaptiveDay() {
  bool ok=prefs.getBytesLength("dayplan_v1")==sizeof(bmwAdaptiveDay) &&
    prefs.getBytes("dayplan_v1",&bmwAdaptiveDay,sizeof(bmwAdaptiveDay))==sizeof(bmwAdaptiveDay) &&
    bmwAdaptiveDay.valid();
  if(!ok){
    bmwAdaptiveDay.reset();
    // Existing firmware mid-cycle: retain legacy curve, do not invent start context.
    if(BmwDailyPlan::socOk(persistedSocCheckpoint))bmwAdaptiveDay.baselineSoc=persistedSocCheckpoint;
    bmwAdaptiveDay.seal();
  }
  bmwPlanSavedCheck=ok?bmwAdaptiveDay.check:0;
  // Public snapshot: start with empty history; no private driving record or dated migration.
  if(bmwAdaptiveDay.active(lastCycleServiceDay) && bmwAdaptiveDay.zone==BmwDailyPlan::OUTSIDE)
    bmwAdaptiveDay.recomputeBudget();
  bmwPlanSaveAt=millis();
}
static void persistAdaptiveDay() {
  bmwAdaptiveDay.seal();
  bmwPlanSaveAt=millis();
  if(bmwAdaptiveDay.check==bmwPlanSavedCheck)return;
  const auto timing=bmwLinTimingOpBegin();
  const uint32_t flash=linMeterFlashStart();
  const size_t written=prefs.putBytes("dayplan_v1",&bmwAdaptiveDay,sizeof(bmwAdaptiveDay));
  linMeterFlashEnd(LM_NVS,flash);
  bmwLinTimingOpEnd(BmwLinTiming::OP_NVS,timing);
  if(written==sizeof(bmwAdaptiveDay))bmwPlanSavedCheck=bmwAdaptiveDay.check;
  else Serial.println("DAYPLAN: NVS write failed; checkpoint retained for retry");
}
void savePersistentState(bool force = false) {
  // While the boundary is unresolved, do not overwrite the old cycle or its
  // time checkpoint. A power loss here can lose uncheckpointed fine counters;
  // the absolute odometer is recovered at next wake. No fake pause is inferred.
  if (wakeProcessingPending || (!force && vehicleSession==SESSION_UNKNOWN)) return;
  if (!force &&
      (!car.odoValid || !car.socValid)) {
    return;
  }

  if (!force) {
    // 0x2BB is incremental, therefore dCycle itself is persisted.
    // Keep flash writes moderate: about every 5 km or 5 minutes, plus a forced
    // save at every detected vehicle sleep.
    bool enoughDistance =
        fabsf(algo.dCycle - lastPersistDcycle) >= 5.0f;

    bool enoughTime =
        millis() - lastPersistMs >= 300000UL;

    if (!enoughDistance && !enoughTime) return;
  }

  const auto linTimingOp = bmwLinTimingOpBegin();
  const uint32_t linMeterNvsAt = linMeterFlashStart();
  prefs.putUInt("schema", NVS_SCHEMA_VERSION);
  prefs.putUChar("mode", (uint8_t)algo.mode);

  prefs.putFloat("odo0", algo.odoCycleStart);
  prefs.putFloat("dcyc", algo.dCycle);
  prefs.putFloat("dtarg", algo.dTarget);

  prefs.putUChar("lastout", (uint8_t)algo.request);
  prefs.putUChar("shortL", algo.shortCyclesLong);
  prefs.putBool("cycleok", !isnan(algo.odoCycleStart));
  prefs.putInt("daykey", lastCycleServiceDay);
  const BmwUrbanCheckpoint urbanCheckpoint = algo.urbanBudget.checkpoint(lastCycleServiceDay, algo.dCycle);
  prefs.putBytes("urban_v1", &urbanCheckpoint, sizeof(urbanCheckpoint));
  // Paired daily counters: saved with D_cycle using the existing 5-minute
  // checkpoint and the forced save at vehicle sleep. No extra write loop.
  prefs.putBool("fd_active",bmwDailyFuel.active);
  prefs.putInt("fd_key",bmwDailyFuel.dayKey);
  prefs.putUInt("fd_ul",bmwDailyFuel.fuelUl);
  prefs.putUInt("fd_dist",bmwDailyFuel.distanceUnits);
  prefs.putUInt("fd_sat",bmwDailyFuel.saturations);
  // 2.7.17: moving time persists with the same existing 5min/sleep cadence.
  prefs.putUInt("ds_magic",BMW_STATS_MAGIC);
  prefs.putInt("ds_day",bmwDayStats.currentKey);
  prefs.putUInt("ds_move",bmwDayStats.movingMs);
  prefs.putFloat("ds_base",bmwDayStats.baselineKm);
  prefs.putUChar("ds_flags",bmwDayStats.flags);
  prefs.putUInt("ds_enver",4);
  prefs.putFloat("ds_out",bmwDayStats.hvDrawKwh);
  prefs.putFloat("ds_in",bmwDayStats.hvChargeDriveKwh);
  prefs.putFloat("ds_regen",bmwDayStats.hvRecoveryKwh);
  prefs.putFloat("ds_icechg",bmwDayStats.hvIceChargeKwh);
  prefs.putFloat("ds_unsplit",bmwDayStats.hvUnknownKwh);
  prefs.putFloat("ds_drawmov",bmwDayStats.hvDrawMovingKwh);
  prefs.putFloat("ds_drawstop",bmwDayStats.hvDrawStoppedKwh);
  prefs.putFloat("ds_drawunk",bmwDayStats.hvDrawUnknownKwh);
  prefs.putFloat("ds_tweight",(float)bmwDayStats.ambientWeightedCMs);
  prefs.putUInt("ds_tms",bmwDayStats.ambientObservedMs);
  // 2.7.28: EV distance is checkpointed with D_cycle (5 min / 5 km / SLEEP).
  // Save whole fine-counter units in two 32-bit words (ESP Preferences).
  prefs.putInt("ev_day",bmwEvDistance.dayKey);
  prefs.putUInt("ev_lo",(uint32_t)bmwEvDistance.evUnits);
  prefs.putUInt("ev_hi",(uint32_t)(bmwEvDistance.evUnits>>32));
  prefs.putUInt("ev_clo",(uint32_t)bmwEvDistance.classifiedUnits);
  prefs.putUInt("ev_chi",(uint32_t)(bmwEvDistance.classifiedUnits>>32));
  prefs.putUInt("ev_ulo",(uint32_t)bmwEvDistance.unknownUnits);
  prefs.putUInt("ev_uhi",(uint32_t)(bmwEvDistance.unknownUnits>>32));
  prefs.putBool("ev_part",bmwEvDistance.partial);

  // General checkpoint. Update these only when the live values are valid.
  // dCycle/dTarget above are still safely persisted on a forced SLEEP save.
  if (car.socValid ||
      (force && isfinite(car.soc))) {
    prefs.putFloat("socchk", car.soc);
    persistedSocCheckpoint = car.soc;
  }

  if (car.odoValid ||
      (force && isfinite(car.odo))) {
    prefs.putFloat("odochk", car.odo);
    persistedOdoCheckpoint = car.odo;
  }

  DateTimeValue dt;
  if (getDateTime(dt) && dt.valid) {
    persistedLastSeenEpoch = dt.epochLocal;
    prefs.putULong("seenepoch", persistedLastSeenEpoch);
  }

  linMeterFlashEnd(LM_NVS, linMeterNvsAt);
  bmwLinTimingOpEnd(BmwLinTiming::OP_NVS,linTimingOp);
  lastPersistDcycle = algo.dCycle;
  lastPersistMs = millis();
  if(force)persistAdaptiveDay();
}

void saveSleepCheckpoint(float soc, float odo, uint32_t epochLocal) {
  if (isnan(soc) || isnan(odo)) return;

  persistedSleepSoc = soc;
  persistedSleepOdo = odo;
  persistedSleepEpoch = epochLocal;

  const auto linTimingOp = bmwLinTimingOpBegin();
  const uint32_t linMeterNvsAt = linMeterFlashStart();
  prefs.putFloat("slpsoc", persistedSleepSoc);
  prefs.putFloat("slpodo", persistedSleepOdo);
  prefs.putULong("slpepoch", persistedSleepEpoch);
  linMeterFlashEnd(LM_NVS,linMeterNvsAt);
  bmwLinTimingOpEnd(BmwLinTiming::OP_NVS,linTimingOp);
}

void clearSleepCheckpoint() {
  persistedSleepSoc = NAN;
  persistedSleepOdo = NAN;
  persistedSleepEpoch = 0;

  const auto linTimingOp = bmwLinTimingOpBegin();
  const uint32_t linMeterNvsAt = linMeterFlashStart();
  prefs.remove("slpsoc");
  prefs.remove("slpodo");
  prefs.remove("slpepoch");
  linMeterFlashEnd(LM_NVS,linMeterNvsAt);
  bmwLinTimingOpEnd(BmwLinTiming::OP_NVS,linTimingOp);
}

void loadPersistentState() {
  algo.mode = MODE_URBAN;
  algo.shortCyclesLong = 0;

  uint32_t storedSchema = prefs.getUInt("schema", 0);

  if (storedSchema == NVS_SCHEMA_VERSION) {
    algo.odoCycleStart = prefs.getFloat("odo0", NAN);
    algo.dCycle = prefs.getFloat("dcyc", 0.0f);
    algo.dTarget = prefs.getFloat("dtarg", TARGET_BLOCK_KM);

    algo.request =
        (RequestedMode)prefs.getUChar(
            "lastout",
            REQUEST_EV);

    persistedSocCheckpoint =
        prefs.getFloat("socchk", NAN);

    persistedOdoCheckpoint =
        prefs.getFloat("odochk", NAN);

    lastCycleServiceDay =
        prefs.getInt("daykey", INT32_MIN);

    persistedSleepSoc =
        prefs.getFloat("slpsoc", NAN);

    persistedSleepOdo =
        prefs.getFloat("slpodo", NAN);

    persistedSleepEpoch =
        prefs.getULong("slpepoch", 0);

    persistedLastSeenEpoch =
        prefs.getULong("seenepoch", 0);

    odoRecoveryPending =
        !isnan(persistedOdoCheckpoint);

  } else if (storedSchema == 4) {
    // First 2.6 builds already used K-CAN4, but FIX1 could migrate the old
    // v2.5 diagnostic-odometer baseline incorrectly. Load the state, then
    // repair only if it is clearly impossible.
    algo.odoCycleStart = prefs.getFloat("odo0", NAN);
    algo.dCycle = prefs.getFloat("dcyc", 0.0f);
    algo.dTarget = prefs.getFloat("dtarg", TARGET_BLOCK_KM);

    algo.request =
        (RequestedMode)prefs.getUChar(
            "lastout",
            REQUEST_EV);

    persistedSocCheckpoint =
        prefs.getFloat("socchk", NAN);

    persistedOdoCheckpoint =
        prefs.getFloat("odochk", NAN);

    lastCycleServiceDay =
        prefs.getInt("daykey", INT32_MIN);

    persistedSleepSoc =
        prefs.getFloat("slpsoc", NAN);

    persistedSleepOdo =
        prefs.getFloat("slpodo", NAN);

    persistedSleepEpoch =
        prefs.getULong("slpepoch", 0);

    persistedLastSeenEpoch =
        prefs.getULong("seenepoch", 0);

    badKcanDistanceRepairPending =
        !isfinite(algo.dCycle) ||
        algo.dCycle < 0.0f ||
        algo.dCycle > TARGET_SANITY_MAX_KM ||
        algo.dTarget >= TARGET_SANITY_MAX_KM;

    odoRecoveryPending =
        !badKcanDistanceRepairPending &&
        !isnan(persistedOdoCheckpoint);

  } else if (storedSchema == 2 ||
             storedSchema == 3) {
    // Migration from <=2.5.
    //
    // IMPORTANT: the old odo0 came from a different diagnostic source and is
    // NOT numerically comparable with K-CAN4 0x330.  Never do:
    //     car.odo - old_odo0
    // because that creates values such as ~193,000 km.
    //
    // We preserve the user's last requested mode/day marker, but establish a
    // clean K-CAN4 distance baseline once on first wake.
    algo.odoCycleStart = NAN;
    algo.dCycle = 0.0f; algo.urbanBudget.reset();
    algo.dTarget = TARGET_BLOCK_KM;

    algo.request =
        (RequestedMode)prefs.getUChar(
            "lastout",
            REQUEST_EV);

    persistedSocCheckpoint =
        prefs.getFloat("socchk", NAN);

    persistedOdoCheckpoint = NAN;

    lastCycleServiceDay =
        prefs.getInt("daykey", INT32_MIN);

    persistedSleepSoc =
        prefs.getFloat("slpsoc", persistedSocCheckpoint);

    persistedSleepOdo = NAN;

    persistedSleepEpoch =
        prefs.getULong("slpepoch", 0);

    persistedLastSeenEpoch =
        prefs.getULong("seenepoch", 0);

    legacyDistanceMigrationPending = true;
    odoRecoveryPending = false;

  } else {
    algo.odoCycleStart = NAN;
    algo.dCycle = 0.0f; algo.urbanBudget.reset();
    algo.dTarget = TARGET_BLOCK_KM;
    algo.request = REQUEST_EV;

    persistedSocCheckpoint = NAN;
    persistedOdoCheckpoint = NAN;

    persistedSleepSoc = NAN;
    persistedSleepOdo = NAN;
    persistedSleepEpoch = 0;
    persistedLastSeenEpoch = 0;

    lastCycleServiceDay = INT32_MIN;

    legacyDistanceMigrationPending = false;
    odoRecoveryPending = false;

    prefs.putUInt("schema", NVS_SCHEMA_VERSION);
    prefs.putFloat("dcyc", 0.0f);
    prefs.putFloat("dtarg", TARGET_BLOCK_KM);
    prefs.putBool("cycleok", false);
    prefs.putInt("daykey", lastCycleServiceDay);

    prefs.remove("socchk");
    prefs.remove("odochk");
    clearSleepCheckpoint();
  }

  if (!isfinite(algo.dCycle) || algo.dCycle < 0.0f) {
    algo.dCycle = 0.0f; algo.urbanBudget.reset();
  }

  // Migration 2.7.12 -> 2.7.13: previously persisted dtarg may be
  // 200/300/... km. Preserve dCycle/day/SOC, but rebind the reference to
  // 100 km; the next normal NVS checkpoint stores the stable reference.
  algo.dTarget = TARGET_BLOCK_KM;

  // Never let obviously corrupt persisted distance drive the rolling target.
  if (algo.dCycle > TARGET_SANITY_MAX_KM) {
    badKcanDistanceRepairPending = true;
  }

  // First install after 2.7.5: no previous daily fuel history exists.
  // Recover only checkpoints belonging to the SAME service cycle as D_cycle.
  const bool storedFuelActive=prefs.getBool("fd_active",false);
  const int32_t storedFuelKey=prefs.getInt("fd_key",INT32_MIN);
  if(storedFuelActive && storedFuelKey==lastCycleServiceDay){
    bmwDailyFuel.active=true;
    bmwDailyFuel.dayKey=storedFuelKey;
    bmwDailyFuel.fuelUl=prefs.getUInt("fd_ul",0);
    bmwDailyFuel.distanceUnits=prefs.getUInt("fd_dist",0);
    bmwDailyFuel.saturations=prefs.getUInt("fd_sat",0);
  }else{
    bmwDailyFuel.reset(lastCycleServiceDay);
  }
  BmwUrbanCheckpoint urbanCheckpoint = {};
  const bool urbanKeyExists = prefs.isKey("urban_v1");
  const bool urbanRead = prefs.getBytesLength("urban_v1") == sizeof(urbanCheckpoint) &&
      prefs.getBytes("urban_v1", &urbanCheckpoint, sizeof(urbanCheckpoint)) == sizeof(urbanCheckpoint);
  algo.urbanBudget.restore(lastCycleServiceDay, algo.dCycle,
      urbanRead ? &urbanCheckpoint : nullptr, !urbanKeyExists);
  lastPersistDcycle = algo.dCycle;
  // If installed mid-cycle the unmeasured earlier EV distance is unknown.
  // Restoring from the same NVS checkpoint preserves continuity across boots.
  if(prefs.getInt("ev_day",INT32_MIN)==lastCycleServiceDay &&
     prefs.isKey("ev_lo") && prefs.isKey("ev_clo")) {
    const uint64_t ev=((uint64_t)prefs.getUInt("ev_hi",0)<<32)|prefs.getUInt("ev_lo",0);
    const uint64_t cl=((uint64_t)prefs.getUInt("ev_chi",0)<<32)|prefs.getUInt("ev_clo",0);
    const uint64_t un=((uint64_t)prefs.getUInt("ev_uhi",0)<<32)|prefs.getUInt("ev_ulo",0);
    bmwEvDistance.restore(lastCycleServiceDay,ev,cl,un,prefs.getBool("ev_part",false));
  } else {
    bmwEvDistance.reset(lastCycleServiceDay);
    bmwEvDistance.partial=algo.dCycle>0.02f;
  }
}

// -------------------------- Daily moving statistics 2.7.17 -----------
// Two alternating NVS archive copies: a write interruption preserves an
// earlier validated copy. Archives are written only at day change, not at 1Hz.
void loadDailyStatistics() {
  // OTA boot safety 2.7.20: DO NOT create 2 copies of each of the three
  // NVS archive formats on the Arduino task stack (2*(1996+1456+1096) B).
  // A SINGLE ~2 kB static scratch is reused across sequential reads.
  // The global bmwDayStats.history keeps the newest validated archive.
  // No NVS slot is erased or rewritten during migration.
  static union BmwDailyNvsScratch {
    BmwStatsArchive v4;
    BmwEnergy19Archive v3;
    BmwEnergy18Archive v2;
    BmwLegacyStatsArchive v1;
  } scratch;
  static_assert(sizeof(BmwDailyNvsScratch) == sizeof(BmwStatsArchive),
                "NVS scratch must be exactly one largest archive");
  bool loaded = false;
  const char* recoveredFrom = "empty";

  // Prefer format v4; compare BOTH alternating copies by serial number.
  for (int i = 0; i < 2; ++i) {
    const char* slot = (i == 0) ? "ds4_a" : "ds4_b";
    if (prefs.getBytesLength(slot) != sizeof(scratch.v4) ||
        prefs.getBytes(slot, &scratch.v4, sizeof(scratch.v4)) != sizeof(scratch.v4) ||
        !bmwStatsArchiveValid(scratch.v4)) continue;
    if (!loaded || (int32_t)(scratch.v4.serial - bmwDayStats.history.serial) >= 0) {
      bmwDayStats.history = scratch.v4;
      loaded = true;
      recoveredFrom = slot;
    }
  }

  // Older v3 (2.7.19/2.7.20) archives, migrated without replaying energy.
  if (!loaded) {
    for (int i=0;i<2;++i) {
      const char* slot=(i==0)?"ds3_a":"ds3_b";
      if(prefs.getBytesLength(slot)!=sizeof(scratch.v3) ||
         prefs.getBytes(slot,&scratch.v3,sizeof(scratch.v3))!=sizeof(scratch.v3) ||
         !bmwEnergy19ArchiveValid(scratch.v3)) continue;
      if(!loaded || (int32_t)(scratch.v3.serial-bmwDayStats.history.serial)>=0){
        bmwMigrateEnergy19Archive(scratch.v3,bmwDayStats.history);
        loaded=true;recoveredFrom=slot;
      }
    }
  }

  // Older v2 energy archive. Migrate the selected record immediately into
  // global storage; do not retain another large local array.
  if (!loaded) {
    for (int i = 0; i < 2; ++i) {
      const char* slot = (i == 0) ? "ds2_a" : "ds2_b";
      if (prefs.getBytesLength(slot) != sizeof(scratch.v2) ||
          prefs.getBytes(slot, &scratch.v2, sizeof(scratch.v2)) != sizeof(scratch.v2) ||
          !bmwEnergy18ArchiveValid(scratch.v2)) continue;
      if (!loaded || (int32_t)(scratch.v2.serial - bmwDayStats.history.serial) >= 0) {
        bmwMigrateEnergy18Archive(scratch.v2, bmwDayStats.history);
        loaded = true;
        recoveredFrom = slot;
      }
    }
  }

  // Original 2.7.17 archive. Energy values absent in this version remain
  // unknown/partial after migration; never fabricate numeric energy totals.
  if (!loaded) {
    for (int i = 0; i < 2; ++i) {
      const char* slot = (i == 0) ? "ds_a" : "ds_b";
      if (prefs.getBytesLength(slot) != sizeof(scratch.v1) ||
          prefs.getBytes(slot, &scratch.v1, sizeof(scratch.v1)) != sizeof(scratch.v1) ||
          !bmwLegacyArchiveValid(scratch.v1)) continue;
      if (!loaded || (int32_t)(scratch.v1.serial - bmwDayStats.history.serial) >= 0) {
        bmwMigrateLegacyArchive(scratch.v1, bmwDayStats.history);
        loaded = true;
        recoveredFrom = slot;
      }
    }
  }
  if (!loaded) bmwDayStats.resetArchive();
  Serial.printf("DAILY STATS BOOT: slot=%s count=%u serial=%lu, scratch=%u B\n",
                recoveredFrom, (unsigned)bmwDayStats.history.count,
                (unsigned long)bmwDayStats.history.serial,
                (unsigned)sizeof(scratch));
  const bool savedCurrent = prefs.getUInt("ds_magic", 0) == BMW_STATS_MAGIC &&
    prefs.getInt("ds_day", INT32_MIN) == lastCycleServiceDay &&
    lastCycleServiceDay != INT32_MIN;
  if (savedCurrent) {
    bmwDayStats.currentKey = lastCycleServiceDay;
    bmwDayStats.movingMs = prefs.getUInt("ds_move",0);
    bmwDayStats.baselineKm = prefs.getFloat("ds_base",0.0f);
    bmwDayStats.flags = prefs.getUChar("ds_flags",0);
    const uint32_t v=prefs.getUInt("ds_enver",0);
    if(v>=2) {
      bmwDayStats.hvDrawKwh=prefs.getFloat("ds_out",0.0f);
      bmwDayStats.hvChargeDriveKwh=prefs.getFloat("ds_in",0.0f);
    } else {
      bmwDayStats.hvDrawKwh=0.0;bmwDayStats.hvChargeDriveKwh=0.0;
      if(algo.dCycle>0.05f || bmwDayStats.movingMs>0 || bmwDailyFuel.fuelUl>0)
        bmwDayStats.flags |= BMW_STATS_ENERGY_PARTIAL;
    }
    if(v>=3) {
      bmwDayStats.hvRecoveryKwh=prefs.getFloat("ds_regen",0.0f);
      bmwDayStats.hvIceChargeKwh=prefs.getFloat("ds_icechg",0.0f);
      bmwDayStats.hvUnknownKwh=prefs.getFloat("ds_unsplit",0.0f);
    } else {
      // Previously measured charge is kept as unclassified, not fabricated.
      bmwDayStats.hvRecoveryKwh=0.0;
      bmwDayStats.hvIceChargeKwh=0.0;
      bmwDayStats.hvUnknownKwh=bmwDayStats.hvChargeDriveKwh;
      if(algo.dCycle>0.05f || bmwDayStats.movingMs>0 || bmwDailyFuel.fuelUl>0)
        bmwDayStats.flags |= BMW_STATS_CLASS_PARTIAL;
    }
    if(v>=4) {
      bmwDayStats.hvDrawMovingKwh=prefs.getFloat("ds_drawmov",0.0f);
      bmwDayStats.hvDrawStoppedKwh=prefs.getFloat("ds_drawstop",0.0f);
      bmwDayStats.hvDrawUnknownKwh=prefs.getFloat("ds_drawunk",0.0f);
      bmwDayStats.ambientWeightedCMs=prefs.getFloat("ds_tweight",0.0f);
      bmwDayStats.ambientObservedMs=prefs.getUInt("ds_tms",0);
    } else {
      // Existing daily gross kWh are preserved as unclassified, never attributed
      // retrospectively to motion or HVAC. Ambient data were not averaged before.
      bmwDayStats.hvDrawMovingKwh=0.0;bmwDayStats.hvDrawStoppedKwh=0.0;
      bmwDayStats.hvDrawUnknownKwh=bmwDayStats.hvDrawKwh;
      bmwDayStats.ambientWeightedCMs=0.0;bmwDayStats.ambientObservedMs=0;
      bmwDayStats.flags|=BMW_STATS_DRAW_PARTIAL | BMW_STATS_TEMP_PARTIAL;
    }
    bmwDayStats.lastAmbientTickMs=0;bmwDayStats.missingAmbientMs=0;
    bmwDayStats.lastTickMs=0;
    bmwDayStats.lastEnergyTickMs=0;
    bmwDayStats.hvSpeedTrend.reset();
  } else {
    bmwDayStats.start(lastCycleServiceDay,algo.dCycle,algo.dCycle>0.05f);
  }
}

void persistDailyArchive() {
  bmwDayStats.history.check = bmwStatsCheck(bmwDayStats.history);
  const char* slot = (bmwDayStats.history.serial & 1U) ? "ds4_a" : "ds4_b";
  const auto linTimingOp = bmwLinTimingOpBegin();
  const uint32_t linMeterNvsAt = linMeterFlashStart();
  const size_t written = prefs.putBytes(slot, &bmwDayStats.history,
                                         sizeof(bmwDayStats.history));
  linMeterFlashEnd(LM_ARCHIVE,linMeterNvsAt);
  bmwLinTimingOpEnd(BmwLinTiming::OP_ARCHIVE,linTimingOp);
  if (written != sizeof(bmwDayStats.history)) {
    Serial.printf("DAILY STATS WARNING: NVS archive save failed, wrote %u of %u bytes\n",
                  (unsigned)written, (unsigned)sizeof(bmwDayStats.history));
  }
}

void observeDailyMovingTime() {
  const uint32_t now = millis();
  const bool speedFresh = car.speedValid && lastSpeedOk != 0 &&
    (uint32_t)(now - lastSpeedOk) <= FRESH_SPEED_MS;
  const bool hvFresh = car.hvValid && lastHvOk != 0 &&
    (uint32_t)(now - lastHvOk) <= FRESH_HV_MS;
  const bool awake = vehicleSession == SESSION_AWAKE;
  bmwDayStats.observe(now, awake, speedFresh, car.speed);
  const bool rpmFresh = car.rpmValid && lastRpmOk!=0 &&
    (uint32_t)(now-lastRpmOk) <= FRESH_RPM_MS;
  const bool torqueFresh = lastGearboxTorqueOk != 0 &&
    (uint32_t)(now - lastGearboxTorqueOk) <= FRESH_GEARBOX_TORQUE_MS &&
    isfinite(car.gearboxTorqueNm);
  bmwDayStats.observeEnergy(now,awake,hvFresh,car.hvPowerKw,
                            speedFresh,car.speed,rpmFresh,(float)car.rpm,
                            torqueFresh,car.gearboxTorqueNm);
  bmwDayStats.observeAmbient(now,awake,bmwObs.ambient.fresh(now),
                             bmwObs.ambient.c);
  bmwEnergyWallet.observe(now,awake,speedFresh,car.speed,rpmFresh,
                          (float)car.rpmRaw,hvFresh,car.hvPowerKw);
}

// Archive old cycle BEFORE the existing routine clears D_cycle and daily fuel.
void finishDailyStatsBeforeReset() {
  if (lastCycleServiceDay != INT32_MIN &&
      bmwDayStats.currentKey == lastCycleServiceDay) {
    const BmwDailyRecord rec = bmwDayStats.snapshot(algo.dCycle,bmwDailyFuel.fuelUl);
    if (bmwDayStats.append(rec)) {
      persistDailyArchive();
      Serial.printf("DAILY STATS: archived day %ld, %.2f km, %.2f moving h\n",
                    (long)rec.dayKey,(double)rec.distanceKm,
                    (double)rec.movingMs/3600000.0);
    } else {
      Serial.println("DAILY STATS FULL: archive has 45 unexported days; no overwrite");
    }
  }
}

// -------------------------- Cycle handling -----------------
bool startNewDailyCycle(const DateTimeValue &dt, const String &why) {
  if (!car.odoValid || !dt.valid) return false;
  const BmwDailyRecord before=bmwDayStats.snapshot(algo.dCycle,bmwDailyFuel.fuelUl);
  const BmwDailyFuelMeter fuelNow=bmwDailyFuel;
  const BmwEvDistance evNow=bmwEvDistance;
  const double ambientNow=bmwDayStats.ambientWeightedCMs;
  const BmwDailyRecord &old=wakeBase.stats;
  const bool split=old.dayKey==lastCycleServiceDay;
  const float distance=split ? (wakeBase.useCumulativeDistance
      ? bmwDayDelta(algo.dCycle,old.distanceKm)
      : bmwDayDelta(car.fineDistanceKm,wakeBase.fineKm)) : 0.0f;
  const double excluded=split ? bmwDayDelta(algo.urbanBudget.excludedKm,wakeBase.excluded) : 0.0;
  if (split && old.dayKey!=INT32_MIN) {
    bmwAdaptiveDay.finish(old.dayKey,
      fmaxf(0.0f,old.distanceKm-(float)wakeBase.excluded),old.distanceKm,old.movingMs);
    if (bmwDayStats.append(old)) persistDailyArchive();
    else Serial.println("DAY ARCHIVE FULL: no overwrite");
  } else {
    // No immutable old-cycle snapshot: avoid introducing a mixed day into history.
    finishDailyStatsBeforeReset();
  }
  algo.odoCycleStart = split && isfinite(wakeBase.odo) &&
      car.odo>=wakeBase.odo && car.odo-wakeBase.odo<TARGET_SANITY_MAX_KM
      ? wakeBase.odo : car.odo;
  algo.dCycle = fmaxf(distance,car.odo-algo.odoCycleStart);
  algo.urbanBudget.reset();
  algo.urbanBudget.excludedKm=fmin((double)algo.dCycle,excluded);
  algo.dTarget = TARGET_BLOCK_KM;
  algo.phase = PHASE_NORMAL;
  lastCycleServiceDay = serviceDayKey(dt);
  bmwAdaptiveDay.begin(lastCycleServiceDay,(uint16_t)dt.hour*60U+dt.minute,
      BmwDailyPlan::socOk(wakePlanInitialSoc)?wakePlanInitialSoc:car.soc);
  bmwAdaptiveDay.baselineSoc=car.soc;
  bmwPlanCanWake.newDay(); // the new starting SOC already includes any overnight charge
  Serial.printf("DAYPLAN NEW: day=%ld minute=%u soc=%.1f history=%u provisional=%.2f\n",
    (long)lastCycleServiceDay,(unsigned)bmwAdaptiveDay.startMinute,(double)bmwAdaptiveDay.startSoc,
    (unsigned)bmwAdaptiveDay.count,(double)bmwAdaptiveDay.budgetKm);
  bmwDayStats.start(lastCycleServiceDay, 0.0f, !split || old.dayKey==INT32_MIN);
  bmwEvDistance.reset(lastCycleServiceDay);
  bmwDailyFuel.reset(lastCycleServiceDay);
  if (split) {
    bmwDailyFuel.active=fuelNow.active;
    bmwDailyFuel.fuelUl=bmwDayDelta(fuelNow.fuelUl,wakeBase.fuel.fuelUl);
    bmwDailyFuel.distanceUnits=bmwDayDelta(fuelNow.distanceUnits,wakeBase.fuel.distanceUnits);
    bmwDailyFuel.saturations=bmwDayDelta(fuelNow.saturations,wakeBase.fuel.saturations);
    bmwEvDistance.restore(lastCycleServiceDay,
      bmwDayDelta(evNow.evUnits,wakeBase.ev.evUnits),
      bmwDayDelta(evNow.classifiedUnits,wakeBase.ev.classifiedUnits),
      bmwDayDelta(evNow.unknownUnits,wakeBase.ev.unknownUnits),
      evNow.partial || algo.dCycle>distance+0.001f);
    bmwDayStats.movingMs=bmwDayDelta(before.movingMs,old.movingMs);
    bmwDayStats.flags|=before.flags; // conservative: do not claim complete data
    bmwDayStats.hvDrawKwh=bmwDayDelta(before.hvDrawKwh,old.hvDrawKwh);
    bmwDayStats.hvChargeDriveKwh=bmwDayDelta(before.hvChargeDriveKwh,old.hvChargeDriveKwh);
    bmwDayStats.hvRecoveryKwh=bmwDayDelta(before.hvRecoveryKwh,old.hvRecoveryKwh);
    bmwDayStats.hvIceChargeKwh=bmwDayDelta(before.hvIceChargeKwh,old.hvIceChargeKwh);
    bmwDayStats.hvUnknownKwh=bmwDayDelta(before.hvUnknownKwh,old.hvUnknownKwh);
    bmwDayStats.hvDrawMovingKwh=bmwDayDelta(before.hvDrawMovingKwh,old.hvDrawMovingKwh);
    bmwDayStats.hvDrawStoppedKwh=bmwDayDelta(before.hvDrawStoppedKwh,old.hvDrawStoppedKwh);
    bmwDayStats.hvDrawUnknownKwh=bmwDayDelta(before.hvDrawUnknownKwh,old.hvDrawUnknownKwh);
    bmwDayStats.ambientObservedMs=bmwDayDelta(before.ambientObservedMs,old.ambientObservedMs);
    bmwDayStats.ambientWeightedCMs=ambientNow-wakeBase.ambientWeighted;
    if(algo.dCycle>distance+0.001f) bmwDayStats.flags|=BMW_STATS_CAN_GAPS|BMW_STATS_PARTIAL;
  }
  bmwEnergyWallet.reset();
  bmwWalletPlan = BmwEnergyWallet::Plan();
  bmwWalletLastTrafficSampleMs = UINT32_MAX;
  bmwThresholdLatch.reset();
  legacyDistanceMigrationPending = false;
  odoRecoveryPending = false;
  algo.reason = why;
  // The caller clears PENDING and checkpoints the completed split once.
  return true;
}

// One-off user-authorised correction for the verified overnight 6 -> 7 Dec.
// Never run on another day or a cycle that has already been corrected.
static bool repairDecember7Cycle(const DateTimeValue &now) {
  if (!now.valid || serviceDayKey(now)!=20794 || now.hour<DAILY_CYCLE_HOUR ||
      lastCycleServiceDay!=20793 || !car.odoValid || car.odo<208826.0f ||
      car.odo-208826.0f>=TARGET_SANITY_MAX_KM || algo.dCycle<46.5f) return false;
  // Source: last 6 Dec log row, session SLEEP. No HV or EV counter available
  // in that CSV, so the repair must mark those statistics incomplete.
  wakeBase.stats={};
  wakeBase.stats.dayKey=20793;
  wakeBase.stats.distanceKm=46.578f;
  wakeBase.stats.fuelUl=3346300U;
  wakeBase.stats.measuredMovingKm=NAN;
  wakeBase.stats.flags=BMW_STATS_PARTIAL|BMW_STATS_ENERGY_PARTIAL|
    BMW_STATS_CLASS_PARTIAL|BMW_STATS_DRAW_PARTIAL|BMW_STATS_TEMP_PARTIAL;
  wakeBase.stats.hvDrawKwh=wakeBase.stats.hvChargeDriveKwh=NAN;
  wakeBase.stats.hvRecoveryKwh=wakeBase.stats.hvIceChargeKwh=wakeBase.stats.hvUnknownKwh=NAN;
  wakeBase.stats.hvDrawMovingKwh=wakeBase.stats.hvDrawStoppedKwh=wakeBase.stats.hvDrawUnknownKwh=NAN;
  wakeBase.stats.ambientMeanC=NAN;
  wakeBase.fuel.fuelUl=3346300U;
  wakeBase.fuel.distanceUnits=3749900U;
  wakeBase.fuel.saturations=0;
  wakeBase.odo=208826.0f;
  wakeBase.useCumulativeDistance=true;
  wakeBase.excluded=4.647;
  if (!startNewDailyCycle(now,"REPAIR 07.12: separare zi confirmata de jurnal")) return false;
  // Old and current HV/moving/EV totals cannot be separated from the CSV.
  // Start those measurements at repair, visibly partial, not as full-day data.
  bmwDayStats.start(lastCycleServiceDay,algo.dCycle,true);
  bmwDayStats.flags|=BMW_STATS_CLASS_PARTIAL|BMW_STATS_DRAW_PARTIAL|BMW_STATS_TEMP_PARTIAL;
  bmwEvDistance.reset(lastCycleServiceDay); bmwEvDistance.gap();
  Serial.printf("DAY REPAIR 20793->20794: today=%.3f urban=%.3f fuel=%.4f (partial)\n",
    (double)algo.dCycle,(double)algo.urbanBudget.urbanKm(algo.dCycle),(double)bmwDailyFuel.liters());
  return true;
}

void observeIntermediateCharge(float deltaSoc) {
  if (deltaSoc < CHARGE_MIN_RISE) return;

  // Partial and full daytime charging increase real SOC, but neither
  // reset D_cycle nor restart the continuous target curve.
  algo.reason =
      "Incarcare intermediara observata: +" +
      String(deltaSoc, (unsigned int)1) +
      "% SOC; plan continuu, fara reset de distanta";
}

// -------------------------- v2.2 transient/session reset ----
void clearTrafficHistory() {
  histHead = 0;
  histCount = 0;
  lastTrafficSampleMs = 0;
  trafficHistoryStartMs = 0;
  memset(histValid, 0, sizeof(histValid));
  memset(timeHistMs, 0, sizeof(timeHistMs));

  stationarySinceMs = 0;
  currentStationarySec = 0;
  longStopActive = false;

  algo.vAvg180 = 0.0f;
  algo.vMoving180 = 0.0f;
  algo.p20 = 0.0f;
  algo.p3 = 0.0f;
  algo.nStop = 0;
  algo.varV = 0.0f;
  algo.jamScore = 0.0f;
  algo.cTraffic = 0.0f;
  algo.trafficState = TRAFFIC_FLUID;
  stopTrafficRecovery.reset();
}

void resetTransientDriveState(const String &why) {
  clearTrafficHistory();

  bmwSportEntry.reset();
  bmwEvPrep.reset();

  launchEvActive = false;
  launchReleaseKmh = BmwLaunchStrategy::BASE_KMH;
  launchBaseKmh = BmwLaunchStrategy::BASE_KMH;
  launchIceIntent.reset();
  normalIceIntent.reset();
  launchManeuver.reset();
  driverAcceleration.reset();
  launchThresholdPairActive = false;
  launchThresholdPairSportKmh = BmwLaunchStrategy::BASE_KMH;
  launchThresholdPairEvKmh = BmwLaunchStrategy::returnEvKmh(launchThresholdPairSportKmh);
  speedDowntrend.reset();
  bmwEvMotion.reset(); bmwEvPrep.reset(); bmwEvAfterReturn.reset(); bmwModeIntent.clear();
  bmwAdaptiveEv.reset(); // no traffic learning across independent sessions
  bmwEnergyWallet.resetTime(); // retain same-day EV cost, never bridge a CAN gap
  bmwWalletPlan = BmwEnergyWallet::Plan();
  bmwWalletLastTrafficSampleMs = UINT32_MAX;
  bmwThresholdLatch.reset(); // No threshold policy carried over CAN sleep / new session
  requestBeforeLaunch = REQUEST_EV;
  bmwBootSync.reset(); // no assumed EV/SPORT at boot or wake
  bmwWarmup.reset(); // no thermal latch or timer across sleep/wake

  // Never carry thermal certainty across a sleeping vehicle. Fresh oil/coolant
  // data will rebuild the state after wake.
  algo.iceOn = false;
  algo.iceWarm = false;
  algo.thermalKnown = false;

  // Fine distance and HV-power windows never bridge two vehicle sessions.
  fineCounterInitialized = false;
  lastFineCounterMs = 0;
  car.fineDistanceValid = false;
  lastFineDistanceOk = 0;

  hvPowerHistHead = 0;
  hvPowerHistCount = 0;
  lastHvPowerHistInsertMs = 0;
  lastHvStandstillSampleMs = 0;

  algo.hvDischargeAvg10 = NAN;
  algo.hvNetAvg5 = NAN;
  algo.hvHighDrawSec10 = NAN;
  algo.hvDischargeAvg10Valid = false;
  algo.hvNetAvg5Valid = false;
  algo.hvHighDrawSec10Valid = false;

  glideTrialState = GLIDE_IDLE;
  glideTrialStartedMs = 0;
  glideCooldownUntilMs = 0;
  glideStatus = "IDLE";
  glideHistory.reset();
  bmwShadowMonitor.reset();
  evEconomyLatch = false;
  evEconomyNetEligible = false;
  evEconomyExitSinceMs = 0;

  // Placeholder only: AUTO-LIN is gated until fresh RPM determines the
  // initial observed ICE state. NEVER send this placeholder to the BMW.
  algo.request = REQUEST_EV;
  algo.normalSportHysteresis = false;
  algo.normalEvHysteresis = false;
  algo.reason = why;

  // A physical session boundary also invalidates any remembered LIN action.
  // The new session will be evaluated from fresh vehicle/driver state.
  resetLinControlState("sesiune noua / reset tranzitoriu");
}

bool driveCoreFreshForWake(uint32_t now) {
  bool speedFresh =
      lastSpeedOk != 0 &&
      (uint32_t)(now - lastSpeedOk) <= FRESH_SPEED_MS;

  bool socFresh =
      lastSocOk != 0 &&
      (uint32_t)(now - lastSocOk) <= FRESH_SOC_MS;

  return speedFresh && socFresh &&
         car.speedValid && car.socValid;
}

bool driveCoreSilentForSleep(uint32_t now) {
  bool speedSilent =
      lastSpeedOk == 0 ||
      (uint32_t)(now - lastSpeedOk) > SESSION_SLEEP_TIMEOUT_MS;

  bool socSilent =
      !bmwSocStability.seenUsableRaw ||
      (uint32_t)(now - bmwSocStability.lastUsableRawMs) > SESSION_SLEEP_TIMEOUT_MS;

  bool hvSilent =
      lastHvOk == 0 ||
      (uint32_t)(now - lastHvOk) > SESSION_SLEEP_TIMEOUT_MS;

  return speedSilent && socSilent && hvSilent;
}

uint32_t computePauseAcrossWake(const DateTimeValue &nowDt) {
  // Best case: ESP32 stayed powered, therefore millis() is exact.
  if (sessionSleepStartedMs != 0) {
    return (uint32_t)((millis() - sessionSleepStartedMs) / 1000UL);
  }

  // Once getDateTime() is backed by the real BMW clock, this makes session
  // duration robust even across an ESP reboot.
  if (!nowDt.valid) return 0;
  return bmwPauseFromPersistedEpochs(
      nowDt.epochLocal, persistedSleepEpoch, persistedLastSeenEpoch);
}

void handleVehicleSleep(bool byParkedIdle) {
  const uint32_t now = millis();

  DateTimeValue dt;
  getDateTime(dt);

  vehicleSession = SESSION_SLEEP;
  autoLinSessionSleep(now);
  sessionSleepByParkedIdle = byParkedIdle;

  if (byParkedIdle && parkedIdleSinceMs != 0) {
    // Count the pause from the moment continuous parking actually began,
    // not from the 30-minute fallback threshold.
    sessionSleepStartedMs = parkedIdleSinceMs;
  } else {
    // For a data-silence transition, the last successful core response is
    // a better approximation of session end than "now + 15 s".
    uint32_t lastCoreOk = max(lastSpeedOk, lastOdoOk);
    sessionSleepStartedMs =
        lastCoreOk != 0 ? lastCoreOk : now;
  }

  // If a live charging baseline already exists, it is earlier and therefore
  // better than the last sampled SOC at the instant the ECUs go to sleep.
  float sleepSoc =
      !isnan(chargeBaseSoc) ? chargeBaseSoc : car.soc;
  float sleepOdo =
      !isnan(chargeBaseOdo) ? chargeBaseOdo : car.odo;

  if (!wakeProcessingPending && !isnan(sleepSoc) && !isnan(sleepOdo)) {
    uint32_t sleepEpoch = 0;
    if (dt.valid) {
      uint32_t elapsedSinceSessionEnd =
          (uint32_t)((now - sessionSleepStartedMs) / 1000UL);

      sleepEpoch =
          dt.epochLocal >= elapsedSinceSessionEnd
            ? dt.epochLocal - elapsedSinceSessionEnd
            : dt.epochLocal;
    }

    saveSleepCheckpoint(
        sleepSoc,
        sleepOdo,
        sleepEpoch);
  }

  chargeStillSince = 0;
  chargeBaseSoc = NAN;
  chargeBaseOdo = NAN;

  // Normal sleep is the important exact persistence point for the incremental
  // 0x2BB distance source.
  savePersistentState(true);
  if (!wakeProcessingPending) captureWakeBaseline(sleepOdo);

  // Preserve the last accepted SOC for the sleep checkpoint above. A real
  // sleep boundary requires a new qualified stream before AUTO can resume.
  bmwSocStability.invalidate();
  car.socValid = false;
  resetTransientDriveState(
      "VEHICLE SLEEP: stari tranzitorii sterse");
}

void handleVehicleWake(bool initialWake) {
  DateTimeValue dt;
  getDateTime(dt);

  if (!wakeProcessingPending) {
    wakePlanInitialSoc=car.socValid?car.soc:NAN;
    wakeStartedMs = millis();
    // Use immutable pre-wake epochs, never a periodic write from this wake.
    if (sessionSleepStartedMs != 0)
      lastSessionPauseSec = (uint32_t)(wakeStartedMs-sessionSleepStartedMs)/1000UL;
    else
      lastSessionPauseSec = dt.valid ? bmwPauseFromPersistedEpochs(
        dt.epochLocal,wakeSleepEpoch,wakeSeenEpoch) : 0;
    wakePauseAwaitingClock = !dt.valid && sessionSleepStartedMs==0;
    dailyDecisionReason="PENDING";
    Serial.printf("DAY PENDING: key=%ld sleep=%lu seen=%lu pause=%lu clock=%u\n",
      (long)lastCycleServiceDay,(unsigned long)wakeSleepEpoch,
      (unsigned long)wakeSeenEpoch,(unsigned long)lastSessionPauseSec,(unsigned)dt.valid);
  }

  vehicleSession = SESSION_AWAKE;
  autoLinSessionWake(wakeStartedMs);
  if (!wakeProcessingPending) wakeWasInitial = initialWake;
  wakeProcessingPending = true;
  sessionSleepByParkedIdle = false;
  parkedIdleSinceMs = 0;

  resetTransientDriveState(
      initialWake
        ? "Prima sesiune dupa boot: astept SOC/ODO proaspete"
        : "WAKE: sesiune noua, trafic si timere resetate");

  sessionSleepStartedMs = 0;
}

void updateVehicleSession() {
  const uint32_t now = millis();

  if (vehicleSession == SESSION_AWAKE) {
    // Track a very long parked/charging period even if ECUs keep answering.
    if (car.speedValid &&
        car.rpmValid &&
        car.speed <= STOP_ENTER_KMH &&
        car.rpmRaw <= 100) {

      if (parkedIdleSinceMs == 0) {
        parkedIdleSinceMs = now;
      }

    } else {
      parkedIdleSinceMs = 0;
    }

    if (driveCoreSilentForSleep(now)) {
      handleVehicleSleep(false);
      return;
    }

    if (parkedIdleSinceMs != 0 &&
        (uint32_t)(now - parkedIdleSinceMs) >=
            SESSION_PARKED_TIMEOUT_MS) {

      handleVehicleSleep(true);
      return;
    }

    return;
  }

  if (vehicleSession == SESSION_SLEEP &&
      sessionSleepByParkedIdle) {

    // ECUs may still answer continuously during charging, so "fresh data"
    // alone must not wake the new session. Require real vehicle activity.
    bool activity =
        (car.speedValid &&
         car.speed > STOP_ENTER_KMH) ||
        (car.rpmValid &&
         car.rpmRaw > 100);

    if (activity) {
      handleVehicleWake(false);
    }
    return;
  }

  // UNKNOWN or data-silence SLEEP -> AWAKE only when both core signals are fresh.
  if (driveCoreFreshForWake(now)) {
    handleVehicleWake(
        vehicleSession == SESSION_UNKNOWN);
  }
}

bool maybeStartDailyCycle(const DateTimeValue &dt) {
  if (!dt.valid || !car.odoValid) return false;
  if (!dateTimeIsAfterDailyBoundary(dt)) return false;

  const int32_t todayKey = serviceDayKey(dt);
  if (todayKey == INT32_MIN) return false;

  // Never reset twice in the same 03:00 -> 02:59 service day.
  if (lastCycleServiceDay != INT32_MIN && todayKey <= lastCycleServiceDay) return false;

  bool pauseQualified =
      lastSessionPauseSec >= DAILY_MIN_PAUSE_SEC;

  // First v2.0 initialization has no trustworthy previous session duration.
  // Allow it to establish a base cycle once; after daykey exists we never
  // fake the >=3 h pause condition.
  if (wakeWasInitial &&
      lastCycleServiceDay == INT32_MIN) {
    pauseQualified = true;
  }

  if (!pauseQualified || !bmwDailyResetAllowed(dt.epochLocal,lastCycleServiceDay,
        lastSessionPauseSec,DAILY_CYCLE_HOUR,DAILY_MIN_PAUSE_SEC,
        wakeWasInitial && lastCycleServiceDay==INT32_MIN)) return false;

  String why =
      "Ciclu nou: prima pornire dupa 03:00, pauza " +
      String(lastSessionPauseSec / 60UL) +
      " min";

  if (wakeWasInitial &&
      lastSessionPauseSec == 0) {
    why =
        "Ciclu nou v2.0 initializat la prima sesiune dupa 03:00";
  }

  return startNewDailyCycle(dt, why);
}

void processWakeEvents() {
  if (vehicleSession != SESSION_AWAKE ||
      !wakeProcessingPending ||
      !car.socValid ||
      !car.odoValid) {
    return;
  }

  // Freeze the first qualified SOC even if the date arrives much later.
  if(!BmwDailyPlan::socOk(wakePlanInitialSoc))wakePlanInitialSoc=car.soc;
  DateTimeValue dt;
  if (!getDateTime(dt) || !dt.valid) return; // wait for real clock

  // The first trusted time may arrive AFTER the car started to move.
  // Compute the timestamp of the ORIGINAL wake, not the later sync instant.
  // This prevents a late time-sync from inventing extra parked hours or
  // treating a pre-03:00 wake as the first wake after 03:00.
  const uint32_t wakeEpoch = bmwWakeEpochAtFirstClock(
      dt.epochLocal, wakeStartedMs, millis());
  DateTimeValue wakeDt = dt;
  if (wakeEpoch != 0) {
    localEpochToDateTime(wakeEpoch, wakeDt);
    wakeDt.fromVehicle = dt.fromVehicle;
  }

  if (wakePauseAwaitingClock) {
    // A power-off wake had no valid time at the moment CAN first became
    // available. Use only NVS checkpoints made before this boot. If neither
    // checkpoint exists, the pause remains unknown (0), NOT a fake 3 hours.
    lastSessionPauseSec = bmwPauseFromPersistedEpochs(
        wakeDt.epochLocal, wakeSleepEpoch, wakeSeenEpoch);
    wakePauseAwaitingClock = false;
  }

  // First reconcile the actual, known incident; thereafter use normal rules.
  dailyLastWakeEpoch=wakeDt.epochLocal;
  const int32_t priorDayKey=lastCycleServiceDay;
  const bool repaired=repairDecember7Cycle(dt);
  bool newDailyCycle=repaired;
  if (!newDailyCycle) newDailyCycle=maybeStartDailyCycle(wakeDt);
  dailyDecisionReason=repaired?"REPAIR_0712":newDailyCycle?"NEW_DAY":
      !dateTimeIsAfterDailyBoundary(wakeDt)?"BEFORE_03":
      serviceDayKey(wakeDt)<=priorDayKey?"SAME_OR_OLDER_DAY":
      lastSessionPauseSec<DAILY_MIN_PAUSE_SEC?"PAUSE_LT_3H_OR_UNKNOWN":"NOT_QUALIFIED";
  Serial.printf("DAY %s: wake=%lu sleep=%lu seen=%lu pause=%lu key=%ld current=%ld\n",
    newDailyCycle?"NEW":"CONTINUE",(unsigned long)wakeDt.epochLocal,
    (unsigned long)wakeSleepEpoch,(unsigned long)wakeSeenEpoch,
    (unsigned long)lastSessionPauseSec,(long)serviceDayKey(wakeDt),(long)lastCycleServiceDay);

  if (!newDailyCycle) {
    if (badKcanDistanceRepairPending) {
      // Repair the known early-2.6 migration fault.
      // We cannot reconstruct today's already-travelled fine distance from the
      // incompatible old baseline, so establish a clean K-CAN4 origin now.
      algo.odoCycleStart = car.odo;
      algo.dCycle = 0.0f; algo.urbanBudget.reset();
      algo.dTarget = TARGET_BLOCK_KM;

      badKcanDistanceRepairPending = false;
      legacyDistanceMigrationPending = false;
      odoRecoveryPending = false;

      algo.reason =
          "FIX2: D_cycle corupt reparat; baza K-CAN4 resetata la 0 km";

      savePersistentState(true);

    } else if (legacyDistanceMigrationPending) {
      // Clean one-time migration from <=2.5: old absolute odometer source is
      // incompatible with 0x330, therefore start the K-CAN4 accumulator here.
      algo.odoCycleStart = car.odo;
      algo.dCycle = 0.0f; algo.urbanBudget.reset();
      algo.dTarget = TARGET_BLOCK_KM;

      legacyDistanceMigrationPending = false;
      odoRecoveryPending = false;

      algo.reason =
          "Migrare K-CAN4: D_cycle pornit curat de la 0 km";

      savePersistentState(true);

    } else if (odoRecoveryPending &&
               !isnan(persistedOdoCheckpoint)) {
      // Recovery after an unexpected reboot: add only whole kilometres that
      // definitely appeared in absolute 0x330 after the last persisted dCycle.
      float coarseDelta =
          car.odo - persistedOdoCheckpoint;

      if (coarseDelta > 0.0f &&
          coarseDelta < 1000.0f) {
        const float recoveredD = fmaxf(algo.dCycle, car.odo - algo.odoCycleStart);
        if (recoveredD > algo.dCycle + 0.001f)
          bmwDayStats.flags |= BMW_STATS_CAN_GAPS;
        algo.dCycle = recoveredD;
        bmwEvDistance.gap();
      }

      odoRecoveryPending = false;
    }
  } else {
    legacyDistanceMigrationPending = false;
    odoRecoveryPending = false;
  }

  // Adaptive charging is resolved only by the independent CAN-return qualifier.
  // Never credit the legacy sleep SOC and never reset distance.
  clearSleepCheckpoint();

  if (isnan(algo.odoCycleStart)) {
    algo.odoCycleStart = car.odo;
    algo.dCycle = 0.0f; algo.urbanBudget.reset();
    algo.dTarget = TARGET_BLOCK_KM;
  }

  wakeProcessingPending = false;
  wakeWasInitial = false;
  wakePauseAwaitingClock = false;

  savePersistentState(true);
}

// Detect charging while the ESP32 and vehicle ECUs remain awake.
//
// Charging detection is now telemetry/state awareness only:
// - FULL SOC is not a cycle reset trigger;
// - partial/full charging never resets continuous daily SOC curve;
// - the energy gain is represented only by SOC_real / E_SOC.
//
void detectLiveCharging() {
  if (vehicleSession != SESSION_AWAKE ||
      !car.speedValid ||
      !car.rpmValid ||
      !car.socValid ||
      !car.odoValid) {
    return;
  }

  bool stationary =
      car.speed <= STOP_ENTER_KMH &&
      car.rpmRaw <= 100;

  if (stationary) {
    if (chargeStillSince == 0) {
      chargeStillSince = millis();
      chargeBaseSoc = car.soc;
      chargeBaseOdo = car.odo;
    }
    return;
  }

  // Movement ended the stationary episode. If SOC rose while ODO stayed put,
  // record the charge event, but do not alter the distance horizon.
  if (!isnan(chargeBaseSoc) &&
      !isnan(chargeBaseOdo)) {

    float socRise = car.soc - chargeBaseSoc;
    float odoDelta =
        fabsf(car.odo - chargeBaseOdo);

    if (odoDelta <= CHARGE_MAX_ODO_DELTA &&
        socRise >= CHARGE_MIN_RISE) {
      observeIntermediateCharge(socRise);
    }
  }

  chargeStillSince = 0;
  chargeBaseSoc = NAN;
  chargeBaseOdo = NAN;
}

// Observe actual CAN availability, not LIN power or the virtual parked-idle session.
static void updateAdaptiveDay() {
  const uint32_t now=millis();
  const bool present=lastAnyCanRx && (uint32_t)(now-lastAnyCanRx)<=5000U &&
      !driveCoreSilentForSleep(now);
  const bool wasPending=bmwPlanCanWake.pending;
  const bool loss=bmwPlanCanWake.update(present,now);
  if(loss){
    // No fresh SOC after loss. The last qualified value was retained in RAM.
    // If a short return had not been qualified, keep the earlier baseline.
    if(!wasPending)persistAdaptiveDay();
    return;
  }
  if(!present)return;

  const bool dayKnown=vehicleSession==SESSION_AWAKE && !wakeProcessingPending &&
      lastCycleServiceDay!=INT32_MIN;
  const bool socFresh=car.socValid && lastSocOk &&
      (uint32_t)(now-lastSocOk)<=FRESH_SOC_MS && BmwDailyPlan::socOk(car.soc);
  if(dayKnown && bmwAdaptiveDay.active(lastCycleServiceDay) &&
      bmwAdaptiveDay.zone==BmwDailyPlan::UNKNOWN &&
      algo.dCycle<=BmwDailyPlan::GPS_MAX_START_KM &&
      bmwLastStopGpsValid && (int32_t)(bmwLastStopGpsCapturedAtMs-wakeStartedMs)>=0 &&
      (uint32_t)(now-bmwLastStopGpsCapturedAtMs)<=10000U) {
    const auto zone=BmwDailyPlan::classify(bmwLastStopGpsLatitude,bmwLastStopGpsLongitude);
    if(zone!=BmwDailyPlan::UNKNOWN){
      bmwAdaptiveDay.rebase(zone);
      Serial.printf("DAYPLAN GPS: zone=%u base=%.2f budget=%.2f history=%u\n",
        (unsigned)zone,(double)bmwAdaptiveDay.baseKm,(double)bmwAdaptiveDay.budgetKm,
        (unsigned)bmwAdaptiveDay.count);
      persistAdaptiveDay();
    }
  }
  if(!dayKnown||!socFresh)return;
  if(bmwPlanCanWake.pending){
    if(!bmwPlanCanWake.ready(now))return;
    const float prior=bmwAdaptiveDay.baselineSoc;
    float added=0;
    if(bmwAdaptiveDay.active(lastCycleServiceDay))added=bmwAdaptiveDay.credit(car.soc);
    bmwAdaptiveDay.baselineSoc=car.soc;
    bmwPlanCanWake.resolved();
    // One atomic blob prevents a reboot from replaying an already-applied charge.
    persistAdaptiveDay();
    Serial.printf("DAYPLAN CAN RETURN: old=%.1f new=%.1f credit_km=%.2f budget=%.2f\n",
      (double)prior,(double)car.soc,(double)added,(double)bmwAdaptiveDay.budgetKm);
    return;
  }
  bmwAdaptiveDay.baselineSoc=car.soc;
  if((uint32_t)(now-bmwPlanSaveAt)>=180000UL)persistAdaptiveDay();
}

// -------------------------- Temporary DKOMBI time probe -----
//
// This is intentionally separate from getDateTime(). It cannot influence the
// algorithm. It only sends slow, read-only UDS 0x22 requests to DKOMBI while
// stationary and reports positive replies over USB Serial.
//
// First pass: scan 0x4000...0x40FF.
// Second pass: repeatedly poll only DIDs that answered positively.
// This gives us changing payloads to compare against the actual dashboard time.
String bytesToHex(const uint8_t *data, uint8_t len) {
  String out;
  out.reserve(len * 3 + 1);

  char b[4];
  for (uint8_t i = 0; i < len; i++) {
    snprintf(b, sizeof(b), "%02X", data[i]);
    if (i) out += ' ';
    out += b;
  }
  return out;
}

bool timeProbeDidAlreadyKnown(uint16_t did) {
  for (uint8_t i = 0; i < timeProbePositiveCount; i++) {
    if (timeProbePositiveDids[i] == did) return true;
  }
  return false;
}

void rememberPositiveTimeProbeDid(uint16_t did) {
  if (timeProbeDidAlreadyKnown(did)) return;
  if (timeProbePositiveCount >= TIME_PROBE_MAX_POSITIVE) return;

  timeProbePositiveDids[timeProbePositiveCount++] = did;
}

void timeProbeTick() {
  if (!TIME_PROBE_ENABLED) return;
  if (vehicleSession != SESSION_AWAKE) return;
  if (!car.speedValid || car.speed > 0.5f) {
    timeProbeStatus =
        "TIME PROBE: pauza pana cand masina e stationara";
    return;
  }

  uint32_t now = millis();
  if (now - lastTimeProbeMs < TIME_PROBE_INTERVAL_MS) return;
  lastTimeProbeMs = now;

  uint16_t did = 0;

  if (!timeProbeInitialScanDone) {
    did = timeProbeDid++;

    if (timeProbeDid > TIME_PROBE_DID_END) {
      timeProbeInitialScanDone = true;
      timeProbePollIndex = 0;
    }
  } else {
    if (timeProbePositiveCount == 0) {
      timeProbeStatus =
          "TIME PROBE: scan 40xx terminat, niciun DID pozitiv";
      return;
    }

    did =
        timeProbePositiveDids[
            timeProbePollIndex % timeProbePositiveCount];

    timeProbePollIndex =
        (timeProbePollIndex + 1) %
        timeProbePositiveCount;
  }

  uint8_t data[24];
  uint8_t n = 0;

  bool ok =
      bmwReadDid(
          0x60,       // validated DKOMBI destination
          0x660,      // validated DKOMBI response ID
          did,
          data,
          n,
          sizeof(data),
          700);

  if (ok) {
    rememberPositiveTimeProbeDid(did);

    String hex = bytesToHex(data, n);

    char label[24];
    snprintf(label, sizeof(label), "DID %04X", did);

    timeProbeStatus =
        String("TIME PROBE ") + label +
        " = " + hex;

    Serial.print("[TIME-PROBE][DKOMBI] ");
    Serial.print(label);
    Serial.print(" len=");
    Serial.print(n);
    Serial.print(" data=");
    Serial.println(hex);
  } else {
    // Keep USB readable: print progress only every 16 DIDs during the scan.
    if (!timeProbeInitialScanDone &&
        ((did - TIME_PROBE_DID_START) % 16 == 0)) {
      Serial.printf(
          "[TIME-PROBE] scan DKOMBI 0x%04X ... 0x%04X\n",
          did,
          TIME_PROBE_DID_END);
    }

    if (!timeProbeInitialScanDone) {
      char b[64];
      snprintf(
          b, sizeof(b),
          "TIME PROBE: scan DKOMBI %04X/%04X",
          did,
          TIME_PROBE_DID_END);
      timeProbeStatus = b;
    }
  }
}

// -------------------------- Traffic analyzer ----------------
//
// v2.0 rules:
// - the window is truly the last 180 seconds of wall time, not merely the
//   last 180 valid samples;
// - SLEEP/WAKE is a hard traffic boundary: no traffic state survives parking;
// - true standstill is excluded from Vmoving / P20 / creep;
// - a single stop cannot create JAM;
// - JAM requires repeated stop->go->stop structure;
// - an awake continuous stop >=90 s is LONG STOP;
// - C_traffic is coherent with the declared traffic state.

void addTrafficSample() {
  if (vehicleSession != SESSION_AWAKE ||
      !car.speedValid) {
    return;
  }

  const uint32_t now = millis();

  if (trafficHistoryStartMs == 0) {
    trafficHistoryStartMs = now;
  }

  const bool stationaryNow =
      car.speed <= STOP_ENTER_KMH;

  if (stationaryNow) {
    if (stationarySinceMs == 0) {
      // Snapshot BEFORE the first 0 km/h sample changes the classifier.
      // During a LONG STOP the live state is LONG_STOP, not pre-stop traffic.
      stopTrafficRecovery.capture((int)algo.trafficState,
                                  algo.cTraffic, algo.jamScore);
      stationarySinceMs = now;
    }

    currentStationarySec =
        (uint32_t)((now - stationarySinceMs) / 1000UL);

  } else {
    // A long stop is a history boundary, but NOT proof of congestion.
    // clearTrafficHistory() also resets recovery: save pre-stop context first.
    if (longStopActive) {
      const BmwStopRecovery previousContext = stopTrafficRecovery;
      clearTrafficHistory();
      // The first new sample below is already recorded at 'now'.
      // Keep the normal 1 Hz cadence instead of counting it twice.
      lastTrafficSampleMs = now;
      stopTrafficRecovery = previousContext;
      stopTrafficRecovery.beginAfterLongStop();
    }

    stationarySinceMs = 0;
    currentStationarySec = 0;
    longStopActive = false;
  }

  speedHist[histHead] = car.speed;
  odoHist[histHead] = car.fineDistanceKm;
  timeHistMs[histHead] = now;
  histValid[histHead] = true;

  histHead = (histHead + 1) % TRAFFIC_SAMPLES;
  if (histCount < TRAFFIC_SAMPLES) histCount++;
}

void calculateTraffic() {
  const uint32_t now = millis();
  const uint32_t windowMs =
      TRAFFIC_WINDOW_SEC * 1000UL;
  const uint32_t jamWindowMs =
      JAM_EVIDENCE_WINDOW_SEC * 1000UL;

  // 180 s display / slow-traffic metrics.
  uint16_t activeSamples = 0;
  uint16_t movingSamples = 0;
  uint16_t movingBelow20 = 0;
  uint16_t creepSamples = 0;

  float movingSum = 0.0f;
  float movingSum2 = 0.0f;

  // Separate, recent JAM evidence.
  uint16_t recentMovingSamples = 0;
  uint16_t recentMovingBelow20 = 0;
  uint16_t recentCreepSamples = 0;
  uint16_t recentStops = 0;

  float recentMovingSum = 0.0f;
  float recentMovingSum2 = 0.0f;

  uint32_t lastRecentStopMs = 0;

  // We need independent stop arming for the full history and the recent
  // evidence window. Only the recent one drives JAM.
  bool recentStopArmed = false;

  bool haveOldest = false;
  uint32_t oldestMs = 0;
  uint32_t newestMs = 0;
  float odoOld = NAN;
  float odoNew = NAN;

  uint16_t oldest =
      (histHead + TRAFFIC_SAMPLES - histCount) %
      TRAFFIC_SAMPLES;

  for (uint16_t i = 0; i < histCount; i++) {
    uint16_t idx =
        (oldest + i) % TRAFFIC_SAMPLES;

    if (!histValid[idx]) continue;

    const uint32_t ts = timeHistMs[idx];
    const uint32_t ageMs = (uint32_t)(now - ts);

    if (ageMs > windowMs) {
      continue;
    }

    const float v = speedHist[idx];
    activeSamples++;

    if (!haveOldest) {
      haveOldest = true;
      oldestMs = ts;
      odoOld = odoHist[idx];
    }

    newestMs = ts;
    odoNew = odoHist[idx];

    const bool stationary =
        v <= STOP_ENTER_KMH;

    const bool moving =
        v > STOP_ENTER_KMH;

    // Full 180 s movement metrics remain useful for display and SLOW.
    if (moving) {
      movingSamples++;
      movingSum += v;
      movingSum2 += v * v;

      if (v < 20.0f) movingBelow20++;
      if (v < STOP_REARM_KMH) creepSamples++;
    }

    // JAM evidence is intentionally limited to the most recent 90 s.
    if (ageMs <= jamWindowMs) {
      if (moving) {
        recentMovingSamples++;
        recentMovingSum += v;
        recentMovingSum2 += v * v;

        if (v < 20.0f) recentMovingBelow20++;
        if (v < STOP_REARM_KMH) recentCreepSamples++;
      }

      if (v >= STOP_REARM_KMH) {
        recentStopArmed = true;
      }

      if (recentStopArmed && stationary) {
        recentStops++;
        lastRecentStopMs = ts;
        recentStopArmed = false;
      }
    }
  }

  // UI stop count now reflects the same 90 s evidence used by JAM.
  algo.nStop = recentStops;

  if (movingSamples > 0) {
    const float nm = (float)movingSamples;

    algo.vMoving180 =
        movingSum / nm;

    algo.p20 =
        movingBelow20 / nm;

    algo.p3 =
        creepSamples / nm;

    const float mean =
        movingSum / nm;

    const float variance =
        max(
            0.0f,
            movingSum2 / nm - mean * mean);

    algo.varV =
        sqrtf(variance);

  } else {
    algo.vMoving180 = 0.0f;
    algo.p20 = 0.0f;
    algo.p3 = 0.0f;
    algo.varV = 0.0f;
  }

  // Door-to-door average remains display-only.
  if (haveOldest &&
      newestMs > oldestMs &&
      !isnan(odoOld) &&
      !isnan(odoNew)) {

    float hours =
        (newestMs - oldestMs) / 3600000.0f;

    algo.vAvg180 =
        hours > 0
          ? max(0.0f, (odoNew - odoOld) / hours)
          : 0.0f;

  } else {
    algo.vAvg180 = 0.0f;
  }

  // Awake long stop: real elapsed time, independent of diagnostic sample rate.
  if (stationarySinceMs != 0) {
    currentStationarySec =
        (uint32_t)((now - stationarySinceMs) / 1000UL);
  } else {
    currentStationarySec = 0;
  }

  if (currentStationarySec >= LONG_STOP_SEC) {
    algo.trafficState = TRAFFIC_LONG_STOP;
    longStopActive = true;

    algo.jamScore = 0.0f;
    algo.cTraffic = 0.0f;
    return;
  }

  longStopActive = false;

  // With very little data, do not infer congestion.
  if (activeSamples < 10) {
    algo.trafficState = TRAFFIC_FLUID;
    algo.jamScore = 0.0f;
    algo.cTraffic = 0.0f;
    return;
  }

  // ---------------- Recent JAM evidence ----------------
  float recentP20 = 0.0f;
  float recentP3 = 0.0f;
  float recentVarV = 0.0f;

  if (recentMovingSamples > 0) {
    const float nr = (float)recentMovingSamples;

    recentP20 =
        recentMovingBelow20 / nr;

    recentP3 =
        recentCreepSamples / nr;

    const float recentMean =
        recentMovingSum / nr;

    const float recentVariance =
        max(
            0.0f,
            recentMovingSum2 / nr -
            recentMean * recentMean);

    recentVarV =
        sqrtf(recentVariance);
  }

  const float stopNorm =
      recentStops >= JAM_MIN_RECENT_STOPS
        ? clampVal(
              (recentStops - JAM_MIN_RECENT_STOPS + 1) / 3.0f,
              0.0f,
              1.0f)
        : 0.0f;

  const float varNorm =
      clampVal(
          recentVarV / 20.0f,
          0.0f,
          1.0f);

  // JamScore is now based on recent evidence only.
  algo.jamScore =
      0.40f * recentP20 +
      0.35f * stopNorm +
      0.15f * recentP3 +
      0.10f * varNorm;

  algo.jamScore =
      clampVal(
          algo.jamScore,
          0.0f,
          1.0f);

  const uint32_t historyAgeSec =
      trafficHistoryStartMs != 0
        ? (uint32_t)((now - trafficHistoryStartMs) / 1000UL)
        : 0;

  const bool warmupFinished =
      historyAgeSec >= JAM_WARMUP_AFTER_RESET_SEC;

  const bool enoughJamMovingEvidence =
      recentMovingSamples >= JAM_MIN_RECENT_MOVING_SAMPLES;

  const bool repeatedStopGo =
      recentStops >= JAM_MIN_RECENT_STOPS;

  const bool recentStopFresh =
      lastRecentStopMs != 0 &&
      (uint32_t)(now - lastRecentStopMs) <=
          JAM_LAST_STOP_MAX_AGE_SEC * 1000UL;

  // All four conditions are required. This intentionally prevents:
  // - parking-lot manoeuvres after a long stop;
  // - two ordinary traffic lights;
  // - 100% P20 calculated from only a few seconds of movement;
  // - JAM lingering for minutes after the road becomes free.
  const bool jamStructureValid =
      warmupFinished &&
      enoughJamMovingEvidence &&
      repeatedStopGo &&
      recentStopFresh;

  // SLOW remains based on the longer 180 s movement picture.
  const bool enoughMovingEvidence =
      movingSamples >= 5;

  const bool slowMoving =
      enoughMovingEvidence &&
      (algo.vMoving180 < 20.0f ||
       algo.p20 > 0.60f);

  if (algo.trafficState == TRAFFIC_JAM) {
    if (!jamStructureValid ||
        algo.jamScore < JAM_EXIT_SCORE) {

      algo.trafficState =
          slowMoving
            ? TRAFFIC_SLOW
            : TRAFFIC_FLUID;
    }
  } else {
    if (jamStructureValid &&
        algo.jamScore >= JAM_ENTER_SCORE) {

      algo.trafficState =
          TRAFFIC_JAM;

    } else if (slowMoving) {

      algo.trafficState =
          TRAFFIC_SLOW;

    } else {

      algo.trafficState =
          TRAFFIC_FLUID;
    }
  }

  // State-coherent traffic correction.
  if (algo.trafficState == TRAFFIC_FLUID) {
    float f =
        clampVal(
            algo.jamScore / JAM_ENTER_SCORE,
            0.0f,
            1.0f);

    algo.cTraffic =
        -5.0f + 5.0f * f;

  } else if (algo.trafficState == TRAFFIC_SLOW) {
    float f =
        clampVal(
            algo.jamScore / JAM_ENTER_SCORE,
            0.0f,
            1.0f);

    algo.cTraffic =
        10.0f * f;

  } else if (algo.trafficState == TRAFFIC_JAM) {
    float f =
        clampVal(
            (algo.jamScore - JAM_ENTER_SCORE) /
            (1.0f - JAM_ENTER_SCORE),
            0.0f,
            1.0f);

    algo.cTraffic =
        10.0f + 10.0f * f;

  } else {
    algo.cTraffic = 0.0f;
  }
}

// This is a QUALITY gate for traffic data, not a new delay on the drive mode.
// One second stopped contributes ZERO to the 15 MOVING seconds required.
void restoreTrafficContextAfterLongStop() {
  if (!stopTrafficRecovery.recovering || longStopActive) return;

  uint16_t movingSamples = 0;
  for (uint16_t i = 0; i < histCount; ++i) {
    if (histValid[i] && speedHist[i] > STOP_ENTER_KMH) ++movingSamples;
  }
  if (stopTrafficRecovery.shouldKeepPrevious(movingSamples)) {
    algo.trafficState = (TrafficState)stopTrafficRecovery.state;
    algo.cTraffic = stopTrafficRecovery.cTraffic;
    algo.jamScore = stopTrafficRecovery.jamScore;
  }
}

void updateTraffic() {
  if (vehicleSession != SESSION_AWAKE) return;

  uint32_t now = millis();
  if (now - lastTrafficSampleMs >= 1000UL) {
    lastTrafficSampleMs = now;
    addTrafficSample();
    calculateTraffic();
    restoreTrafficContextAfterLongStop();
  }
}

// -------------------------- Thermal manager -----------------
void updateThermalState() {
  // ICE detection is based on the raw 0x0A5 signal, because the exact RPM
  // scaling is still provisional but raw>100 has behaved reliably as ON/OFF.
  algo.iceOn =
      car.rpmValid &&
      car.rpmRaw > 100;

  algo.thermalKnown = false;

  if (car.oilValid &&
      isValidTemp(car.oilTemp)) {

    algo.thermalKnown = true;

    if (!algo.iceWarm &&
        car.oilTemp >= OIL_WARM_C) {
      algo.iceWarm = true;
    }

    if (algo.iceWarm &&
        car.oilTemp <= OIL_COLD_HYST_C) {
      algo.iceWarm = false;
    }

  } else if (car.coolantValid &&
             isValidTemp(car.coolantTemp)) {

    algo.thermalKnown = true;

    if (!algo.iceWarm &&
        car.coolantTemp >= COOLANT_WARM_C) {
      algo.iceWarm = true;
    }

    if (algo.iceWarm &&
        car.coolantTemp <= COOLANT_COLD_HYST_C) {
      algo.iceWarm = false;
    }

  } else {
    // Unknown is NOT cold. Thermal-protection branches are disabled until a
    // real K-CAN4 temperature decoder exists.
    algo.iceWarm = false;
  }
}

// -------------------------- HV power statistics -----------------------------

bool averageHvPowerWindow(uint32_t windowMs,
                          bool dischargeOnly,
                          float &avgOut,
                          uint32_t &spanOutMs,
                          uint16_t &sampleCountOut) {
  avgOut = NAN;
  spanOutMs = 0;
  sampleCountOut = 0;

  if (hvPowerHistCount == 0) return false;

  const uint32_t now = millis();

  float sum = 0.0f;
  uint32_t oldestTs = 0;
  uint32_t newestTs = 0;

  uint16_t oldest =
      (hvPowerHistHead +
       HV_POWER_HISTORY_SAMPLES -
       hvPowerHistCount) %
      HV_POWER_HISTORY_SAMPLES;

  for (uint16_t i = 0;
       i < hvPowerHistCount;
       i++) {

    uint16_t idx =
        (oldest + i) %
        HV_POWER_HISTORY_SAMPLES;

    uint32_t ts =
        hvPowerHistMs[idx];

    if ((uint32_t)(now - ts) >
        windowMs) {
      continue;
    }

    float p =
        hvPowerHistKw[idx];

    if (dischargeOnly) {
      p = max(0.0f, p);
    }

    if (sampleCountOut == 0) {
      oldestTs = ts;
    }

    newestTs = ts;
    sum += p;
    sampleCountOut++;
  }

  if (sampleCountOut < 2) return false;

  spanOutMs =
      newestTs - oldestTs;

  avgOut =
      sum / (float)sampleCountOut;

  // Require most of the intended time window, so startup samples cannot
  // immediately masquerade as a trustworthy 10-second average.
  return spanOutMs >=
         (windowMs * 7UL / 10UL);
}

bool averageHvDischargeSince(uint32_t startMs,
                             float &avgOut,
                             uint32_t &spanOutMs,
                             uint16_t &sampleCountOut) {
  avgOut = NAN;
  spanOutMs = 0;
  sampleCountOut = 0;

  if (hvPowerHistCount == 0) return false;

  float sum = 0.0f;
  uint32_t oldestTs = 0;
  uint32_t newestTs = 0;

  uint16_t oldest =
      (hvPowerHistHead +
       HV_POWER_HISTORY_SAMPLES -
       hvPowerHistCount) %
      HV_POWER_HISTORY_SAMPLES;

  for (uint16_t i = 0;
       i < hvPowerHistCount;
       i++) {

    uint16_t idx =
        (oldest + i) %
        HV_POWER_HISTORY_SAMPLES;

    uint32_t ts =
        hvPowerHistMs[idx];

    if ((int32_t)(ts - startMs) < 0) {
      continue;
    }

    float p =
        max(0.0f, hvPowerHistKw[idx]);

    if (sampleCountOut == 0) {
      oldestTs = ts;
    }

    newestTs = ts;
    sum += p;
    sampleCountOut++;
  }

  if (sampleCountOut < 2) return false;

  spanOutMs =
      newestTs - oldestTs;

  avgOut =
      sum / (float)sampleCountOut;

  return true;
}

void updateHvPowerStats() {
  if (!car.hvValid) {
    algo.hvDischargeAvg10 = NAN;
    algo.hvNetAvg5 = NAN;
    algo.hvHighDrawSec10 = NAN;
    algo.hvDischargeAvg10Valid = false;
    algo.hvNetAvg5Valid = false;
    algo.hvHighDrawSec10Valid = false;
    return;
  }

  float avg = NAN;
  uint32_t span = 0;
  uint16_t n = 0;

  algo.hvDischargeAvg10Valid =
      averageHvPowerWindow(
          10000UL,
          true,
          avg,
          span,
          n);

  algo.hvDischargeAvg10 =
      algo.hvDischargeAvg10Valid
        ? avg
        : NAN;

  avg = NAN;
  span = 0;
  n = 0;

  algo.hvNetAvg5Valid =
      averageHvPowerWindow(
          5000UL,
          false,
          avg,
          span,
          n);

  algo.hvNetAvg5 =
      algo.hvNetAvg5Valid
        ? avg
        : NAN;

  float highSec = NAN;
  span = 0;
  n = 0;

  algo.hvHighDrawSec10Valid =
      highDrawSecondsWindow(
          10000UL,
          HV_FREE_DISCHARGE_KW,
          highSec,
          span,
          n);

  algo.hvHighDrawSec10 =
      algo.hvHighDrawSec10Valid
        ? highSec
        : NAN;
}

// -------------------------- Fuel + speed + HV glide analyzer -----------------
// One observation per ~second, reusing only passive K-CAN4 readings. The
// validated fuel counter 0x2C4 is cumulative; small fuel deltas / distance
// over 15 s are more reliable than instantaneous l/100 km at low speeds.
void updateGlideObservations() {
  const uint32_t now = millis();
  if (vehicleSession != SESSION_AWAKE || !car.speedValid || !car.rpmValid ||
      !car.hvValid || !bmwObs.fuelFresh(now) ||
      !isfinite(car.speed) || !isfinite(car.hvPowerKw)) {
    glideHistory.reset();
    evEconomyLatch = false;
    evEconomyNetEligible = false;
    evEconomyExitSinceMs = 0;
    return;
  }
  const uint8_t observedMode=bmwModeConfirmedForGlide();
  glideHistory.push(now, car.speed, car.hvPowerKw,
                    bmwObs.fuelTotalUl, bmwObs.fuelGaps, algo.iceOn,
                    algo.request == REQUEST_SPORT && observedMode==0x23,
                    algo.request == REQUEST_EV && observedMode==0x43);
}

void updateEvEconomyLatch() {
  const uint32_t now = millis();
  // Only an already verified valley may bridge a short bend at 15..20 km/h.
  // Never grant the exception to ordinary EV, a stop, JAM, manual priority,
  // or unknown actual COMFORT/ICE. push() observes continuity each loop.
  const bool valleyContinuation=evEconomyLatch && evEconomyNetEligible &&
      glideHistory.valleyComfortContinuous && algo.trafficState!=TRAFFIC_JAM &&
      car.speed>=BMW_GLIDE_CONTINUE_MIN_KMH &&
      (car.speed>=BMW_GLIDE_MIN_MOVING_KMH || glideHistory.slowComfortAllowed(now));
  // Original hard gates remain; ordinary EV always requires >=20 km/h.
  if (algo.request != REQUEST_EV || algo.iceOn || !car.speedValid ||
      (car.speed < BMW_GLIDE_MIN_MOVING_KMH && !valleyContinuation) ||
      glideTrialState == GLIDE_EV_TRIAL) {
    evEconomyLatch = false;
    evEconomyNetEligible = false;
    evEconomyExitSinceMs = 0;
    return;
  }
  BmwGlideWindow w;
  // After a successful 7 s EV-only valley trial, continue using a 7 s window
  // until a full 10 s EV sample exists; do not instantly undo trial success.
  const uint32_t windowMs=evEconomyLatch?7000UL:10000UL;
  // Same real energy integration and 7 s window; no borrowed credit, no
  // skipping a missing sample or treating a tight corner as zero demand.
  bool windowValid=valleyContinuation &&
      glideHistory.window(now,windowMs,w,BMW_GLIDE_CONTINUE_MIN_KMH) && w.allComfortEv;
  if(!windowValid && car.speed>=BMW_GLIDE_MIN_MOVING_KMH)
    windowValid=glideHistory.window(now,windowMs,w);
  if (!windowValid || !w.allIceOff) {
    evEconomyLatch = false;
    evEconomyNetEligible = false;
    evEconomyExitSinceMs = 0;
    return;
  }
  if (evEconomyLatch) {
    if (!BmwGlideHistory::evEconomical(w,EV_ECONOMY_EXIT_KWH100,evEconomyNetEligible)) {
      if (!evEconomyExitSinceMs) evEconomyExitSinceMs = now;
      if ((uint32_t)(now-evEconomyExitSinceMs) >= EV_ECONOMY_EXIT_CONFIRM_MS) {
        evEconomyLatch = false;
        evEconomyNetEligible = false;
        evEconomyExitSinceMs = 0;
      }
    } else {
      evEconomyExitSinceMs = 0;
    }
  } else if (BmwGlideHistory::evEconomical(w,EV_ECONOMY_ENTER_KWH100,false)) {
    evEconomyLatch = true;
    evEconomyNetEligible = false; // ordinary EV: unchanged gross-only entry
  }
}

// -------------------------- Propulsion-demand adapter -----------------------
// 10 s HV smoothing is measured exclusively while the car is MOVING. In
// particular, a long wait at a red light cannot pretend that acceleration
// after 25 km/h costs <3 kW. Insufficient moving data means normal SOC and
// traffic thresholds (demand=1), NOT a new delay on the LIN command.
float getPropulsionDemand() {
  if (!car.hvValid || algo.request == REQUEST_SPORT ||
      (car.rpmValid && car.rpm > 300 && car.speedValid && car.speed >= 15.0f)) {
    return 1.0f;
  }

  BmwMovingHvResult w;
  const uint32_t now = millis();
  if (!bmwMovingHvWindow(now, hvPowerHistKw, hvPowerHistMs,
                         hvPowerHistMoving, HV_POWER_HISTORY_SAMPLES,
                         hvPowerHistHead, hvPowerHistCount,
                         lastHvStandstillSampleMs,
                         HV_POWER_HISTORY_MS, HV_FREE_DISCHARGE_KW, w)) {
    return 1.0f;
  }
  const float kw = max(0.0f, w.averageDischargeKw);
  // The brief-pulse allowance requires a sufficiently long MOVING window.
  // Otherwise 3-5 seconds of hard acceleration would appear "brief" and
  // undeservedly grant +60 km/h immediately after a traffic light.
  if (kw <= HV_FREE_DISCHARGE_KW ||
      (w.movingSpanMs >= 7000UL &&
       w.highDrawSeconds <= HV_BRIEF_DRAW_ALLOW_SEC)) return 0.0f;
  if (kw >= HV_FULL_DEMAND_KW) return 1.0f;
  const float ratio=(kw-HV_FREE_DISCHARGE_KW)/
                    (HV_FULL_DEMAND_KW-HV_FREE_DISCHARGE_KW);
  return DEMAND_FREE_MAX + ratio*(DEMAND_EXTENSION_END-DEMAND_FREE_MAX);
}

String glideStateName() {
  switch (glideTrialState) {
    case GLIDE_EV_TRIAL: return "EV TRIAL";
    case GLIDE_COOLDOWN: return "COOLDOWN";
    default: return evEconomyLatch ? "EV ECO" : "IDLE";
  }
}

// -------------------------- SPORT -> EV downhill probe ----------------------
void updateGlideTrialState() {
  const uint32_t now = millis();
  if (vehicleSession != SESSION_AWAKE || !car.speedValid ||
      !car.hvValid || !car.rpmValid) return;

  if (glideTrialState == GLIDE_COOLDOWN) {
    if ((int32_t)(now-glideCooldownUntilMs) >= 0) {
      glideTrialState = GLIDE_IDLE;
      glideStatus = "IDLE dupa cooldown";
    } else return; // Block ONLY a new valley probe, not normal mode decisions.
  }

  if (glideTrialState == GLIDE_EV_TRIAL) {
    const uint32_t elapsed = now-glideTrialStartedMs;
    BmwGlideWindow w;
    // After LIN + engine transition, verify an uninterrupted EV-only portion:
    // never count electrical charging while ICE still provides propulsion.
    const bool economical =
        elapsed >= GLIDE_TRIAL_EVAL_MS &&
        glideHistory.window(now, 7000UL, w) && w.allIceOff &&
        BmwGlideHistory::evEconomical(w,EV_ECONOMY_ENTER_KWH100,true) &&
        glideHistory.window(now, GLIDE_SPORT_OBSERVE_MS, w) &&
        BmwGlideHistory::speedCompatibleWithDescent(w);

    if (economical) {
      glideTrialState = GLIDE_IDLE;
      evEconomyLatch = true;
      evEconomyNetEligible = true;
      evEconomyExitSinceMs = 0;
      glideStatus = "TEST VALE OK: EV real, economie bruta/neta verificata";
      setRequest(REQUEST_EV, glideStatus,false,false,BmwModeIntent::GLIDE_EV);
      bmwSportEntry.reset(); bmwEvPrep.reset();
      return;
    }
    if (elapsed >= GLIDE_TRIAL_MAX_MS) {
      glideTrialState = GLIDE_COOLDOWN;
      glideCooldownUntilMs = now + GLIDE_RETRY_COOLDOWN_MS;
      evEconomyLatch = false;
      evEconomyNetEligible = false;
      evEconomyExitSinceMs = 0;
      glideStatus = "TEST VALE esuat/nedovedit; algoritmul normal decide; fara retest 60 s";
      // Do NOT force SPORT after the trial: a red light may now be ahead.
      // Keep the last EV request; normal traffic/SOC/speed logic resumes
      // on the next cycle with its existing 5 s confirmation.
      algo.reason = glideStatus;
      bmwSportEntry.reset(); bmwEvPrep.reset();
      return;
    }
    const uint32_t remain=(GLIDE_TRIAL_EVAL_MS > elapsed)
       ? (GLIDE_TRIAL_EVAL_MS-elapsed+999UL)/1000UL : 0;
    setRequest(REQUEST_EV, "TEST VALE: astept EV real/economie; " +
                  String(remain) + " s evaluare initiala",false,false,BmwModeIntent::GLIDE_EV);
    bmwSportEntry.reset(); bmwEvPrep.reset();
    return;
  }

  // 15 s prior observation of fresh, stable actual SPORT PID49, with
  // the ICE physically running in EVERY sample. EV-era zero fuel is invalid.
  // 0x2C4 fuel delta / travelled distance must be <2 l/100 km; decreasing
  // toward a stop is rejected, but a speed rebound (serpentine) is permitted.
  BmwGlideWindow w;
  if (algo.request != REQUEST_SPORT || !algo.iceOn ||
      !glideHistory.sportIceObservedFor(now, GLIDE_SPORT_OBSERVE_MS) ||
      !glideHistory.window(now, GLIDE_SPORT_OBSERVE_MS, w) ||
      !w.allSportIce ||
      w.fuelL100 >= GLIDE_FUEL_MAX_L100 ||
      !BmwGlideHistory::speedCompatibleWithDescent(w)) return;

  glideTrialState = GLIDE_EV_TRIAL;
  glideTrialStartedMs = now;
  glideStatus = "TEST VALE: consum ICE sub 2 l/100 km timp de 15 s, viteza stabila/revenita";
  setRequest(REQUEST_EV, glideStatus,false,false,BmwModeIntent::GLIDE_EV);
  bmwSportEntry.reset(); bmwEvPrep.reset();
}

// -------------------------- Energy manager ------------------
void updateCycleDistance() {
  // 0x330 is an absolute integer odometer validated on this car. It serves
  // as a lower bound after missing or rejected 0x2BB increments. Never
  // add the whole odometer jump to fine distance (that would double count).
  if (car.odoValid && isfinite(algo.odoCycleStart)) {
    const float measured=car.odo-algo.odoCycleStart;
    if (measured>=0.0f && measured<TARGET_SANITY_MAX_KM &&
        measured>algo.dCycle) algo.dCycle=measured;
  }
  // v2.6: algo.dCycle is incremented directly by each validated 0x2BB delta.
  // This function remains as the stable call site used by loop().
  if (!isfinite(algo.dCycle) || algo.dCycle < 0.0f) {
    algo.dCycle = 0.0f; algo.urbanBudget.reset();
  }
}

float propulsionDemandBonusKmh(float demand) {
  demand = clampVal(demand, 0.0f, 1.0f);

  if (demand <= DEMAND_FREE_MAX) {
    // No automatic 255 km/h just because the battery shows <3 kW.
    return DEMAND_MAX_BONUS_KMH;
  }

  if (demand >= DEMAND_EXTENSION_END) {
    return 0.0f;
  }

  // Smoothly reduce +60 km/h at 2% demand to +0 km/h at 10% demand.
  const float span =
      DEMAND_EXTENSION_END - DEMAND_FREE_MAX;

  const float ratio =
      (DEMAND_EXTENSION_END - demand) / span;

  return DEMAND_MAX_BONUS_KMH *
         clampVal(ratio, 0.0f, 1.0f);
}

void updateEnergyRolling() {
  if (!car.socValid) return;

  // Continuous service-day reference, WITHOUT 100 -> 200 km resets.
  // A confirmed net CAN-return gain extends the adaptive budget, never dCycle.
  algo.phase = PHASE_NORMAL;
  algo.dTarget = TARGET_BLOCK_KM; // immutable NVS/OTA checkpoint: real 100 km
  // Only the SOC reference is scheduled. A missing trusted local clock
  // always falls back to the original 100 km rule (no guessed weekday).
  static uint32_t lastTargetClockSampleMs = 0;
  static float cachedReferenceKm = TARGET_BLOCK_KM;
  static float cachedAdaptiveFactor=1.0f;
  static int32_t cachedPlanKey=INT32_MIN;
  static bool targetClockSampled = false;
  const uint32_t targetNow = millis();
  if (!targetClockSampled || cachedPlanKey!=lastCycleServiceDay ||
      (uint32_t)(targetNow-lastTargetClockSampleMs) >= 1000UL) {
    lastTargetClockSampleMs = targetNow;
    targetClockSampled = true;
    DateTimeValue local;
    const bool valid = getDateTime(local) && local.valid;
    const uint8_t weekday = valid
        ? BmwWeekdaySocTarget::isoWeekday(local.epochLocal) : 0U;
    cachedReferenceKm = BmwWeekdaySocTarget::referenceKm(
        valid, weekday, local.hour, local.minute);
    cachedPlanKey=lastCycleServiceDay;
    const auto ctx=bmwContextForDayKey(cachedPlanKey);
    cachedAdaptiveFactor=(ctx.holiday||ctx.weekend)?1.0f:cachedReferenceKm/TARGET_BLOCK_KM;
  }
  const bool useAdaptiveDay=!wakeProcessingPending && bmwAdaptiveDay.active(lastCycleServiceDay);
  // Preserve 16..18 schedule as a relative allocation, not an absolute 112 km
  // for every day. Legal holidays are non-working days for adaptive plans.
  const float factor=cachedAdaptiveFactor;
  algo.effectiveSocReferenceKm=useAdaptiveDay?bmwAdaptiveDay.reference(factor):cachedReferenceKm;
  const float planningUrbanKm=BmwEnergyPlan::planningUrbanKm(wakeProcessingPending,
      algo.dCycle,algo.urbanBudget.excludedKm,wakeBase.stats.distanceKm,wakeBase.excluded);
  algo.socTarget = useAdaptiveDay ? bmwAdaptiveDay.targetSoc(planningUrbanKm,factor)
      : BmwEnergyPlan::socTarget(planningUrbanKm,algo.effectiveSocReferenceKm);

  algo.eSoc = car.soc - algo.socTarget;
  algo.cSoc =
      clampVal(SOC_GAIN * algo.eSoc, SOC_CORR_MIN, SOC_CORR_MAX);

  // Normal speed threshold before the propulsion-demand correction.
  algo.vSportBase =
      BASE_SPEED + algo.cTraffic + algo.cSoc;

  algo.vSportBase =
      clampVal(algo.vSportBase, SPORT_MIN,
               BmwSocReserve::maxSportKmh(algo.eSoc));

  // EV-only economy exception: <=3 kWh/100 km with ICE actually OFF;
  // exit after >5 kWh/100 km continuously confirmed. This verified economy
  // latch alone can temporarily allow 255 km/h. The ordinary HV-demand
  // bonus of 0..60 km/h is prohibited whenever SOC is below its target.
  updateEvEconomyLatch();
  algo.propulsionDemand = clampVal(getPropulsionDemand(), 0.0f, 1.0f);
  // Calculate the ORDINARY candidate even during EV economy exemption.
  // The special 255 km/h economy mode is applied later, only while its
  // original validated latch is active. It must not be stored for an entire
  // subsequent driving segment when that special exception ends.
  algo.cDemand = BmwSocReserve::allowDemandBonus(algo.eSoc)
      ? propulsionDemandBonusKmh(algo.propulsionDemand) : 0.0f;
  algo.vSport = algo.vSportBase + algo.cDemand;

  // Normal planned cap is independent of the distance-only SOC target.
  // EV economy may override it ONLY at the final decision threshold.
  // A 13% battery at +3.5 C cannot get a 45 km/h SPORT threshold merely
  // because 94 km have been driven. The verified EV-downhill economy latch
  // remains an explicit exception; JAM and EV START are handled downstream.
  float adaptiveSportCap=0.0f;
  {
    const bool ambientFresh = bmwObs.ambient.fresh(millis()) &&
                              isfinite(bmwObs.ambient.c);
    const float absoluteCap = BmwSocReserve::absoluteSportCapKmh(
        car.soc, ambientFresh, bmwObs.ambient.c);
    // 35 km/h only above +10 C; 32 km/h otherwise, including unknown
    // ambient. Under/near the daily SOC trajectory the normal threshold
    // smoothly approaches the adaptive 15..30 km/h EV START threshold.
    // An explicitly verified EV downhill latch remains exempt.
    const float strategyCap = BmwSportThreshold::normalCapKmh(
        algo.eSoc, ambientFresh, bmwObs.ambient.c);
    const float cap = min(absoluteCap, strategyCap);
    adaptiveSportCap=cap;
    // Keep the absolute SOC/temperature and reserve ceilings. Permit a
    // small adaptive margin over the ordinary strategy cap only with surplus.
    if(algo.eSoc>0.0f) adaptiveSportCap=min(absoluteCap, min(BmwSocReserve::maxSportKmh(algo.eSoc), strategyCap+3.0f));
    if (algo.vSport > cap) {
      algo.vSport = cap;
      algo.cDemand = 0.0f; // Restrictive cap is not an HV-demand bonus.
    }
  }
  // 2.7.26: energy budget can ONLY make the ordinary SPORT entry more
  // conservative. No future regeneration or ICE-made charge is credited.
  // EV START, JAM, cold ICE, VALE and driver intent are deliberately intact.
  // If there is insufficient EV moving evidence / traffic data, the original
  // 2.7.26 threshold wins. The adaptive ICE->EV time rule is unchanged.
  if (lastTrafficSampleMs != bmwWalletLastTrafficSampleMs) {
    bmwWalletLastTrafficSampleMs = lastTrafficSampleMs;
    bmwWalletPlan=bmwEnergyWallet.estimate(millis(),car.soc,planningUrbanKm,
        speedHist,timeHistMs,histValid,histHead,histCount,
        useAdaptiveDay?algo.effectiveSocReferenceKm:TARGET_BLOCK_KM);
  }
  if(bmwWalletPlan.valid &&
     bmwWalletPlan.ordinarySportCapKmh < algo.vSport){
    algo.vSport = bmwWalletPlan.ordinarySportCapKmh;
    algo.cDemand = 0.0f;
  }
  // 2.7.33: planned threshold is advisory while the car is moving.
  // The ordinary decision must retain the pair from the most recent
  // confirmed STOP or observed real ICE ON/OFF edge. A fresh calculation
  // alone (e.g. the wallet going 30 -> 15 at 22:18) cannot start the timer.
  if(bmwWalletPlan.valid) adaptiveSportCap=min(adaptiveSportCap,bmwWalletPlan.ordinarySportCapKmh);
  const float baseSport=algo.vSport;
  const float plannedSport=bmwAdaptiveEv.adjustedSport(baseSport,adaptiveSportCap,algo.eSoc>0.0f);
  // Raise SPORT independently: never raise the EV-return speed as a side effect.
  const float plannedEv=bmwAdaptiveEv.adjustedEv(BmwLaunchStrategy::returnEvKmh(baseSport));
  algo.vSportNormal=plannedSport; // computed value, informational as before
  const uint32_t latchNow=millis();
  const bool rpmFresh=car.rpmValid && lastRpmOk &&
      (uint32_t)(latchNow-lastRpmOk)<=FRESH_RPM_MS;
  const bool stopped=car.speedValid && car.speed<=STOP_ENTER_KMH &&
      currentStationarySec>=LAUNCH_STOP_CONFIRM_SEC;
  if(bmwThresholdLatch.observe(plannedSport,plannedEv,
      car.speedValid,car.speed,stopped,rpmFresh,car.rpmRaw>100U)){
    // The old 5-second confirmation is not transferable to a NEW pair.
    bmwSportEntry.reset(); bmwEvPrep.reset();
    if(bmwModeIntent.normal() && bmwModeIntent.kind!=BmwModeIntent::LAUNCH_SPORT)bmwModeIntent.clear();
  }
  algo.vSport=bmwThresholdLatch.valid?bmwThresholdLatch.sportKmh:plannedSport;
  algo.vEv=bmwThresholdLatch.valid?bmwThresholdLatch.evKmh:plannedEv;

  // Preserve the verified high-speed EV economy exception unchanged: while
  // that verified latch is active, only its existing 255 km/h rule applies;
  // after it exits, restore the frozen ordinary pair (never latch 255).
  if(evEconomyLatch){
    algo.cDemand=max(0.0f,DEMAND_FREE_VSPORT_KMH-algo.vSportBase);
    algo.vSport=DEMAND_FREE_VSPORT_KMH;
    algo.vEv=BmwLaunchStrategy::returnEvKmh(algo.vSport);
  }
  // The post-EV-START SPORT/EV pair remains an independent higher-priority
  // frozen pair until the same existing release/reset points as 2.7.32.
  if(launchThresholdPairActive){
    algo.vSport=launchThresholdPairSportKmh;
    algo.vEv=launchThresholdPairEvKmh;
    algo.cDemand=0.0f;
  }
}

// -------------------------- Decision engine -----------------
// Use the pre-stop context while the car is stopped / launching. Waiting at
// one red light must not by itself be mistaken for JAM or SLOW traffic.
// Use a built-in return type: Arduino generates .ino prototypes before
// recognizing sketch-local enum types on some ESP32 core versions.
// The numeric traffic values are unchanged (FLUID=0, SLOW=1, JAM=2, STOP=3).
int launchTrafficContext() {
  if (stopTrafficRecovery.captured)
    return (int)stopTrafficRecovery.state;
  return (int)algo.trafficState;
}

// Same calculated EV START threshold for ordinary launches and WARMUP
// in FLUID. Preserve the existing SOC/ambient/adaptation limits exactly.
static float bmwLaunchSportKmh(float &baseKmh) {
  const bool ambientFresh=bmwObs.ambient.fresh(millis()) &&
                          isfinite(bmwObs.ambient.c);
  baseKmh=BmwLaunchStrategy::speedKmh(algo.eSoc,ambientFresh,bmwObs.ambient.c);
  const float launchCap=min(BmwLaunchStrategy::MAX_KMH,
      BmwSocReserve::absoluteSportCapKmh(car.soc,ambientFresh,bmwObs.ambient.c));
  return bmwAdaptiveEv.adjustedSport(baseKmh,launchCap,algo.eSoc>0.0f);
}

void updateLaunchOverrideState() {
  const uint32_t now = millis();

  // A genuine stop arms EV START. At the START of each launch we fix the
  // speed threshold from current SOC versus continuous daily target, plus ambient
  // observation. Repeated partial charging naturally improves the next launch
  // through SOC_real; no restart of D_cycle or the SOC curve is necessary.
  if (!launchEvActive && car.speed <= STOP_ENTER_KMH &&
      currentStationarySec >= LAUNCH_STOP_CONFIRM_SEC) {
    requestBeforeLaunch = algo.request; // diagnostics only, never restored
    launchReleaseKmh = bmwLaunchSportKmh(launchBaseKmh);
    launchIceIntent.reset();
    launchManeuver.beginLaunch();
    driverAcceleration.reset(); // a new stop/launch cannot reuse previous driver intent
    launchThresholdPairActive = false; // a new stop starts a new pair
    launchEvActive = true;
    if (glideTrialState == GLIDE_EV_TRIAL) {
      glideTrialState = GLIDE_IDLE;
      glideStatus = "TEST VALE anulat: oprire / EV START";
    }
    evEconomyLatch = false;
    evEconomyNetEligible = false;
    evEconomyExitSinceMs = 0;
  }

  if (!launchEvActive) return;

  // 0x199 and 0x0D9 are PASSIVE and optional. They inhibit a SPORT
  // decision when the driver eases off, across launch and normal confirmation.
  const bool maneuverFresh =
      lastPedalOk && (uint32_t)(now-lastPedalOk)<=FRESH_PEDAL_MS &&
      lastLongAccelOk && (uint32_t)(now-lastLongAccelOk)<=FRESH_LONG_ACCEL_MS;
  const float pedalPct = maneuverFresh ? car.acceleratorPedalCandidatePct : NAN;
  launchManeuver.observe(now,car.speed,launchReleaseKmh,
                         pedalPct,longAccelRaw,maneuverFresh);

  // Pre-confirm ICE preference DURING the stop/EV launch, not only after
  // 20 km/h. This timer verifies SOC deficit and genuine pre-stop traffic;
  // it never includes stationary time as traffic-speed evidence.
  const int context = launchTrafficContext();
  const bool icePreferred = BmwLaunchStrategy::preconfirmIce(
      algo.eSoc, context);
  launchIceIntent.observe(icePreferred, now);

  if (car.speed < launchReleaseKmh) {
    // The prospective ICE manoeuvre did not materialize. Do not retain
    // a pending HOLD across a new threshold crossing.
    launchManeuver.lostThreshold();
    return;
  }

  // No 1.5 + 5-second stack AFTER reaching the threshold. A validated ICE
  // intention is released directly at this speed (>=15 km/h by construction).
  const bool socIceValidated = launchIceIntent.confirmed(
      now, LAUNCH_ICE_INTENT_CONFIRM_MS);
  const bool driverIceValidated = driverAcceleration.confirmed(
      now, LAUNCH_ICE_INTENT_CONFIRM_MS);
  const bool iceValidated = socIceValidated || driverIceValidated;
  // The existing confirmed-JAM and cold-ICE stop/go protections still have
  // priority over a driver's early acceleration evidence.
  const bool coldStopGoBlocks = algo.thermalKnown && !algo.iceWarm &&
      algo.trafficState==TRAFFIC_JAM && car.speed<30.0f;
  const bool jamBlocks = algo.trafficState==TRAFFIC_JAM &&
      car.speed<20.0f;
  if (coldStopGoBlocks || jamBlocks) return;
  // The driver can ease off BEFORE the 5 s SOC preconfirmation completes.
  // Start the clarification window at the threshold, in parallel with that
  // preconfirmation. Otherwise a quick 0->20 km/h launch could lose the
  // damping evidence while waiting for the SOC-intent timer.
  if (launchManeuver.gate==BmwLaunchManeuver::CLEAR &&
      maneuverFresh && launchManeuver.readyToHold(now,pedalPct)) {
    launchManeuver.beginHold(now,pedalPct);
  }
  if (icePreferred && !iceValidated) {
    // The existing SOC-deficit timer is still in progress. Do not fall through
    // to another 5 s delay, and keep observing both driver signals.
    return;
  }
  // Without a SOC deficit, the new driver intent can still be preconfirmed.
  // If neither is preconfirmed, hand over the SAME maneuver evidence to the
  // ordinary 5 s threshold confirmation, monitored throughout for easing.
  // Driver easing before/after threshold: HOLD/WAIT instead of forcing ICE
  // during deceleration. Renewed acceleration starts a fresh confirmation.
  // If either optional CAN input expires, the old immediate behaviour wins.
  BmwLaunchManeuver::Result maneuverResult = BmwLaunchManeuver::PROCEED;
  if (iceValidated) {
    maneuverResult=launchManeuver.evaluate(now,pedalPct,longAccelRaw,
                                           maneuverFresh);
    if (maneuverResult==BmwLaunchManeuver::SUSPEND) return;
    if (maneuverResult==BmwLaunchManeuver::RESUMED) {
      // A new acceleration after easing is a NEW maneuver: discard the
      // old 5 s evidence and require its own confirmation.
      launchIceIntent.reset();
      driverAcceleration.reset();
      bmwSportEntry.reset();
      return;
    }
  }
  launchEvActive = false;
  launchIceIntent.reset();
  bmwSportEntry.reset(); bmwEvPrep.reset();
  if (iceValidated) {
    launchManeuver.clearPending();
    launchThresholdPairSportKmh = launchReleaseKmh;
    launchThresholdPairEvKmh = bmwAdaptiveEv.adjustedEv(BmwLaunchStrategy::returnEvKmh(launchBaseKmh));
    launchThresholdPairActive = true;
    // Keep the current cycle telemetry coherent, too: normal energy update
    // will preserve this exact same pair on the next loop.
    algo.vSport = launchThresholdPairSportKmh;
    algo.vEv = launchThresholdPairEvKmh;
    const String launchSportReason =
        String(driverIceValidated
          ? "SPORT dupa EV START: accelerare reala confirmata 5 s; V_EV="
          : "SPORT dupa EV START: deficit SOC confirmat 5 s; V_EV=") +
        String(algo.vEv, 1) + " km/h";
    setRequest(REQUEST_SPORT,launchSportReason,false,true,BmwModeIntent::LAUNCH_SPORT);
  }
  // Otherwise ordinary speed/traffic/SOC logic resumes now, without
  // returning automatically to the pre-stop SPORT mode.
}

uint32_t sportToEvConfirmMs() {
  return MODE_SWITCH_CONFIRM_MS;
}

uint32_t evToSportConfirmMs() {
  return MODE_SWITCH_CONFIRM_MS;
}

void setRequest(RequestedMode r, const String &why, bool normalEv, bool normalSport,
                BmwModeIntent::Kind kind) {
  // Preparation belongs to a decision episode, but pedal/acceleration is
  // observed independently of a requested mode. Do not erase real evidence
  // on every EV/SPORT intent reversal before any physical mode change.
  if (r != algo.request) {
    bmwSportEntry.reset();
    bmwEvPrep.reset();
    normalIceIntent.reset();
  }
  // Release the frozen launch pair and post-return gate on actual confirmed
  // COMFORT (or physical stop/session), NOT on a provisional EV request.
  algo.normalSportHysteresis = (r == REQUEST_SPORT && normalSport);
  algo.normalEvHysteresis = (r == REQUEST_EV && normalEv);
  algo.request = r;
  algo.reason = why;
  bmwModeIntent.select(kind);
}

void runDecisionEngine() {
  bmwModeIntent.beginCycle();
  if (vehicleSession != SESSION_AWAKE) {
    bmwWarmup.invalidate();
    bmwSportEntry.reset();
    speedDowntrend.reset();
    bmwEvMotion.reset(); bmwEvPrep.reset(); bmwEvAfterReturn.decel=false;
    normalIceIntent.reset();
    driverAcceleration.reset();
    algo.reason =
        vehicleSession == SESSION_SLEEP
          ? "VEHICLE SLEEP: control suspendat"
          : "Astept trezirea masinii";
    return;
  }

  if (!car.speedValid || !car.socValid || !car.odoValid ||
      !car.rpmValid) {
    bmwWarmup.invalidate();
    String missing = "Astept: ";
    bool first = true;

    if (!car.speedValid) {
      missing += "SPEED";
      first = false;
    }
    if (!car.socValid) {
      if (!first) missing += " + ";
      missing += "SOC";
      first = false;
    }
    if (!car.odoValid) {
      if (!first) missing += " + ";
      missing += "ODO";
      first = false;
    }
    if (!car.rpmValid) {
      if (!first) missing += " + ";
      missing += "RPM";
    }

    bmwSportEntry.reset();
    bmwHandleEvConfirmation(millis()); // invalidate any anticipatory return on lost CAN
    if (!car.rpmValid) {
      // No learning or reuse of EV economy evidence across unknown propulsion.
      updateGlideObservations();
      launchIceIntent.reset();
    }
    algo.reason = missing;
    speedDowntrend.reset();
    bmwEvMotion.reset(); bmwEvPrep.reset(); bmwEvAfterReturn.decel=false;
    normalIceIntent.reset();
    launchManeuver.reset();
    driverAcceleration.reset();
    return;
  }

  // At every BOOT / physical WAKE, observe a FRESH RPM state before the
  // hysteresis has any request. This prevents a false COMFORT at 47 km/h
  // during the existing 5 s EV->SPORT confirmation.
  if (bmwBootSync.pending) {
    const uint32_t now = millis();
    const bool freshRpm = car.rpmValid && lastRpmOk != 0 &&
        (uint32_t)(now - lastRpmOk) <= FRESH_RPM_MS;
    RequestedMode observed = REQUEST_EV;
    if (!bmwBootSync.observeFreshRpm(freshRpm, car.rpmRaw, observed)) {
      algo.reason = "BOOT: astept RPM CAN proaspat";
      return;
    }
    algo.request = observed; bmwModeIntent.clear();
    algo.normalSportHysteresis = false;
    algo.normalEvHysteresis = false;
    bmwSportEntry.reset(); bmwEvPrep.reset();
    algo.reason = observed == REQUEST_SPORT
        ? "BOOT: ICE pornit; urmaresc trecerea la EV"
        : "BOOT: ICE oprit; urmaresc pragul SPORT";
  }

  speedDowntrend.observe(millis(), car.speed, car.speedValid);
  // 2.7.34: positive pedal AND positive longitudinal acceleration must be
  // sustained for 5 seconds to preconfirm a driver demand to start ICE.
  // This is independent of SOC/eSoc. Stale optional CAN inputs reset intent;
  // the existing speed-based 5 s fallback remains available.
  const uint32_t driverNow=millis();
  const bool driverFresh =
      lastPedalOk && (uint32_t)(driverNow-lastPedalOk)<=FRESH_PEDAL_MS &&
      lastLongAccelOk && (uint32_t)(driverNow-lastLongAccelOk)<=FRESH_LONG_ACCEL_MS;
  const float currentPedal = driverFresh ? car.acceleratorPedalCandidatePct : NAN;
  driverAcceleration.observe(driverNow,currentPedal,longAccelRaw,driverFresh);
  bmwEvMotion.observe(driverNow,car.speed,car.speedValid,
      driverAcceleration.active);
  if(bmwEvMotion.rising)speedDowntrend.reset(); // no preconfirmation across renewed acceleration
  updateThermalState();

  updateGlideObservations();
  updateEnergyRolling();

  // 2.9.12: winter thermal preference comes before launch, EV return,
  // JAM and valley decisions, but NEVER bypasses the AUTO-LIN safety gates.
  if (bmwHandleWarmup(driverNow)) return;

  // Retain the original independent SOC-shortfall preconfirmation.
  // 2.7.34 adds a separate observed driver-acceleration preconfirmation,
  // regardless of the SOC trajectory. Neither alone can bypass the speed
  // threshold, JAM/thermal rules, or the pedal-release gate for early entry.
  const bool normalIcePreferred = algo.request == REQUEST_EV &&
      !launchEvActive && glideTrialState != GLIDE_EV_TRIAL &&
      BmwLaunchStrategy::preconfirmIce(algo.eSoc, (int)algo.trafficState);
  normalIceIntent.observe(normalIcePreferred, millis());

  // Dynamic 15..30 km/h EV START, with prospective 5-second ICE intent.
  // Resolve the automatic COMFORT / physical ICE transition before EV START
  // can release a SPORT request using the wrong propulsion state.
  if (bmwHandleEvConfirmation(driverNow)) {
    bmwSportEntry.reset();
    // Preserve preparation of a genuine stationary launch, but do not evaluate
    // its release during WAIT_EV. If RPM reaches zero, the old launch path resumes.
    if(algo.request==REQUEST_EV && car.speed<=STOP_ENTER_KMH)updateLaunchOverrideState();
    return;
  }
  // Physical stop wins over preparation, including after an early SPORT return.
  // Existing LIN safety gates still determine when a physical press can occur.
  if(car.speed<=STOP_ENTER_KMH){
    bmwEvAfterReturn.reset(); launchThresholdPairActive=false; bmwEvPrep.reset(); speedDowntrend.reset();
    bmwSportEntry.reset();
    setRequest(REQUEST_EV,"EV: oprire completa; COMFORT prioritar",false,false,BmwModeIntent::STOP_EV);
    updateLaunchOverrideState();
    return;
  }
  const bool wasLaunching = launchEvActive;
  updateLaunchOverrideState();

  if (launchEvActive) {
    normalIceIntent.reset();
    String launchReason =
      "EV START: prag adaptiv " + String(launchReleaseKmh, 1) +
      " km/h; SOC vs target si temperatura";
    if(launchManeuver.gate==BmwLaunchManeuver::HOLD)
      launchReason="EV START: PAUSE SPORT - pedala redusa, acceleratie in domolire";
    else if(launchManeuver.gate==BmwLaunchManeuver::WAIT)
      launchReason="EV START: WAIT SPORT - accelerarea nu a fost reluata";
    setRequest(REQUEST_EV,launchReason,false,false,BmwModeIntent::LAUNCH_EV);
    bmwSportEntry.reset(); bmwEvPrep.reset();
    return;
  }
  if (wasLaunching && algo.request == REQUEST_SPORT) {
    // The already-validated ICE intention has won. Do not overwrite it with
    // another same-cycle traffic decision or re-start a 5-second timer.
    return;
  }
  // 2.7.34: continue observing pedal + longitudinal acceleration AFTER EV
  // START has ended and DURING the ordinary SPORT confirmation. Keeping the
  // same sample history detects a release shortly after threshold crossing.
  if (!launchEvActive && algo.request==REQUEST_EV) {
    launchManeuver.observe(driverNow,car.speed,algo.vSport,
                           currentPedal,longAccelRaw,driverFresh);
  }

  // A verified early return may not reuse old JAM/deceleration evidence.
  // A NEW, independently qualified 15 s SPORT+ICE valley observation is a
  // different intent; the ordinary urban gate must not starve it forever.
  // Once started, let the existing valley trial finish through its normal
  // priority path, even BEFORE PID49 has confirmed the change to COMFORT.
  if(glideTrialState!=GLIDE_EV_TRIAL && bmwEvAfterReturn.active &&
     bmwModeIntent.kind==BmwModeIntent::NORMAL_EV &&
     algo.request==REQUEST_EV && bmwReconcileOrdinaryIntent(driverNow))return;
  if(glideTrialState!=GLIDE_EV_TRIAL && bmwEvAfterReturn.active && bmwSelectedSport(driverNow)){
    if(algo.request!=REQUEST_SPORT)
      setRequest(REQUEST_SPORT,"SPORT: dupa revenire; reevaluare de la PID49");
    const uint32_t now=millis();
    const bool valid=car.speedValid && car.rpmValid && bmwEvMotion.valid;
    const bool coldFluid=algo.thermalKnown && !algo.iceWarm && algo.iceOn &&
      algo.trafficState!=TRAFFIC_JAM && car.speed>=15.0f;
    if(coldFluid){
      bmwEvPrep.reset(); bmwEvAfterReturn.decel=false;
      algo.reason="SPORT: dupa revenire; ICE rece in trafic fluid";return;
    }
    // Keep cold/stop-and-go protection and the original ordinary prep.
    // updateGlideTrialState still requires real fresh SPORT, running ICE,
    // a full 15 s observation, fuel <2 L/100 km and compatible speed.
    // Do not clear afterReturn on an unconfirmed request or cooldown.
    if(algo.trafficState!=TRAFFIC_JAM){
      updateGlideTrialState();
      if(glideTrialState==GLIDE_EV_TRIAL){bmwSportEntry.reset();return;}
    }
    if(car.speed>=algo.vSport){bmwEvPrep.reset();bmwEvAfterReturn.decel=false;}
    const bool ready=bmwEvAfterReturn.observe(valid,bmwEvMotion.rising,
      bmwEvMotion.falling,bmwEvPrep.active);
    if(!ready){bmwEvPrep.reset();algo.reason="SPORT: dupa revenire; astept decelerare noua";return;}
    const bool eligible=bmwEvPrep.observe(now,car.speed,algo.vEv,algo.vSport,valid,
      bmwEvMotion.rising,bmwEvMotion.falling,false);
    const uint32_t confirmMs=bmwAdaptiveEv.requiredMs(sportToEvConfirmMs(),false,false,car.rpmRaw>100U);
    if(eligible && bmwEvPrep.elapsed>=confirmMs){
      setRequest(REQUEST_EV,"EV: dupa revenire SPORT; decelerare noua si temporizare completa",true,false,BmwModeIntent::NORMAL_EV);
      bmwEvPrep.reset();
    }else if(eligible){
      algo.reason="SPORT: dupa revenire; confirmare EV in "+String((confirmMs-bmwEvPrep.elapsed+999)/1000)+" s";
    }else algo.reason="SPORT: dupa revenire; pregatire EV suspendata / astept V_EV";
    return;
  }

  // Hard traffic rule agreed earlier:
  // confirmed jam + <20 km/h -> EV regardless of SOC trajectory.
  bool severeStopGo =
      algo.trafficState == TRAFFIC_JAM &&
      car.speed < 20.0f;

  // Thermal protection: cold engine already running + fluid section ->
  // keep it running coherently, even down toward 15-25 km/h.
  bool coldIceRunningFluid =
      algo.thermalKnown &&
      !algo.iceWarm &&
      algo.iceOn &&
      algo.trafficState != TRAFFIC_JAM &&
      car.speed >= 15.0f;

  // Cold engine + stop/go -> EV; avoid ON/OFF cycling.
  bool coldStopGo =
      algo.thermalKnown &&
      !algo.iceWarm &&
      algo.trafficState == TRAFFIC_JAM &&
      car.speed < 30.0f;

  if (severeStopGo) {
    if (glideTrialState == GLIDE_EV_TRIAL) glideTrialState = GLIDE_IDLE;
    setRequest(REQUEST_EV, "EV: ambuteiaj confirmat, viteza <20 km/h",false,false,BmwModeIntent::JAM_EV);
    bmwSportEntry.reset(); bmwEvPrep.reset();
    return;
  }

  if (coldStopGo) {
    if (glideTrialState == GLIDE_EV_TRIAL) glideTrialState = GLIDE_IDLE;
    setRequest(REQUEST_EV, "EV: ICE rece + stop-and-go; evitam ON/OFF repetat",false,false,BmwModeIntent::JAM_EV);
    bmwSportEntry.reset(); bmwEvPrep.reset();
    return;
  }

  if (coldIceRunningFluid) {
    if (glideTrialState == GLIDE_EV_TRIAL) glideTrialState = GLIDE_IDLE;
    setRequest(REQUEST_SPORT, "SPORT: ICE rece, deja pornit, trafic fluid; il lasam sa se incalzeasca coerent",false,false,BmwModeIntent::COLD_SPORT);
    bmwSportEntry.reset(); bmwEvPrep.reset();
    return;
  }

  // 2.7.10: fuel + speed downhill test (15 s verified SPORT+ICE), not HV charging.
  if(glideTrialState!=GLIDE_EV_TRIAL && bmwReconcileOrdinaryIntent(driverNow))return;

  GlideTrialState glideBefore =
      glideTrialState;

  RequestedMode requestBeforeGlide =
      algo.request;

  updateGlideTrialState();

  bool glideChangedThisCycle =
      glideTrialState != glideBefore ||
      algo.request != requestBeforeGlide;

  if (glideTrialState == GLIDE_EV_TRIAL ||
      glideChangedThisCycle) {
    bmwSportEntry.reset();
    return;
  }

  // A failed valley trial inhibits ONLY a second trial for 60 s.
  // Ordinary urban, jam, SOC and speed decisions continue immediately.


  // Normal hysteresis with symmetrical temporal confirmation:
  // threshold must remain crossed for 5 s in either direction.
  uint32_t now = millis();

  if (algo.request == REQUEST_EV) {
    bmwEvPrep.reset();

    if (bmwSportEntry.observe(now,car.speed,algo.vSport,car.speedValid,FRESH_SPEED_MS)) {
      const uint32_t confirmMs = evToSportConfirmMs();
      const uint32_t elapsed = bmwSportEntry.elapsed(now);
      const bool speedDeadline = bmwSportEntry.due(now,confirmMs);
      bool easingBlocked = false;
      // Pedal/acceleration may defer ONLY the prospective shortcut. At the
      // continuous-speed deadline, neither HOLD nor WAIT may prolong EV.
      if (!speedDeadline && (launchManeuver.gate!=BmwLaunchManeuver::CLEAR ||
          (driverFresh && launchManeuver.readyToHold(now,currentPedal)))) {
        const BmwLaunchManeuver::Result driverResult =
            launchManeuver.evaluate(now,currentPedal,longAccelRaw,driverFresh);
        if (driverResult==BmwLaunchManeuver::SUSPEND) {
          normalIceIntent.reset();
          easingBlocked=true;
        } else if (driverResult==BmwLaunchManeuver::RESUMED) {
          normalIceIntent.reset();
          driverAcceleration.reset();
        }
      }
      const bool prospectiveSocConfirmed = normalIceIntent.confirmed(
          now, LAUNCH_ICE_INTENT_CONFIRM_MS);
      const bool prospectiveDriverConfirmed = driverAcceleration.confirmed(
          now, LAUNCH_ICE_INTENT_CONFIRM_MS);
      if (bmwSportEntry.ready(now,confirmMs,
                             prospectiveSocConfirmed || prospectiveDriverConfirmed,easingBlocked)) {
        setRequest(REQUEST_SPORT,
          speedDeadline
            ? "SPORT: 5 s consecutive peste V_SPORT; pedala nu reseteaza contorul"
            : (prospectiveDriverConfirmed
                ? "SPORT: accelerare reala confirmata anticipat 5 s; prag atins"
                : "SPORT: deficit SOC confirmat anticipat 5 s; prag atins"), false, !evEconomyLatch,BmwModeIntent::NORMAL_SPORT
        );
        bmwSportEntry.reset();
        launchManeuver.clearPending();
      } else {
        const uint32_t remain=(confirmMs-elapsed+999)/1000;
        algo.reason=String(easingBlocked
                    ? "EV: pedala relaxata; contor V_SPORT continua; "
                    : "EV mentinut: peste V_SPORT; ") + String(remain) + " s";
      }
    } else {
      bmwSportEntry.reset();
      launchManeuver.lostThreshold();

      algo.reason =
          "EV mentinut: viteza sub V_SPORT (" +
          String(car.speed, (unsigned int)0) + " < " +
          String(algo.vSport, (unsigned int)1) + " km/h)";
    }

  } else {
    bmwSportEntry.reset();

    const bool stopped = car.speed <= STOP_ENTER_KMH;
    const bool eligible = bmwEvPrep.observe(now,car.speed,algo.vEv,algo.vSport,
        car.speedValid && car.rpmValid && bmwEvMotion.valid,
        bmwEvMotion.rising,bmwEvMotion.falling,stopped);
    if (eligible) {
      const bool confirmedDowntrend = !bmwEvPrep.interrupted && speedDowntrend.decliningFor5s(now);
      const bool actualIceRunning = car.rpmRaw > 100U;
      const uint32_t confirmMs = bmwAdaptiveEv.requiredMs(
          sportToEvConfirmMs(),confirmedDowntrend,stopped,actualIceRunning);
      const uint32_t elapsed = bmwEvPrep.elapsed;
      if (elapsed >= confirmMs) {
        setRequest(REQUEST_EV,
          bmwAdaptiveEv.caution
          ? "EV: V_EV confirmat adaptiv; prudenta=" +
              String(bmwAdaptiveEv.caution) + "/3; timp=" + String(confirmMs) + " ms"
          : (confirmedDowntrend ? "EV: sub V_EV, 5 s tendinta de decelerare confirmata anterior"
                                : "EV: sub V_EV confirmat 5 s"), true,false,BmwModeIntent::NORMAL_EV);
        bmwEvPrep.reset();
      } else {
        const uint32_t remain=(confirmMs-elapsed+999)/1000;
        algo.reason="SPORT mentinut: confirmare EV adaptiva in " + String(remain) +
                    " s; prudenta=" + String(bmwAdaptiveEv.caution) + "/3";
      }
    } else if (bmwEvPrep.active) {
      algo.reason="SPORT: PREGATIRE_EV suspendata; acumulat=" + String(bmwEvPrep.elapsed) + " ms";
    } else {
      algo.reason="SPORT: astept decelerare / V_EV; contor resetat";
    }
  }
}

// -------------------------- Driver panel / LIN bridge -------------------------
//
// FINAL APPLICATION LOGIC
//
// BMW master side:
//   - master asks for the 3-button status;
//   - ESP answers immediately from already cached state.
//
// Original button-panel side:
//   - after answering BMW, ESP queries/samples the original button slave;
//   - that result is cached and becomes visible to BMW on the NEXT master poll.
//
// Therefore:
//   MASTER poll N -> response from cache(N-1) -> read physical panel -> cache(N)
//
// A real driver command always wins over automation.
// ECO PRO is special: a genuine ECO PRO command sets a persistent latch.
// The latch is cleared only by:
//   - genuine SPORT,
//   - genuine COMFORT,
//   - a completely new vehicle session.
//
// While the ECO latch is active, automatic SPORT/COMFORT pulses are suppressed.
// We do NOT need to pretend ECO is physically held forever; one real ECO pulse
// is forwarded, while the latch remembers the driver's intent internally.
//
// SPORT/COMFORT real presses are forwarded one cycle later and then automation
// waits DRIVER_PRIORITY_HOLDOFF_MS before it may issue a different virtual pulse.
//
// Three external adapters still need real BMW knowledge:
//   getDateTime()            - currently clock stub;
//   readButtonPanelRequest() - currently returns NONE;
//   respondToCarMaster()     - physical actuation remains disabled in SHADOW.
//
// Propulsion demand is no longer a stub in v2.6: it is derived from validated
// K-CAN4 HV battery power, with an explicit SPORT->EV downhill trial.

// -------------------------- Adapter #2: read physical button slave ------------

DriverButtonEvent readButtonPanelRequest() {
  // STEP 3 STUB.
  //
  // Later this function becomes the LIN master for the isolated button-panel
  // segment (GPIO20/GPIO21 + LIN transceiver) and returns the decoded state:
  // NONE / SPORT / COMFORT / ECO PRO.
  //
  // For now the panel is physically disconnected, therefore "nothing pressed".
  driverInputSource = "STUB: panou neconectat -> NONE";
  return DRIVER_BUTTON_NONE;
}

const char* driverButtonName(DriverButtonEvent e) {
  switch (e) {
    case DRIVER_BUTTON_SPORT:   return "SPORT";
    case DRIVER_BUTTON_COMFORT: return "COMFORT / EV";
    case DRIVER_BUTTON_ECO_PRO: return "ECO PRO";
    default:                    return "NONE";
  }
}

DriverButtonEvent requestedModeToButton(RequestedMode r) {
  return r == REQUEST_SPORT
           ? DRIVER_BUTTON_SPORT
           : DRIVER_BUTTON_COMFORT;
}

RequestedMode physicalButtonToRequestedMode(DriverButtonEvent e) {
  return e == DRIVER_BUTTON_SPORT
           ? REQUEST_SPORT
           : REQUEST_EV;
}

// -------------------------- Adapter #3: answer BMW master --------------------

uint8_t linDummyChecksum4(uint8_t a, uint8_t b, uint8_t c) {
  return (uint8_t)(0xFFu - (uint8_t)(a + b + c));
}

uint8_t dummyByteForButton(DriverButtonEvent response) {
  switch (response) {
    case DRIVER_BUTTON_SPORT:   return LIN_DUMMY_COM1;
    case DRIVER_BUTTON_COMFORT: return LIN_DUMMY_COM2;
    case DRIVER_BUTTON_ECO_PRO: return LIN_DUMMY_ECOPRO;
    default:                    return LIN_DUMMY_NONE;
  }
}

// CAR/sniffer build: physical LIN transmission is intentionally absent, not
// merely disabled behind a UI switch.  This function never sends any bytes.
bool respondToCarMaster(DriverButtonEvent response) {
  (void)response;
  return false;
}

// -------------------------- Bridge state machine -----------------------------

bool driverHoldoffActive(uint32_t now) {
  if (lastDriverButtonEventMs == 0) return false;
  return (uint32_t)(now - lastDriverButtonEventMs) <
         DRIVER_PRIORITY_HOLDOFF_MS;
}

void resetLinControlState(const String &why) {
  // A fresh vehicle session always restarts our own automatic management.
  ecoOverrideLatch = false;

  panelCachedForNextMaster = DRIVER_BUTTON_NONE;
  panelLastRead = DRIVER_BUTTON_NONE;
  masterResponseNow = DRIVER_BUTTON_NONE;
  lastDriverButton = DRIVER_BUTTON_NONE;

  lastDriverButtonEventMs = 0;
  lastLinLogicalCycleMs = 0;

  commandedModeKnown = false;
  commandedMode = REQUEST_EV;

  controlInterventionAllowed = false;
  controlGateStatus = "RESET: " + why;
  ecoProSource = "LATCH OFF: sesiune noua";
  driverInputSource = "PANEL READ STUB = NONE";
  linControlStatus = "LIN bridge resetat";
}

void processCachedPhysicalPanel(uint32_t now,
                                DriverButtonEvent cached,
                                DriverButtonEvent &response) {
  if (cached == DRIVER_BUTTON_NONE) return;

  lastDriverButton = cached;
  lastDriverButtonEventMs = now;

  if (cached == DRIVER_BUTTON_ECO_PRO) {
    ecoOverrideLatch = true;
    ecoProSource = "LATCH ON: ECO PRO cerut de panoul fizic";

    // Forward the real driver's ECO command. The latch remains even after the
    // physical panel returns NONE.
    response = DRIVER_BUTTON_ECO_PRO;
    controlInterventionAllowed = false;
    controlGateStatus = "BLOCAT: ECO PRO = prioritate sofer";
    return;
  }

  if (cached == DRIVER_BUTTON_SPORT ||
      cached == DRIVER_BUTTON_COMFORT) {

    // A genuine SPORT/COMFORT explicitly exits ECO override.
    ecoOverrideLatch = false;
    ecoProSource =
        "LATCH OFF: soferul a cerut " +
        String(driverButtonName(cached));

    // Forward the genuine driver request unchanged.
    response = cached;

    commandedMode = physicalButtonToRequestedMode(cached);
    commandedModeKnown = true;

    controlInterventionAllowed = false;
    controlGateStatus =
        "SOFER: forward " + String(driverButtonName(cached));
  }
}

void linControlTick() {
  const uint32_t now = millis();

  if ((uint32_t)(now - lastLinLogicalCycleMs) <
      LIN_LOGICAL_POLL_MS) {
    return;
  }
  lastLinLogicalCycleMs = now;
  linLogicalPollCount++;

  if (vehicleSession != SESSION_AWAKE) {
    controlInterventionAllowed = false;
    masterResponseNow = DRIVER_BUTTON_NONE;
    controlGateStatus = "BLOCAT: masina nu este AWAKE";
    linControlStatus = "LIN bridge: SLEEP/UNKNOWN";

    // Even in dummy mode there is no logical master poll while the car sleeps.
    return;
  }

  // -----------------------------------------------------------------------
  // MASTER POLL N:
  // Decide the answer using ONLY the physical-panel state cached previously.
  // -----------------------------------------------------------------------
  DriverButtonEvent response = DRIVER_BUTTON_NONE;

  processCachedPhysicalPanel(
      now,
      panelCachedForNextMaster,
      response);

  if (response == DRIVER_BUTTON_NONE) {
    if (ecoOverrideLatch) {
      // ECO has already been physically requested. Keep our hands off.
      controlInterventionAllowed = false;
      controlGateStatus = "BLOCAT: ECO PRO latch activ";

    } else if (driverHoldoffActive(now)) {
      controlInterventionAllowed = false;

      uint32_t left =
          (DRIVER_PRIORITY_HOLDOFF_MS -
           (uint32_t)(now - lastDriverButtonEventMs) +
           999UL) / 1000UL;

      controlGateStatus =
          "BLOCAT: prioritate sofer inca " +
          String(left) + " s";

    } else {
      controlInterventionAllowed = true;
      controlGateStatus = "LIBER: automatism activ";

      RequestedMode desired = algo.request;

      // Virtual SPORT/COMFORT is a MOMENTARY button press:
      // exactly one master response when the desired state changes.
      if (!commandedModeKnown ||
          desired != commandedMode) {

        response = requestedModeToButton(desired);
      }
    }
  }

  masterResponseNow = response;

  bool txOk = respondToCarMaster(response);

  if (txOk) {
    if (response == DRIVER_BUTTON_SPORT ||
        response == DRIVER_BUTTON_COMFORT) {

      // If this was an automatic pulse or a forwarded real driver pulse,
      // the logical car mode is now considered known.
      commandedMode =
          physicalButtonToRequestedMode(response);
      commandedModeKnown = true;
    }

    linControlStatus =
        "MASTER<-ESP: " +
        String(driverButtonName(response)) +
        " | ECO latch=" +
        String(ecoOverrideLatch ? "ON" : "OFF");
  } else {
    linControlStatus =
        "Raspuns master nereusit/neimplementat: " +
        String(driverButtonName(response));
  }

  // -----------------------------------------------------------------------
  // AFTER MASTER POLL N:
  // Query/sample the original slave. This value is intentionally NOT allowed
  // to alter the response we have just sent. It belongs to poll N+1.
  // -----------------------------------------------------------------------
  panelLastRead = readButtonPanelRequest();
  panelCachedForNextMaster = panelLastRead;
}

// No separate URBAN/LONG TRIP mode remains. The old endpoints, if called by
// a cached browser page, simply acknowledge the single automatic strategy.
void setUserMode(UserMode m) {
  (void)m;
  algo.mode = MODE_URBAN;
  algo.reason = "Strategie unica AUTO CONTINUU";
}


// Cross-thread remote stage flag, owned by OTA download task.
static volatile bool remoteOtaBusy = false;
static volatile bool remoteStageReady = false;
// -------------------------- OTA / rollback / signature ------------------
bool otaWindowOpen() {
  return (uint32_t)(millis() - otaBootStartedMs) < OTA_WINDOW_MS;
}

uint32_t otaWindowRemainingSec() {
  uint32_t elapsed = (uint32_t)(millis() - otaBootStartedMs);
  if (elapsed >= OTA_WINDOW_MS) return 0;
  return (OTA_WINDOW_MS - elapsed + 999UL) / 1000UL;
}

bool otaRollbackBuildEnabled() {
#if (defined(CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE) && CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE) || (defined(CONFIG_BOOTLOADER_APP_ROLLBACK) && CONFIG_BOOTLOADER_APP_ROLLBACK)
  return true;
#else
  return false;
#endif
}

String otaStateName(esp_ota_img_states_t state) {
  switch (state) {
    case ESP_OTA_IMG_NEW:            return "NEW";
    case ESP_OTA_IMG_PENDING_VERIFY: return "PENDING_VERIFY";
    case ESP_OTA_IMG_VALID:          return "VALID";
    case ESP_OTA_IMG_INVALID:        return "INVALID";
    case ESP_OTA_IMG_ABORTED:        return "ABORTED";
    case ESP_OTA_IMG_UNDEFINED:
    default:                         return "UNDEFINED";
  }
}

String otaPartitionLabel(const esp_partition_t* p) {
  if (!p) return "—";
  return String(p->label);
}

void refreshOtaRunningState() {
  otaRunningState = ESP_OTA_IMG_UNDEFINED;
  otaPendingVerify = false;

  const esp_partition_t* running = esp_ota_get_running_partition();
  if (!running) return;

  esp_ota_img_states_t state;
  if (esp_ota_get_state_partition(running, &state) == ESP_OK) {
    otaRunningState = state;
    otaPendingVerify = (state == ESP_OTA_IMG_PENDING_VERIFY);
  }
}

uint32_t readLe32(const uint8_t* p) {
  return ((uint32_t)p[0]) |
         ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

void sha256Buffer(const uint8_t* data, size_t len, uint8_t out[32]) {
  mbedtls_sha256_context ctx;
  mbedtls_sha256_init(&ctx);
  mbedtls_sha256_starts(&ctx, 0);
  mbedtls_sha256_update(&ctx, data, len);
  mbedtls_sha256_finish(&ctx, out);
  mbedtls_sha256_free(&ctx);
}

bool verifyOtaSignature(const uint8_t* trailer) {
  // Trailer layout:
  //   0..7    magic "BMWOTA12"
  //   8..11   format version LE
  //   12..15  firmware length LE
  //   16..47  SHA-256(firmware)
  //   48..79  ECDSA r
  //   80..111 ECDSA s
  //   112..119 key id
  //   120..127 reserved = 0

  uint8_t tbs[56];
  memcpy(tbs, trailer, 48);          // magic + format + len + firmware hash
  memcpy(tbs + 48, trailer + 112, 8); // key id

  uint8_t tbsHash[32];
  sha256Buffer(tbs, sizeof(tbs), tbsHash);

  mbedtls_ecp_group grp;
  mbedtls_ecp_point q;
  mbedtls_mpi r;
  mbedtls_mpi sigS;

  mbedtls_ecp_group_init(&grp);
  mbedtls_ecp_point_init(&q);
  mbedtls_mpi_init(&r);
  mbedtls_mpi_init(&sigS);

  int rc = mbedtls_ecp_group_load(&grp, MBEDTLS_ECP_DP_SECP256R1);
  if (rc == 0) {
    rc = mbedtls_ecp_point_read_binary(
        &grp, &q, OTA_PUBLIC_KEY, sizeof(OTA_PUBLIC_KEY));
  }
  if (rc == 0) {
    rc = mbedtls_ecp_check_pubkey(&grp, &q);
  }
  if (rc == 0) {
    rc = mbedtls_mpi_read_binary(&r, trailer + 48, 32);
  }
  if (rc == 0) {
    rc = mbedtls_mpi_read_binary(&sigS, trailer + 80, 32);
  }
  if (rc == 0) {
    rc = mbedtls_ecdsa_verify(
        &grp, tbsHash, sizeof(tbsHash), &q, &r, &sigS);
  }

  mbedtls_mpi_free(&sigS);
  mbedtls_mpi_free(&r);
  mbedtls_ecp_point_free(&q);
  mbedtls_ecp_group_free(&grp);

  return rc == 0;
}

void otaFreeHashContext() {
  if (otaImageShaActive) {
    mbedtls_sha256_free(&otaImageSha);
    otaImageShaActive = false;
  }
}

void otaAbortSession(const String& why, int httpStatus = 400) {
  if (otaHandleOpen) {
    esp_ota_abort(otaHandle);
    otaHandleOpen = false;
  }

  otaFreeHashContext();

  otaUploadInProgress = false;
  otaUploadFailed = true;
  otaUploadHttpStatus = httpStatus;
  otaUploadMessage = why;
}

bool otaWriteFirmwareBytes(const uint8_t* data, size_t len) {
  if (len == 0) return true;
  if (!otaHandleOpen || !otaTargetPartition) return false;

  if (otaFirmwareBytes + len > otaTargetPartition->size) {
    otaAbortSession("Imaginea firmware depășește partiția OTA.", 413);
    return false;
  }

  esp_err_t err = linMeterOtaWrite(otaHandle, data, len);
  if (err != ESP_OK) {
    otaAbortSession(
        "Eroare scriere OTA: " + String(esp_err_to_name(err)), 500);
    return false;
  }

  mbedtls_sha256_update(&otaImageSha, data, len);
  otaFirmwareBytes += len;
  return true;
}

bool otaFeedSignedBytes(const uint8_t* data, size_t len) {
  otaReceivedBytes += len;

  // Always retain the last 128 bytes. They are the signature trailer
  // and are never written into the ESP application partition.
  if (otaTailLen + len <= OTA_TRAILER_SIZE) {
    memcpy(otaTail + otaTailLen, data, len);
    otaTailLen += len;
    return true;
  }

  const size_t emit = otaTailLen + len - OTA_TRAILER_SIZE;

  if (emit <= otaTailLen) {
    if (!otaWriteFirmwareBytes(otaTail, emit)) return false;

    const size_t remainOld = otaTailLen - emit;
    if (remainOld > 0) {
      memmove(otaTail, otaTail + emit, remainOld);
    }
    memcpy(otaTail + remainOld, data, len);
    otaTailLen = remainOld + len;
  } else {
    if (otaTailLen > 0) {
      if (!otaWriteFirmwareBytes(otaTail, otaTailLen)) return false;
    }

    const size_t fromNew = emit - otaTailLen;
    if (fromNew > 0) {
      if (!otaWriteFirmwareBytes(data, fromNew)) return false;
    }

    const size_t keep = len - fromNew;
    if (keep != OTA_TRAILER_SIZE) {
      otaAbortSession("Eroare internă la separarea semnăturii OTA.", 500);
      return false;
    }

    memcpy(otaTail, data + fromNew, OTA_TRAILER_SIZE);
    otaTailLen = OTA_TRAILER_SIZE;
  }

  return true;
}

bool otaStartSession(const String& filename) {
  otaUploadFailed = false;
  otaUploadMessage = "Upload în curs...";
  otaUploadHttpStatus = 500;
  otaTargetPartition = nullptr;
  otaTailLen = 0;
  otaFirmwareBytes = 0;
  otaReceivedBytes = 0;

  if (!otaWindowOpen()) {
    otaAbortSession("Fereastra OTA de 3 minute a expirat.", 404);
    return false;
  }

  if (otaRestartAtMs != 0) {
    otaAbortSession("ESP32 este deja programat pentru restart după un update reușit.", 409);
    return false;
  }

  if (otaUploadInProgress || otaHandleOpen || remoteOtaBusy || remoteStageReady) {
    otaAbortSession("Există deja un upload OTA în curs.", 409);
    return false;
  }

  refreshOtaRunningState();
  if (otaPendingVerify) {
    otaAbortSession(
        "Versiunea curentă este PENDING_VERIFY. Confirm-o sau repornește pentru rollback.",
        409);
    return false;
  }

  if (!filename.endsWith(".bin")) {
    otaAbortSession("Selectează fișierul firmware semnat cu extensia .bin.", 400);
    return false;
  }

  otaTargetPartition = esp_ota_get_next_update_partition(nullptr);
  if (!otaTargetPartition) {
    otaAbortSession("Nu există partiție ota_0/ota_1 disponibilă.", 500);
    return false;
  }

  esp_err_t err = linMeterOtaBegin(
      otaTargetPartition, OTA_SIZE_UNKNOWN, &otaHandle);
  if (err != ESP_OK) {
    otaAbortSession(
        "esp_ota_begin a eșuat: " + String(esp_err_to_name(err)), 500);
    return false;
  }

  otaHandleOpen = true;
  otaUploadInProgress = true;

  mbedtls_sha256_init(&otaImageSha);
  mbedtls_sha256_starts(&otaImageSha, 0);
  otaImageShaActive = true;

  return true;
}

bool otaFinalizeSignedImage() {
  if (otaUploadFailed || !otaUploadInProgress) return false;

  if (!otaWindowOpen()) {
    otaAbortSession("Fereastra OTA a expirat în timpul uploadului.", 404);
    return false;
  }

  if (otaTailLen != OTA_TRAILER_SIZE) {
    otaAbortSession(
        "Fișier prea mic sau nesemnat: lipsește trailerul BMW OTA.", 400);
    return false;
  }

  if (memcmp(otaTail, OTA_TRAILER_MAGIC, sizeof(OTA_TRAILER_MAGIC)) != 0) {
    otaAbortSession(
        "Firmware refuzat: nu are semnătura BMW OTA.", 403);
    return false;
  }

  const uint32_t formatVersion = readLe32(otaTail + 8);
  const uint32_t declaredFirmwareLen = readLe32(otaTail + 12);

  if (formatVersion != OTA_SIGN_FORMAT) {
    otaAbortSession("Format de semnătură OTA necunoscut.", 403);
    return false;
  }

  if (declaredFirmwareLen != otaFirmwareBytes) {
    otaAbortSession("Firmware refuzat: lungime semnată incorectă.", 403);
    return false;
  }

  if (memcmp(otaTail + 112, OTA_KEY_ID, sizeof(OTA_KEY_ID)) != 0) {
    otaAbortSession("Firmware refuzat: cheie de semnare neautorizată.", 403);
    return false;
  }

  for (size_t i = 120; i < 128; i++) {
    if (otaTail[i] != 0) {
      otaAbortSession("Firmware refuzat: trailer OTA invalid.", 403);
      return false;
    }
  }

  uint8_t calculatedHash[32];
  mbedtls_sha256_finish(&otaImageSha, calculatedHash);
  otaFreeHashContext();

  if (memcmp(calculatedHash, otaTail + 16, 32) != 0) {
    otaAbortSession("Firmware refuzat: SHA-256 nu corespunde.", 403);
    return false;
  }

  if (!verifyOtaSignature(otaTail)) {
    otaAbortSession("Firmware refuzat: semnătură ECDSA invalidă.", 403);
    return false;
  }

  // Signature is valid. Only now finalize the ESP image itself.
  esp_err_t err = linMeterOtaEnd(otaHandle);
  otaHandleOpen = false;  // esp_ota_end invalidates the handle even on failure

  if (err != ESP_OK) {
    otaUploadInProgress = false;
    otaUploadFailed = true;
    otaUploadHttpStatus = 400;
    otaUploadMessage =
        "Firmware semnat, dar imagine ESP invalidă: " +
        String(esp_err_to_name(err));
    return false;
  }

  if (wakeProcessingPending) {
    otaUploadInProgress = false;
    otaUploadFailed = true;
    otaUploadHttpStatus = 409;
    otaUploadMessage = "OTA amanat: ciclul zilei asteapta data/ora";
    return false;
  }
  savePersistentState(true); // local OTA: same checkpoint as remote OTA
  err = linMeterOtaBoot(otaTargetPartition);
  if (err != ESP_OK) {
    otaUploadInProgress = false;
    otaUploadFailed = true;
    otaUploadHttpStatus = 500;
    otaUploadMessage =
        "Imagine validă, dar nu pot seta partiția de boot: " +
        String(esp_err_to_name(err));
    return false;
  }

  otaUploadInProgress = false;
  otaUploadFailed = false;
  otaUploadHttpStatus = 200;
  otaUploadMessage =
      "Firmware semnat acceptat. Repornez în noua versiune PENDING_VERIFY...";
  otaRestartAtMs = millis() + 1500UL;
  return true;
}

void handleOtaUploadData() {
  HTTPUpload& upload = server.upload();

  if (upload.status == UPLOAD_FILE_START) {
    otaStartSession(upload.filename);
    return;
  }

  if (upload.status == UPLOAD_FILE_WRITE) {
    if (otaUploadFailed || !otaUploadInProgress) return;

    if (!otaWindowOpen()) {
      otaAbortSession("Fereastra OTA a expirat în timpul uploadului.", 404);
      return;
    }

    otaFeedSignedBytes(upload.buf, upload.currentSize);
    return;
  }

  if (upload.status == UPLOAD_FILE_END) {
    if (!otaUploadFailed) {
      otaFinalizeSignedImage();
    }
    return;
  }

  if (upload.status == UPLOAD_FILE_ABORTED) {
    otaAbortSession("Upload OTA întrerupt.", 400);
  }
}

void handleOtaUploadFinish() {
  // This check is intentionally server-side as well. After 3 minutes
  // the endpoint cannot perform an OTA even if somebody crafts a POST manually.
  if (!otaWindowOpen() && !otaUploadInProgress && !otaUploadFailed) {
    server.send(404, "text/plain; charset=utf-8",
                "Endpoint OTA indisponibil: fereastra de 3 minute a expirat.");
    return;
  }

  server.sendHeader("Connection", "close");
  server.send(
      otaUploadHttpStatus,
      "text/plain; charset=utf-8",
      otaUploadMessage);
}

void handleOtaConfirm() {
  refreshOtaRunningState();

  if (!otaPendingVerify) {
    server.send(
        409, "text/plain; charset=utf-8",
        "Versiunea curentă nu este PENDING_VERIFY.");
    return;
  }

  esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
  if (err != ESP_OK) {
    server.send(
        500, "text/plain; charset=utf-8",
        "Confirmarea a eșuat: " + String(esp_err_to_name(err)));
    return;
  }

  refreshOtaRunningState();

  server.send(
      200, "text/plain; charset=utf-8",
      "Versiunea a fost confirmată VALID. Rollback-ul a fost anulat.");
}

// -------------------------- Web UI --------------------------
// Networking lives in a separate module; CAN/LIN/decision code is untouched.
#include "BMW_LinTrace.h"
// 2.8.2 fix: networkTask is defined before the physical LIN modules.
// Defer reading their counters until after those modules are included.
static void linMeterNetworkTickCurrent(PubSubClient& mqtt);
static void lin08RawNetworkTick(PubSubClient& mqtt);
#include "BMW_Networking.h"
#include "BMW_StatusLED.h"
#include "BMW_RemoteOTA.h"
#include "BMW_LinStudio.h"
#include "BMW_LinBridge.h"
// Physical gesture alone toggles AUTO. Manual MQTT SPORT/COMFORT is one-shot;
// a completed local TX synchronizes AUTO request/known state.
static void autoLinCancelTx(const char* why);
static void autoLinManualArm();
static void autoLinManualTxComplete(uint8_t mode);
#include "BMW_LinVirtual.h"
static bool autoLinVirtualBlocked();
#include "BMW_Lin08Inject.h"
#include "BMW_Lin08RawExport.h"
static uint32_t bmwLinTimingOverwritten(){return lin08CaptureOverwritten;}
// All five counters are declared now (BMW_LinBridge + BMW_Lin08Inject).
// Does not change ISR timing, packet format, LIN control, or metric sampling.
static void linMeterNetworkTickCurrent(PubSubClient& mqtt) {
  linMeterNetworkTick(mqtt, lin2ForcedReleases, lin08HeadCount,
                      lin08Good, lin08Bad, lin08Overruns);
}
#include "BMW_RemoteLIN.h"
#include "BMW_LowSocGate.h"
#include "BMW_AutoLin.h"
// WARMUP is a preference only. The existing physical/OTA/LOW_SOC/feedback
// and ICE guard remain authoritative at the single AUTO-LIN output point.
static bool bmwHandleWarmup(uint32_t now) {
  const bool freshTemp=bmwObs.coolant.fresh(now) &&
      (!wakeStartedMs || (int32_t)(bmwObs.coolant.lastMs-wakeStartedMs)>=0);
  const bool freshRpm=car.rpmValid && lastRpmOk && now-lastRpmOk<=FRESH_RPM_MS;
  const bool allowed=autoLinEnabled && lin08PhysicalLast.data[2]==0 &&
      !otaPendingVerify && !otaUploadInProgress && !otaHandleOpen && !remoteOtaBusy &&
      !remoteLinInFlightActive && !lin08ManualActive && !linTraceActive && !linTraceBuffered() &&
      !autoLinSocGate.inhibited && car.soc>=8.0f;
  const bool wasActive=bmwWarmup.active;
  // LONG_STOP is not congestion. At a standstill use the saved pre-stop
  // traffic context, just as ordinary EV START does; on movement the
  // classifier itself restores that context for its 15-s recovery.
  const bool stopped=car.speed<=BmwWarmup::STOP_SPEED_KMH;
  const int warmupTraffic=stopped?launchTrafficContext():(int)algo.trafficState;
  const bool slowOrJam=warmupTraffic==TRAFFIC_SLOW || warmupTraffic==TRAFFIC_JAM;
  // At a genuine launch, use the shared ordinary EV START calculation.
  // If WARMUP first activates already moving, use the ordinary planned
  // SPORT threshold, never the temporary 255 km/h economy exception.
  float launchBase=0.0f;
  const float calculated=stopped?bmwLaunchSportKmh(launchBase):algo.vSportNormal;
  const float selected=BmwWarmup::trafficSportKmh(slowOrJam,calculated);
  const auto result=bmwWarmup.observe(now,freshTemp && freshRpm && allowed,
      bmwObs.coolant.c,car.speed,car.rpmRaw>100U,selected);
  if(result==BmwWarmup::NORMAL){
    if(wasActive){bmwSportEntry.reset();bmwEvPrep.reset();speedDowntrend.reset();}
    return false;
  }
  bmwAdaptiveEv.cancel(); // WARMUP is not feedback for traffic adaptation.
  launchEvActive=false;launchThresholdPairActive=false;
  launchIceIntent.reset();normalIceIntent.reset();launchManeuver.reset();
  driverAcceleration.reset();bmwSportEntry.reset();bmwEvPrep.reset();
  bmwEvAfterReturn.reset();bmwEvConfirmation.reset();autoLinEvReturnConfirmed=false;
  speedDowntrend.reset();
  if(glideTrialState==GLIDE_EV_TRIAL)glideTrialState=GLIDE_IDLE;
  glideHistory.reset();evEconomyLatch=false;evEconomyNetEligible=false;evEconomyExitSinceMs=0;
  algo.vSport=bmwWarmup.sportKmh;
  algo.vEv=0.0f; // no moving EV return while WARMUP is active
  const String temperature=String(bmwObs.coolant.c,1)+" C / tinta 90 C";
  const String speedThreshold=String(bmwWarmup.sportKmh,1)+" km/h";
  if(result==BmwWarmup::HOLD_STOP){
    setRequest(REQUEST_SPORT,"WARMUP HOLD: ICE pornit la oprire; fara comanda; "+temperature);
  }else if(result==BmwWarmup::SPORT){
    // WARMUP still prefers an already-running ICE; if an unexecuted cold
    // launch SPORT has fallen below its selected threshold and ICE is
    // still off, do not retry it.
    if(car.rpmRaw<=100U && car.speed<bmwWarmup.sportKmh && !bmwSelectedSport(now))
      setRequest(REQUEST_EV,"WARMUP: SPORT netransmis/neconfirmat; sub "+speedThreshold+"; astept");
    else
      setRequest(REQUEST_SPORT,"WARMUP SPORT: "+temperature+"; prag "+speedThreshold,false,false,BmwModeIntent::WARMUP_SPORT);
  }else{
    setRequest(REQUEST_EV,"WARMUP EV START: pana la "+speedThreshold+"; "+temperature,false,false,BmwModeIntent::WARMUP_EV);
  }
  return true;
}
// Decision-only bridge to the already confirmed automatic LIN transaction.
// This executes on the main loop, never inside the UART/IRAM forwarding path.
// Ordinary hysteresis runs against the last stable BMW family, not a
// queued request. A qualified but unexecuted candidate may survive a gate
// ONLY while its original threshold is still met.
static bool bmwReconcileOrdinaryIntent(uint32_t now) {
  const BmwLinModeFeedback f=lin3FeedbackSnapshot();
  const bool fresh=f.fresh(now);
  const bool normal=bmwModeIntent.normal();
  const bool eligible=normal && bmwModeIntent.normalStillNeeded(
      car.speed,algo.vEv,algo.vSport,bmwEvMotion.rising);
  const uint8_t target=algo.request==REQUEST_SPORT?0x23:0x43;
  if(autoLinPending || lin08Verify.pending()){
    // TX / verification owns the physical transaction; no opposite command
    // while PID49 is being qualified. Expired intent only cancels future slots.
    if(eligible && f.run && (uint32_t)(now-f.lastMs)<=BmwLinModeFeedback::FRESH_MS &&
       (!autoLinPending || f.mode==lin08Verify.before || f.mode==lin08Verify.target))
      bmwModeIntent.qualified=true;
    else if(normal){bmwModeIntent.clear();bmwSportEntry.reset();bmwEvPrep.reset();}
    return true;
  }
  if(!fresh){
    // No reliable mode baseline: keep the display, never qualify an output.
    if(normal && !eligible){bmwModeIntent.clear();bmwSportEntry.reset();bmwEvPrep.reset();}
    if(!f.run || (uint32_t)(now-f.lastMs)>BmwLinModeFeedback::FRESH_MS){
      bmwModeIntent.clear();bmwSportEntry.reset();bmwEvPrep.reset();
    }
    return true;
  }
  if(f.mode!=target && eligible){
    bmwModeIntent.qualified=true;
    return true; // same candidate, with current threshold, not a fresh switch
  }
  const RequestedMode selected=f.mode==0x23?REQUEST_SPORT:REQUEST_EV;
  const bool lost=normal && f.mode!=target;
  if(lost || selected!=algo.request){
    // A real reversal or expired priority invalidates the old preparation.
    bmwSportEntry.reset();bmwEvPrep.reset();normalIceIntent.reset();
    if(lost && bmwModeIntent.kind==BmwModeIntent::LAUNCH_SPORT)
      launchThresholdPairActive=false;
    setRequest(selected,"LIN: reevaluare de la modul BMW confirmat");
  }else bmwModeIntent.clear();
  if(selected==REQUEST_EV){
    launchThresholdPairActive=false;bmwEvAfterReturn.reset();
    // Existing ECO handling: normalize the family to COMFORT when AUTO
    // remains enabled, unless the normal SPORT entry qualifies this cycle.
    if(f.mode==0x63)bmwModeIntent.select(BmwModeIntent::ECO_COMFORT);
  }
  return false;
}

static bool bmwSelectedSport(uint32_t now){
  const BmwLinModeFeedback f=lin3FeedbackSnapshot();
  return f.fresh(now) && f.mode==0x23;
}

// Resolve a verified COMFORT -> physical ICE stop or anticipatory SPORT.
// A transitional PID49 sample is NOT loss of automation authority.
static bool bmwHandleEvConfirmation(uint32_t now) {
  const BmwLinModeFeedback f=lin3FeedbackSnapshot();
  const bool rpmFresh=car.rpmValid && lastRpmOk && now-lastRpmOk<=FRESH_RPM_MS;
  const bool priorityEv=(algo.trafficState==TRAFFIC_JAM &&
      (car.speed<20.0f || (algo.thermalKnown && !algo.iceWarm && car.speed<30.0f))) ||
      glideTrialState==GLIDE_EV_TRIAL;
  const bool authority=autoLinEnabled && !autoLinSocGate.inhibited &&
      vehicleSession==SESSION_AWAKE && car.speedValid && car.odoValid &&
      car.socValid && car.soc>5.0f && !autoLinRecovery.active &&
      lin08PhysicalLast.data[2]==0 &&
      lin3BridgeFaults==autoLinBridgeFaultBaseline && lin08WatchdogTrips==autoLinWatchdogBaseline &&
      !otaPendingVerify && !otaUploadInProgress && !otaHandleOpen && !remoteOtaBusy &&
      !remoteLinResetPending && !otaRestartAtMs && !remoteLinInFlightActive && !lin08ManualActive &&
      !linTraceActive && !linTraceBuffered() && rpmFresh;
  if(!authority){
    bmwEvConfirmation.reset();autoLinEvReturnConfirmed=false;
    return false;
  }
  if(autoLinEvReturnConfirmed){
    if(!f.fresh(now))return true; // confirmation is consumed only with a valid observation
    autoLinEvReturnConfirmed=false;
    if(f.mode==0x23 && !priorityEv){
      launchEvActive=false;launchThresholdPairActive=false;
      launchIceIntent.reset();normalIceIntent.reset();launchManeuver.reset();
      driverAcceleration.reset();speedDowntrend.reset();bmwEvMotion.reset();bmwEvPrep.reset();
      bmwSportEntry.reset();bmwEvAfterReturn.arm();
      setRequest(REQUEST_SPORT,"SPORT: revenire anticipata confirmata PID49; temporizari resetate");
      return true;
    }
  }
  const auto previous=bmwEvConfirmation.state;
  if(previous==BmwEvConfirmation::IDLE)return false;
  const bool earlySportInFlight=autoLinPending && autoLinPendingMode==REQUEST_SPORT &&
      autoLinPendingWasEvReturn;
  const bool running=car.rpmRaw>100U && car.speed>STOP_ENTER_KMH;
  // A brief flat sample is not renewed EV eligibility when above V_EV.
  // Genuine deceleration or loss of the original reason revokes the candidate.
  const bool needed=running && !priorityEv && !bmwEvMotion.falling &&
      (bmwEvMotion.confirmed(now) ||
       (previous==BmwEvConfirmation::RETURN_SPORT &&
        (bmwEvMotion.rising || car.speed>algo.vEv)));
  if(earlySportInFlight){
    if(needed && f.run && (uint32_t)(now-f.lastMs)<=BmwLinModeFeedback::FRESH_MS)
      setRequest(REQUEST_SPORT,"SPORT: revenire anticipata; astept confirmare PID49",
                 false,false,BmwModeIntent::EARLY_SPORT);
    // If obsolete, leave qualification false. Executor stops remaining TX,
    // but waits for PID49 to establish the effect. Do not request COMFORT here.
    return true;
  }
  if(priorityEv || car.rpmRaw==0){
    bmwEvConfirmation.reset();return false;
  }
  if(!f.fresh(now))return true;
  if(f.mode!=0x43){bmwEvConfirmation.reset();return false;}
  bmwEvConfirmation.state=needed?BmwEvConfirmation::RETURN_SPORT:BmwEvConfirmation::WAIT_EV;
  bmwSportEntry.reset();bmwEvPrep.reset();normalIceIntent.reset();launchIceIntent.reset();
  if(needed){
    setRequest(REQUEST_SPORT,"SPORT: accelerare in ASTEPTARE_CONFIRM_EV; ICE inca pornit",
               false,false,BmwModeIntent::EARLY_SPORT);
  }else{
    setRequest(REQUEST_EV,"ASTEPTARE_CONFIRM_EV: COMFORT confirmat; astept RPM zero");
  }
  return true;
}

// Glide observations depend on the actual BMW mode, not the ownership
// of the previous automatic TX. A cancelled COMFORT (BMW_UNCHANGED) must
// not hide genuine SPORT. Keep all transaction and physical-priority gates.
uint8_t bmwModeConfirmedForGlide() {
  const BmwLinModeFeedback f=lin3FeedbackSnapshot();
  if(!autoLinEnabled || autoLinPending || lin08Verify.pending() ||
     lin08CommandActive || lin08PhysicalLast.data[2]!=0 || autoLinPostPress ||
     autoLinPhysicalHeld || autoLinRecovery.active || autoLinSocGate.inhibited ||
     remoteLinInFlightActive || lin08ManualActive || !f.fresh(millis()))return 0;
  return f.mode==0x23 || f.mode==0x43 ? f.mode : 0;
}
// Manual MQTT controls one action; synchronize only after fresh PID49 confirmation.
static void autoLinManualTxComplete(uint8_t mode) {
  if(!autoLinEnabled)return;
  if (mode == 0x63) {
    // One-shot remote ECO does not impersonate a physical button press.
    // The physical gesture latch is unaffected.
    autoLinKnown = false;
    autoLinSet("MANUAL_TX", "ECO MQTT confirmat; AUTO reevalueaza cererea curenta");
    return;
  }
  if (mode != 0x23 && mode != 0x43) return;
  // Explicit remote mode is one shot, never changes the gesture latch.
  autoLinResetMismatch();
  const RequestedMode sent = mode == 0x23 ? REQUEST_SPORT : REQUEST_EV;
  autoLinManualSent(sent);
  bmwBootSync.manualTx(); // explicit user command overrides startup observation
  launchThresholdPairActive = false;
  algo.request = sent; bmwModeIntent.clear();
  algo.normalEvHysteresis=algo.normalSportHysteresis=false;
  algo.reason = "Interventie MQTT confirmata PID49; AUTO reia evaluarea";
  bmwSportEntry.reset(); bmwEvPrep.reset();
  glideTrialState = GLIDE_IDLE;
  glideHistory.reset(); // old EV samples must not validate a fresh SPORT glide
  evEconomyLatch = false;
  evEconomyNetEligible = false;
  evEconomyExitSinceMs = 0;
}
#include "BMW_LogicTrace.h"

// ATM02 GPS at EVERY genuine stop, not periodically during driving.
// Each stop = CAN 0x1A1 zero for 2s; exactly ONE bounded read-only D0E1
// query per stop, even if the request fails or the car waits a long time.
// A nonzero speed frame re-arms on the following stop. No missing CAN or
// cached zero can initiate a diagnostic request. CAN60 / LIN override / OTA
// remain excluded. First boot GPS stays immutable; latest STOP fix updates.
static bool bmwRestartTwai(twai_mode_t mode) {
  twai_stop();
  twai_driver_uninstall();
  // Reinstate NORMAL after switching LISTEN_ONLY <-> NORMAL for ATM02 GPS.
  bmwCanTransceiverNormal();
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX,CAN_RX,mode);
  g.rx_queue_len = 64;
  g.tx_queue_len = mode == TWAI_MODE_NORMAL ? 8 : 0;
  const twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  const twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  return twai_driver_install(&g,&t,&filter)==ESP_OK && twai_start()==ESP_OK;
}

static void bmwTimeGpsTick() {
  const uint32_t now = millis();
  const bool freshZero = car.speedValid && car.speed == 0.0f &&
      lastSpeedOk != 0 &&
      (uint32_t)(now - lastSpeedOk) <= BMW_GPS_FRESH_ZERO_MS;
  const bool blocked = bmwTimeProbeBusy || lin2OverrideBusy ||
      linTraceActive || can10Active || remoteOtaBusy ||
      otaUploadInProgress || remoteInstallRequested || otaPendingVerify;
  DateTimeValue clockNow;
  const bool needClock=!getDateTime(clockNow) || !clockNow.valid;
  if (!bmwGpsStop.readyForQuery(now, freshZero, blocked, needClock)) return;

  // Mark this stop BEFORE touching the CAN driver. Failure never retries
  // continuously while the car remains at the same stop.
  const auto linTimingOp = bmwLinTimingOpBegin();
  bmwGpsStop.markQueried(now);
  bmwTimeProbeBusy = true;
  if (bmwTimeProbeAttempts < 255U) ++bmwTimeProbeAttempts;
  bmwStartGpsResult = 1;
  Serial.printf("ATM02 D0E1 request: stop #%lu, query #%lu (stationary >=2s)\n",
                (unsigned long)bmwGpsStop.stopsObserved,
                (unsigned long)bmwGpsStop.queries);
  BmwGpsDateTime parsed = {};
  bool ok = false;
  bool didOk = false;
  bool switchedNormal = bmwRestartTwai(TWAI_MODE_NORMAL);
  if (switchedNormal) {
    uint8_t response[80] = {}; uint8_t responseLen = 0;
    didOk = bmwReadDid(0x61,0x661,0xD0E1,response,responseLen,
                      sizeof(response),900);
    if (didOk) ok = bmwParseGpsD0E1(response,responseLen,parsed);
  }
  bool passive = bmwRestartTwai(TWAI_MODE_LISTEN_ONLY);
  if (!passive) Serial.println("WARNING: TWAI LISTEN_ONLY restore FAILED");
  bmwStartGpsResult = !passive ? 7 : !switchedNormal ? 2 :
                      !didOk ? 3 : !ok ? 4 :
                      !parsed.gpsFixPlausible ? 5 : 6;
  if (ok && passive) {
    if (parsed.gpsFixPlausible) {
      const uint32_t captured = millis();
      bmwLastStopGpsLatitude = parsed.latitudeDeg;
      bmwLastStopGpsLongitude = parsed.longitudeDeg;
      bmwLastStopGpsCapturedAtMs = captured;
      bmwLastStopGpsValid = true;
      ++bmwLastStopGpsSeq;
      Serial.printf("ATM02 STOP GPS #%lu lat=%.6f lon=%.6f\n",
                    (unsigned long)bmwLastStopGpsSeq,
                    bmwLastStopGpsLatitude, bmwLastStopGpsLongitude);
      if (!bmwStartGpsValid) {
        bmwStartGpsLatitude = parsed.latitudeDeg;
        bmwStartGpsLongitude = parsed.longitudeDeg;
        bmwStartGpsCapturedAtMs = captured;
        bmwStartGpsValid = true;
        Serial.printf("ATM02 START GPS lat=%.6f lon=%.6f (boot snapshot)\n",
                      bmwStartGpsLatitude, bmwStartGpsLongitude);
      }
    }
    // ATM02 D0E1 date/time fields are UTC (confirmed for this vehicle).
    // makeLocalEpoch() is raw civil-date arithmetic: no TZ conversion is
    // applied here. Timezone conversion happens once in getDateTime().
    const time_t utc = (time_t)makeLocalEpoch(parsed.year,parsed.month,
              parsed.day,parsed.hour,parsed.minute,parsed.second);
    if (clockEpochPlausible(utc)) {
      bmwRtcUtc = utc;
      bmwRtcSetMs = millis();
      if (parsed.gpsFixPlausible) {
        bmwGpsUtc = utc;
        bmwGpsSetMs = bmwRtcSetMs;
      }
      const time_t systemUtc = time(nullptr);
      if (clockEpochPlausible(systemUtc) &&
          fabs(difftime(utc,systemUtc)) > 120.0) {
        Serial.printf("ATM02 UTC vs NTP differ by %.0f s; NTP keeps priority\n",
                      fabs(difftime(utc,systemUtc)));
      }
      Serial.printf("ATM02 D0E1 UTC: %04u-%02u-%02u %02u:%02u:%02u GPS=%u\n",
                    parsed.year,parsed.month,parsed.day,parsed.hour,
                    parsed.minute,parsed.second,
                    parsed.gpsFixPlausible ? 1U : 0U);
    }
  }
  bmwTimeProbeBusy = false;
  bmwLinTimingOpEnd(BmwLinTiming::OP_GPS,linTimingOp);
}


String fnum(float x, uint8_t dec = 1) {
  if (isnan(x)) return "—";
  return String(x, (unsigned int)dec);
}

String fnumIf(bool valid, float x, uint8_t dec = 1) {
  if (!valid) return "—";
  return fnum(x, dec);
}

String jsonEscape(const String &s) {
  String o;
  o.reserve(s.length() + 16);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if (c == '\n') o += "\\n";
    else o += c;
  }
  return o;
}

void handleApi() {
  refreshOtaRunningState();

  DateTimeValue dt;
  getDateTime(dt);

  int32_t nowServiceDay =
      dt.valid ? serviceDayKey(dt) : INT32_MIN;

  String dayStatus =
      (dt.valid &&
       lastCycleServiceDay != INT32_MIN &&
       lastCycleServiceDay == nowServiceDay)
        ? "RESETAT AZI"
        : "NE-RESETAT";

  String j = "{";

  j += "\"datetime\":\"" + dateTimeText(dt) + "\",";
  j += "\"timesource\":\"" +
       String(bmwClockSource) +
       "\",";
  j += "\"session\":\"" + vehicleSessionName() + "\",";
  j += "\"sessionpause\":\"" + String(lastSessionPauseSec / 60UL) + "\",";
  j += "\"daystatus\":\"" + dayStatus + "\",";
  j += "\"timeprobe\":\"" + jsonEscape(timeProbeStatus) + "\",";

  j += "\"ecopro\":\"" +
       String(ecoOverrideLatch ? "DA" : "NU") + "\",";
  j += "\"ecoproTop\":\"" +
       String(ecoOverrideLatch ? "DA" : "NU") + "\",";
  j += "\"ecoprosource\":\"" + jsonEscape(ecoProSource) + "\",";
  j += "\"driverbutton\":\"" +
       String(driverButtonName(lastDriverButton)) + "\",";
  j += "\"driverinputsource\":\"" + jsonEscape(driverInputSource) + "\",";
  j += "\"panelcached\":\"" +
       String(driverButtonName(panelCachedForNextMaster)) + "\",";
  j += "\"masterresponse\":\"" +
       String(driverButtonName(masterResponseNow)) + "\",";
  j += "\"controlgate\":\"" + jsonEscape(controlGateStatus) + "\",";
  j += "\"linintent\":\"" +
       String(driverButtonName(requestedModeToButton(algo.request))) + "\",";
  j += "\"linstatus\":\"" + jsonEscape(linControlStatus) + "\",";
  j += "\"linpolls\":\"" + String(linLogicalPollCount) + "\",";
  j += "\"linpins\":\"CAR RX18/TX19 | BUTTON RX20/TX21\",";

  j += "\"mode\":\"" + modeName() + "\",";
  j += "\"phase\":\"" + phaseName() + "\",";
  j += "\"request\":\"" + requestName() + "\",";
  j += "\"reason\":\"" + jsonEscape(algo.reason) + "\",";

  j += "\"speed\":\"" + fnumIf(car.speedValid, car.speed, 0) + "\",";
  j += "\"speedage\":\"" +
       String(lastSpeedOk == 0 ? 999999UL : (millis() - lastSpeedOk)) + "\",";
  j += "\"rpm\":\"" + fnumIf(car.rpmValid, car.rpm, 0) + "\",";
  // Passive candidate for validating high-speed low-load/downhill episodes.
  const uint32_t obsNow=millis();
  j += "\"pedal_candidate_pct\":" +
       String(lastPedalOk && (uint32_t)(obsNow-lastPedalOk)<=FRESH_PEDAL_MS &&
              isfinite(car.acceleratorPedalCandidatePct)
         ? String(car.acceleratorPedalCandidatePct,2) : String("null")) + ",";
  j += "\"engine_torque_candidate_nm\":" +
       String(lastEngineTorqueOk && (uint32_t)(obsNow-lastEngineTorqueOk)<=FRESH_GEARBOX_TORQUE_MS &&
              isfinite(car.engineTorqueCandidateNm)
         ? String(car.engineTorqueCandidateNm,1) : String("null")) + ",";
  j += "\"gearbox_torque_nm\":" +
       String(lastGearboxTorqueOk != 0 &&
              (uint32_t)(millis()-lastGearboxTorqueOk) <= FRESH_GEARBOX_TORQUE_MS &&
              isfinite(car.gearboxTorqueNm) ? String(car.gearboxTorqueNm,1) : String("null")) + ",";
  j += "\"soc\":\"" + fnumIf(car.socValid, car.soc, 1) + "\",";
  j += "\"socinternal\":\"—\",";
  j += "\"odo\":\"" + fnumIf(car.odoValid, car.odo, 0) + "\",";
  j += "\"finedist\":\"" + fnum(car.fineDistanceKm, 2) + "\",";

  j += "\"hvcurrent\":\"" + fnumIf(car.hvValid, car.hvCurrentA, 1) + "\",";
  j += "\"hvvoltage\":\"" + fnumIf(car.hvValid, car.hvVoltageV, 1) + "\",";
  j += "\"hvpower\":\"" + fnumIf(car.hvValid, car.hvPowerKw, 1) + "\",";
  j += "\"hvdis10\":\"" + fnum(algo.hvDischargeAvg10, 1) + "\",";
  j += "\"hvnet5\":\"" + fnum(algo.hvNetAvg5, 1) + "\",";
  j += "\"hvhigh10\":\"" + fnum(algo.hvHighDrawSec10, 1) + "\",";
  BmwShadowWindow sw;
  const bool shadowOk=bmwShadowMonitor.window(obsNow,
      algo.request==REQUEST_SPORT?GLIDE_SPORT_OBSERVE_MS:7000UL,sw);
  const bool shadowRelevant=shadowOk && (algo.request==REQUEST_SPORT?sw.allSportIce:sw.allIceOff);
  j += "\"shadow_hv_gross_kwh100\":" + (shadowRelevant?String(sw.grossKwh100,2):String("null")) + ",";
  j += "\"shadow_hv_regen_kwh100\":" + (shadowRelevant?String(sw.regenKwh100,2):String("null")) + ",";
  j += "\"shadow_hv_net_kwh100\":" + (shadowRelevant?String(sw.netKwh100,2):String("null")) + ",";
  j += "\"shadow_net_only_enter\":" + String(shadowRelevant && sw.allIceOff &&
      sw.grossKwh100>EV_ECONOMY_ENTER_KWH100 && sw.netKwh100<=EV_ECONOMY_ENTER_KWH100?"true":"false") + ",";

  j += "\"oil\":\"—\",";
  j += "\"coolant\":\"—\",";
  j += "\"ambient\":\"—\",";
  // Ambient affects both the EV START and ordinary SPORT speed limits;
  // it does not invent an SOC measurement.
  j += "\"obs_ambient_c\":" + bmwObsJsonTemp(bmwObs.ambient,obsNow) + ",";
  j += "\"obs_coolant_c\":" + bmwObsJsonTemp(bmwObs.coolant,obsNow) + ",";
  j += "\"obs_oil_c\":" + bmwObsJsonTemp(bmwObs.oil,obsNow) + ",";
  j += "\"obs_ambient_raw\":" + bmwObsJsonRaw(bmwObs.ambient,obsNow) + ",";
  j += "\"obs_coolant_raw\":" + bmwObsJsonRaw(bmwObs.coolant,obsNow) + ",";
  j += "\"obs_oil_raw\":" + bmwObsJsonRaw(bmwObs.oil,obsNow) + ",";
  j += "\"obs_fuel_raw\":" + bmwObsJsonFuelRaw(obsNow) + ",";
  j += "\"obs_fuel_lph_10s\":" + bmwObsJsonFuelRate(obsNow) + ",";
  j += "\"obs_fuel_ml_boot\":" + String((double)bmwObs.fuelTotalUl / 1000.0,2) + ",";
  j += "\"obs_fuel_anomalies\":" + String(bmwObs.fuelAnomalies) + ",";
  j += "\"obs_fuel_missing\":" + String(bmwObs.fuelGaps) + ",";
  // Numeric daily totals. The average is null until paired distance exists.
  j += "\"fuel_day_active\":" + String(bmwDailyFuel.active?"true":"false") + ",";
  j += "\"fuel_day_l\":" + String(bmwDailyFuel.liters(),4) + ",";
  j += "\"fuel_day_km\":" + String(bmwDailyFuel.km(),3) + ",";
  // Compute daily average over the continuous odometer-corrected D_cycle.
  // Keep the fine-counter-only fuel_day_km for diagnostic comparison.
  const float avgFuel=bmwDailyFuel.lPer100km(algo.dCycle);
  j += "\"fuel_day_l100\":" + (isfinite(avgFuel)?String(avgFuel,3):String("null")) + ",";
  const BmwDailyRecord dayNow = bmwDayStats.snapshot(algo.dCycle,bmwDailyFuel.fuelUl);
  const float movingAvg = dayNow.movingAvgKmh();
  j += "\"day_key\":" + String(bmwDayStats.currentKey) + ",";
  j += "\"day_moving_s\":" + String(bmwDayStats.movingMs/1000UL) + ",";
  j += "\"day_avg_moving_kmh\":" +
       (isfinite(movingAvg)?String(movingAvg,2):String("null")) + ",";
  j += "\"day_stats_partial\":" +
       String((bmwDayStats.flags&BMW_STATS_PARTIAL)?"true":"false") + ",";
  j += "\"day_stats_gaps\":" +
       String((bmwDayStats.flags&BMW_STATS_CAN_GAPS)?"true":"false") + ",";
  j += "\"day_hv_out_kwh\":" + String(dayNow.hvDrawKwh,4) + ",";
  j += "\"day_hv_in_drive_kwh\":" + String(dayNow.hvChargeDriveKwh,4) + ",";
  j += "\"day_hv_recovery_kwh\":" + String(dayNow.hvRecoveryKwh,4) + ",";
  j += "\"day_hv_ice_charge_kwh\":" + String(dayNow.hvIceChargeKwh,4) + ",";
  j += "\"day_hv_unknown_kwh\":" + String(dayNow.hvUnknownKwh,4) + ",";
  j += "\"day_hv_draw_moving_kwh\":" + String(dayNow.hvDrawMovingKwh,4) + ",";
  j += "\"day_ev_iceoff_km\":" + String(bmwEvDistance.km(),4) + ",";
  j += "\"day_ev_classified_km\":" + String(bmwEvDistance.classifiedKm(),4) + ",";
  j += "\"day_ev_unknown_km\":" + String(bmwEvDistance.unknownKm(),4) + ",";
  j += "\"day_ev_iceoff_partial\":" + String(bmwEvDistance.incomplete(algo.dCycle)?"true":"false") + ",";
  j += "\"day_hv_draw_stopped_kwh\":" + String(dayNow.hvDrawStoppedKwh,4) + ",";
  j += "\"day_hv_draw_unknown_kwh\":" + String(dayNow.hvDrawUnknownKwh,4) + ",";
  j += "\"day_hv_gross_kwh_100\":" + (isfinite(dayNow.electricGrossKwh100())?String(dayNow.electricGrossKwh100(),2):String("null")) + ",";
  j += "\"day_temp_mean_c\":" + (isfinite(dayNow.ambientMeanC)?String(dayNow.ambientMeanC,2):String("null")) + ",";
  j += "\"day_temp_observed_s\":" + String(dayNow.ambientObservedMs/1000UL) + ",";
  j += "\"day_draw_split_partial\":" + String((bmwDayStats.flags&BMW_STATS_DRAW_PARTIAL)?"true":"false") + ",";
  j += "\"day_temp_partial\":" + String((bmwDayStats.flags&BMW_STATS_TEMP_PARTIAL)?"true":"false") + ",";
  j += "\"day_charge_split_partial\":" + String((bmwDayStats.flags&BMW_STATS_CLASS_PARTIAL)?"true":"false") + ",";
  j += "\"day_energy_partial\":" + String((bmwDayStats.flags&BMW_STATS_ENERGY_PARTIAL)?"true":"false") + ",";
  j += "\"day_hv_gaps\":" + String((bmwDayStats.flags&BMW_STATS_HV_GAPS)?"true":"false") + ",";
  j += "\"day_archive_count\":" + String(bmwDayStats.archivedCount()) + ",";
  j += "\"day_archive_full\":" + String(bmwDayStats.full()?"true":"false") + ",";

  j += "\"dcycle\":\"" + fnum(algo.dCycle, 1) + "\",";
  j += "\"dtarget\":\"" + fnum(algo.effectiveSocReferenceKm, 1) + "\",";
  j += "\"dtarget_real\":\"" + fnum(bmwAdaptiveDay.active(lastCycleServiceDay)?bmwAdaptiveDay.budgetKm:algo.dTarget, 1) + "\",";
  j += "\"dayplan_active\":" + String(bmwAdaptiveDay.active(lastCycleServiceDay)?"true":"false") + ",";
  j += "\"dayplan_zone\":" + String((unsigned)bmwAdaptiveDay.zone) + ",";
  j += "\"dayplan_base_km\":" + String(bmwAdaptiveDay.baseKm,2) + ",";
  j += "\"dayplan_budget_km\":" + String(bmwAdaptiveDay.budgetKm,2) + ",";
  j += "\"dayplan_history_count\":" + String((unsigned)bmwAdaptiveDay.count) + ",";
  j += "\"dayplan_charge_points\":" + String(bmwAdaptiveDay.chargePoints,1) + ",";
  j += "\"dayplan_wait_charge\":" + String(bmwPlanCanWake.pending?"true":"false") + ",";
  j += "\"boot_observing\":" + String(bmwBootSync.pending ? "true" : "false") + ",";
  j += "\"boot_lin_hold\":" + String(bmwBootSync.holdObserved ? "true" : "false") + ",";
  j += "\"soctarget\":\"" + fnum(algo.socTarget, 1) + "\",";
  j += "\"esoc\":\"" + fnum(algo.eSoc, 1) + "\",";
  j += "\"csoc\":\"" + fnum(algo.cSoc, 1) + "\",";
  j += "\"propdemand\":\"" + fnum(algo.propulsionDemand * 100.0f, 1) + "\",";
  j += "\"cdemand\":\"" + fnum(algo.cDemand, 1) + "\",";
  j += "\"vsportbase\":\"" + fnum(algo.vSportBase, 1) + "\",";

  j += "\"vsport\":\"" + fnum(algo.vSport, 1) + "\",";
  j += "\"vsportnormal\":\"" + fnum(algo.vSportNormal, 1) + "\",";
  j += "\"vsportactive\":\"" +
       fnum(launchEvActive ? launchReleaseKmh : algo.vSport, 1) + "\",";
  j += "\"vsportcontext\":\"" +
       String(launchEvActive ? "EV START" :
              (launchThresholdPairActive && algo.request == REQUEST_SPORT
                 ? "PERECHE DEMARAJ" : "NORMAL")) + "\",";
  j += "\"vev\":\"" + fnum(algo.vEv, 1) + "\",";

  j += "\"vavg\":\"" + fnum(algo.vAvg180, 1) + "\",";
  j += "\"vmoving\":\"" + fnum(algo.vMoving180, 1) + "\",";
  j += "\"launch\":\"" + String(launchEvActive ? "ACTIVE" : "OFF") + "\",";
  j += "\"p20\":\"" + fnum(algo.p20 * 100.0f, 0) + "\",";
  j += "\"p3\":\"" + fnum(algo.p3 * 100.0f, 0) + "\",";
  j += "\"nstops\":\"" + String(algo.nStop) + "\",";
  j += "\"stopsec\":\"" + String(currentStationarySec) + "\",";
  j += "\"varv\":\"" + fnum(algo.varV, 1) + "\",";
  j += "\"jam\":\"" + fnum(algo.jamScore, 2) + "\",";
  j += "\"trafficstate\":\"" + trafficStateName() + "\",";
  j += "\"ctraffic\":\"" + fnum(algo.cTraffic, 1) + "\",";

  j += "\"iceon\":\"" + String(!car.rpmValid ? "UNKNOWN" : (car.rpmRaw > 100U ? "ON" : "OFF")) + "\",";
  j += "\"icewarm\":\"" +
       String(!algo.thermalKnown ? "UNKNOWN" :
              (algo.iceWarm ? "WARM" : "COLD")) + "\",";

  j += "\"glidestate\":\"" + glideStateName() + "\",";
  j += "\"glidestatus\":\"" + jsonEscape(glideStatus) + "\",";

  const esp_partition_t* runningPart = esp_ota_get_running_partition();
  const esp_partition_t* bootPart = esp_ota_get_boot_partition();

  j += "\"energy_wallet_valid\":" + String(bmwWalletPlan.valid?"true":"false") + ",";
  j += "\"energy_wallet_available_kwh\":" +
       (isfinite(bmwWalletPlan.availableKwh)?String(bmwWalletPlan.availableKwh,3):String("null")) + ",";
  j += "\"energy_wallet_ev_kwh_km\":" +
       (isfinite(bmwWalletPlan.evKwhPerKm)?String(bmwWalletPlan.evKwhPerKm,3):String("null")) + ",";
  j += "\"energy_wallet_ev_km_max\":" +
       (isfinite(bmwWalletPlan.evKmUpperBound)?String(bmwWalletPlan.evKmUpperBound,2):String("null")) + ",";
  j += "\"energy_wallet_ev_fraction\":" +
       (isfinite(bmwWalletPlan.requestedDistanceFraction)?String(bmwWalletPlan.requestedDistanceFraction,3):String("null")) + ",";
  j += "\"energy_wallet_speed_cap\":" +
       (isfinite(bmwWalletPlan.ordinarySportCapKmh)?String(bmwWalletPlan.ordinarySportCapKmh,1):String("null")) + ",";
  j += "\"energy_wallet_traffic_floor_frac\":" +
       (isfinite(bmwWalletPlan.trafficDistanceAtFloor)?String(bmwWalletPlan.trafficDistanceAtFloor,3):String("null")) + ",";
  j += "\"energy_wallet_under_floor\":" + String(bmwWalletPlan.valid && bmwWalletPlan.undersuppliedAtFloor ? "true" : "false") + ",";
  j += "\"adaptive_ev_level\":" + String(bmwAdaptiveEv.caution) + ",";
  j += "\"adaptive_sport_level\":" + String(bmwAdaptiveEv.sportCaution) + ",";
  j += "\"adaptive_sport_early\":" + String(bmwAdaptiveEv.earlySport) + ",";
  j += "\"adaptive_sport_useful\":" + String(bmwAdaptiveEv.usefulSport) + ",";
  j += "\"warmup_active\":" + String(bmwWarmup.active?"true":"false") + ",";
  j += "\"adaptive_ev_extra_ms\":" + String(bmwAdaptiveEv.extraConfirmMs()) + ",";
  j += "\"adaptive_ev_early\":" + String(bmwAdaptiveEv.earlyReversals) + ",";
  j += "\"adaptive_ev_useful\":" + String(bmwAdaptiveEv.usefulEv) + ",";
  j += "\"mode_intent\":\"" + String(BmwModeIntent::name(bmwModeIntent.kind)) + "\",";
  j += "\"intent_qualified\":" + String(bmwModeIntent.qualified?"true":"false") + ",";
  j += "\"auto_attempts\":" + String(autoLinMismatchAttempts) + ",";
  j += "\"auto_enabled\":" + String(autoLinEnabled ? "true" : "false") + ",";
  j += "\"auto_state\":\"" + jsonEscape(String(autoLinState)) + "\",";
  j += "\"auto_note\":\"" + jsonEscape(String(autoLinNote)) + "\",";
  j += "\"auto_desired\":\"" + String(algo.request == REQUEST_SPORT ? "SPORT" : "COMFORT") + "\",";
  const BmwLinModeFeedback modeFeedback=lin3FeedbackSnapshot();
  j += "\"car_mode\":" + String(modeFeedback.mode) + ",";
  j += "\"car_mode_fresh\":" + String(modeFeedback.fresh(millis())?"true":"false") + ",";
  j += "\"lin_verify\":\"" + String(BmwLinModeVerify::name(lin08Verify.result)) + "\",";
  j += "\"auto_transmitted\":" + String(autoLinTransmitted) + ",";
  j += "\"auto_failures\":" + String(autoLinFailures) + ",";
  j += "\"auto_recoveries\":" + String(autoLinRecovery.faultCount) + ",";
  j += "\"auto_recovery_active\":" + String(autoLinRecovery.active ? "true" : "false") + ",";
  j += "\"lin_watchdog_stage\":" + String(lin08WatchdogStage) + ",";
  j += "\"lin_watchdog_gate_us\":" + String(lin08WatchdogGateAgeUs) + ",";
  j += "\"driver_d2\":" + String(lin08PhysicalLast.data[2]) + ",";
  j += "\"driver_target\":" + String(autoLinGesture.nextMode()) + ",";
  j += "\"driver_press_frames\":" + String(lin08PhysicalPressSerial) + ",";
  j += "\"driver_pause_ms\":" + String(autoLinGesture.remainingMs((uint32_t)esp_timer_get_time())) + ",";
  j += "\"driver_handoff_state\":" + String((unsigned)autoLinGesture.stage) + ",";
  j += "\"auto_eco_latch\":" + String("false") + ",";
  j += "\"driver_gesture_v1\":[" + String((unsigned)autoLinGesture.stage) + "," + String(autoLinGesture.remainingMs((uint32_t)esp_timer_get_time())) + "," + String(autoLinGesture.completed) + "],";
  j += "\"fwversion\":\"" + String(FW_VERSION) + "\",";
  j += "\"otawindow\":" + String(otaWindowOpen() ? "true" : "false") + ",";
  j += "\"otaseconds\":" + String(otaWindowRemainingSec()) + ",";
  j += "\"otapending\":" + String(otaPendingVerify ? "true" : "false") + ",";
  j += "\"otastate\":\"" + otaStateName(otaRunningState) + "\",";
  j += "\"otarollback\":" + String(otaRollbackBuildEnabled() ? "true" : "false") + ",";
  j += "\"otarunning\":\"" + otaPartitionLabel(runningPart) + "\",";
  j += "\"otaboot\":\"" + otaPartitionLabel(bootPart) + "\",";
  j += "\"netstate\":\"" + String(netStateName()) + "\",";
  j += "\"netconfigured\":" + String(netCredentialsReady() ? "true" : "false") + ",";
  j += "\"netmqtt\":" + String(netMqttConnected ? "true" : "false") + ",";
  j += "\"nettx\":" + String((unsigned long)netSentCount) + ",";
  j += "\"netip\":\"" + WiFi.localIP().toString() + "\",";
  j += "\"ledstatus\":\"" + String(bmwLedStatusName()) + "\",";
  j += "\"otakeyid\":\"698d3e660ce266c6\"";

  j += "}";

  server.send(200, "application/json", j);
}

void handleModeUrban() {
  setUserMode(MODE_URBAN);
  server.send(200, "text/plain", "AUTO CONTINUU");
}

void handleModeLong() {
  setUserMode(MODE_URBAN);
  server.send(200, "text/plain", "AUTO CONTINUU");
}

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="ro">
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta charset="utf-8">
<title>Controler BMW530e</title>
<style>
  body{font-family:Arial,sans-serif;background:#111;color:#eee;margin:0;padding:14px}
  .wrap{max-width:760px;margin:auto}
  .topbar{display:flex;align-items:flex-start;justify-content:space-between;gap:12px;margin-bottom:10px}
  h1{font-size:22px;margin:0}
  .brand-right{display:flex;flex-direction:column;align-items:center;min-width:150px}
  .bmw-logo{width:52px;height:52px;flex:0 0 52px;filter:drop-shadow(0 1px 2px rgba(0,0,0,.55))}
  .clock{font-size:12px;font-weight:700;margin-top:4px;text-align:center}
  .clocksrc{font-size:9px;color:#aaa;text-align:center;margin-top:2px}
  .badge{display:inline-block;padding:8px 12px;border-radius:10px;background:#2b2b2b;margin:4px 4px 10px 0}
  .big{font-size:28px;font-weight:700;padding:18px;border-radius:12px;background:#222;margin:10px 0}
  button{font-size:18px;padding:14px 18px;margin:4px;border:0;border-radius:10px}
  .grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
  .card{background:#1d1d1d;border-radius:10px;padding:10px}
  .k{color:#aaa;font-size:12px}
  .v{font-size:20px;font-weight:700;margin-top:4px}
  .reason{background:#252525;border-radius:10px;padding:14px;margin-top:10px;font-size:17px;line-height:1.35}
  .ota{background:#1d1d1d;border-radius:12px;padding:14px;margin:10px 0;line-height:1.45}
  .ota input{max-width:100%;font-size:16px;margin:8px 0}
  .ota .small{font-size:12px;color:#bbb;margin-top:6px}
  .ota .msg{margin-top:8px;font-size:14px;white-space:pre-wrap}
  .warn{font-size:12px;color:#bbb;margin-top:12px}
</style>
</head>
<body>
<div class="wrap">
  <div class="topbar">
    <h1>Controler BMW530e</h1>

    <div class="brand-right">
      <!-- Siglă vectorială inclusă direct în firmware: funcționează fără Internet. -->
      <svg class="bmw-logo" viewBox="0 0 100 100" role="img" aria-label="BMW">
        <circle cx="50" cy="50" r="48" fill="#0b0b0b" stroke="#d7d7d7" stroke-width="3"/>
        <circle cx="50" cy="55" r="29" fill="#f4f4f4" stroke="#d7d7d7" stroke-width="1.5"/>
        <path d="M50 55 L50 26 A29 29 0 0 1 79 55 Z" fill="#f4f4f4"/>
        <path d="M50 55 L79 55 A29 29 0 0 1 50 84 Z" fill="#1384c8"/>
        <path d="M50 55 L50 84 A29 29 0 0 1 21 55 Z" fill="#f4f4f4"/>
        <path d="M50 55 L21 55 A29 29 0 0 1 50 26 Z" fill="#1384c8"/>
        <circle cx="50" cy="55" r="29" fill="none" stroke="#bfc3c7" stroke-width="1.4"/>
        <text x="50" y="21" text-anchor="middle"
              font-family="Arial,Helvetica,sans-serif"
              font-size="16" font-weight="700" letter-spacing="4"
              fill="#f4f4f4">BMW</text>
      </svg>
      <div class="clock" id="datetime">—</div>
      <div class="clocksrc" id="timesource">—</div>
      <div class="clocksrc">ECO PRO override: <b id="ecoproTop">—</b></div>
    </div>
  </div>


  <div>
    <span class="badge">STRATEGIE: <b id="mode">—</b></span>
    <span class="badge">PHASE: <b id="phase">—</b></span>
    <span class="badge">TRAFIC: <b id="trafficstate">—</b></span>
    <span class="badge">EV START: <b id="launch">—</b></span>
    <span class="badge">SESIUNE: <b id="session">—</b></span>
  </div>

  <div class="big" id="request">—</div>

  <div class="reason">
    <div class="k">MOTIV DECIZIE</div>
    <div id="reason">—</div>
  </div>

  <div class="grid" style="margin-top:10px">
    <div class="card"><div class="k">Viteză</div><div class="v"><span id="speed">—</span> km/h</div><div class="k">age: <span id="speedage">—</span> ms</div></div>
    <div class="card"><div class="k">RPM</div><div class="v" id="rpm">—</div></div>

    <div class="card"><div class="k">SOC bord BMW</div><div class="v"><span id="soc">—</span> %</div></div>
    <div class="card"><div class="k">SOC intern SME</div><div class="v" id="socinternal">—</div></div>

    <div class="card"><div class="k">ODO 0x330 (km intregi)</div><div class="v"><span id="odo">—</span> km</div></div>
    <div class="card"><div class="k">D_cycle: 0x2BB + corectie 0x330</div><div class="v"><span id="dcycle">—</span> km</div></div>
    <div class="card"><div class="k">Viteză medie zilnică ÎN MIȘCARE</div><div class="v"><span id="day_avg_moving_kmh">—</span> km/h</div><div class="k">Nu include semafoare / staționare</div></div>
    <div class="card"><div class="k">Energie HV extrasă azi</div><div class="v"><span id="day_hv_out_kwh">—</span> kWh</div><div class="k">Descărcare baterie HV; inclusiv consumatori la staționare dacă mașina e trează</div></div>
    <div class="card"><div class="k">Energie intrată HV în mers (total)</div><div class="v"><span id="day_hv_in_drive_kwh">—</span> kWh</div><div class="k">Fără priză; include energia încă neclasificată</div></div>
    <div class="card"><div class="k">Recuperare estimată azi</div><div class="v"><span id="day_hv_recovery_kwh">—</span> kWh</div><div class="k">ICE oprit sau decelerare cu ICE pornit</div></div>
    <div class="card"><div class="k">Încărcare estimată din ICE</div><div class="v"><span id="day_hv_ice_charge_kwh">—</span> kWh</div><div class="k">ICE pornit, fără decelerare · estimare</div></div>
    <div class="card"><div class="k">Ore efective de mișcare ale ciclului</div><div class="v"><span id="movinghours">—</span> h</div><div class="k">Arhivă locală: <span id="day_archive_count">—</span>/45 zile · <a href="/daily.csv" download>Descarcă CSV</a></div></div>

    <div class="card"><div class="k">0x2BB de la boot</div><div class="v"><span id="finedist">—</span> km</div></div>
    <div class="card"><div class="k">Curent HV</div><div class="v"><span id="hvcurrent">—</span> A</div></div>

    <div class="card"><div class="k">Tensiune HV</div><div class="v"><span id="hvvoltage">—</span> V</div></div>
    <div class="card"><div class="k">Putere HV (+desc / -regen)</div><div class="v"><span id="hvpower">—</span> kW</div></div>

    <div class="card"><div class="k">Aer exterior (CAN, candidat)</div><div class="v"><span id="obs_ambient_c">—</span> °C</div></div>
    <div class="card"><div class="k">Apă ICE (CAN, candidat)</div><div class="v"><span id="obs_coolant_c">—</span> °C</div></div>
    <div class="card"><div class="k">Ulei ICE (CAN, candidat)</div><div class="v"><span id="obs_oil_c">—</span> °C</div></div>
    <div class="card"><div class="k">Benzină, medie mobilă 10s (estimat)</div><div class="v"><span id="obs_fuel_lph_10s">—</span> l/h</div></div>
    <div class="card"><div class="k">Benzină estimată azi, de la prima măsurare</div><div class="v"><span id="fuel_day_l">—</span> L</div></div>
    <div class="card"><div class="k">Consum mediu azi (L / D_cycle, EV + ICE)</div><div class="v"><span id="fuel_day_l100">—</span> L/100 km</div></div>
    <div class="card"><div class="k">Km 0x2BB efectiv validați (diagnostic)</div><div class="v"><span id="fuel_day_km">—</span> km</div></div>
    <div class="card"><div class="k">Benzină estimată de la boot</div><div class="v"><span id="obs_fuel_ml_boot">—</span> ml</div></div>
    <div class="card"><div class="k">Anomalii / pauze contor benzină</div><div class="v"><span id="obs_fuel_anomalies">—</span> / <span id="obs_fuel_missing">—</span></div></div>

    <div class="card"><div class="k">Descărcare medie 10s</div><div class="v"><span id="hvdis10">—</span> kW</div></div>
    <div class="card"><div class="k">Putere netă medie 5s</div><div class="v"><span id="hvnet5">—</span> kW</div></div>

    <div class="card"><div class="k">Timp &gt;3 kW / 10s</div><div class="v"><span id="hvhigh10">—</span> s</div></div>

    <div class="card"><div class="k">Tinta SOC curenta D_ref (nu limita)</div><div class="v"><span id="dtarget">—</span> km</div></div>
    <div class="card"><div class="k">Ciclu zilnic</div><div class="v" id="daystatus">—</div></div>

    <div class="card"><div class="k">Pauza ultimei sesiuni</div><div class="v"><span id="sessionpause">—</span> min</div></div>
    <div class="card"><div class="k">SOC target</div><div class="v"><span id="soctarget">—</span> %</div></div>

    <div class="card"><div class="k">E_SOC</div><div class="v"><span id="esoc">—</span> %</div></div>
    <div class="card"><div class="k">C_SOC</div><div class="v"><span id="csoc">—</span> km/h</div></div>

    <div class="card"><div class="k">C_trafic</div><div class="v"><span id="ctraffic">—</span> km/h</div></div>
    <div class="card"><div class="k">Cerere propulsie</div><div class="v"><span id="propdemand">—</span> %</div></div>

    <div class="card"><div class="k">C_demand</div><div class="v"><span id="cdemand">—</span> km/h</div></div>
    <div class="card"><div class="k">V_SPORT bază</div><div class="v"><span id="vsportbase">—</span> km/h</div></div>

    <div class="card"><div class="k">Prag SPORT activ (<span id="vsportcontext">—</span>)</div><div class="v"><span id="vsportactive">—</span> km/h</div></div>
    <div class="card"><div class="k">V_SPORT normal (informativ în EV START)</div><div class="v"><span id="vsportnormal">—</span> km/h</div></div>
    <div class="card"><div class="k">V_SPORT calcul folosit</div><div class="v"><span id="vsport">—</span> km/h</div></div>
    <div class="card"><div class="k">V_EV</div><div class="v"><span id="vev">—</span> km/h</div></div>
    <div class="card"><div class="k">Vavg180 (cu opriri)</div><div class="v"><span id="vavg">—</span> km/h</div></div>

    <div class="card"><div class="k">Vmoving180 (doar în mișcare)</div><div class="v"><span id="vmoving">—</span> km/h</div></div>
    <div class="card"><div class="k">JamScore (90s)</div><div class="v" id="jam">—</div></div>
    <div class="card"><div class="k">P20 mișcare (&lt;20)</div><div class="v"><span id="p20">—</span> %</div></div>

    <div class="card"><div class="k">Creep mișcare (0.5–3)</div><div class="v"><span id="p3">—</span> %</div></div>
    <div class="card"><div class="k">Stopuri / 90s</div><div class="v" id="nstops">—</div></div>

    <div class="card"><div class="k">Staționare curentă</div><div class="v"><span id="stopsec">—</span> s</div></div>
    <div class="card"><div class="k">VarV mișcare</div><div class="v" id="varv">—</div></div>
    <div class="card"><div class="k">Ulei</div><div class="v"><span id="oil">—</span> °C</div></div>

    <div class="card"><div class="k">Apă</div><div class="v"><span id="coolant">—</span> °C</div></div>
    <div class="card"><div class="k">Exterior</div><div class="v"><span id="ambient">—</span> °C</div></div>

    <div class="card"><div class="k">ICE</div><div class="v"><span id="iceon">—</span> / <span id="icewarm">—</span></div></div>
    <div class="card"><div class="k">Test vale</div><div class="v" id="glidestate">—</div></div>
  </div>

  <div class="reason" style="margin-top:12px">
    <div class="k">GLIDE / DESCENT</div>
    <div id="glidestatus">—</div>
  </div>

  <details class="ota" style="margin-top:16px" open>
    <summary style="cursor:pointer;font-weight:700">LIN STUDIO — ASCULTARE PASIVĂ / INTRARE J1</summary>
    <div style="margin-top:10px">LIN2: U3=CAR, U4=PANEL; punte de margini experimentală, NU validată. NU conecta J1 la J2 direct.</div>
    <div class="small">VERSIUNE MAȘINĂ — numai RX. Nicio transmisie LIN. Evenimentul BREAK poate avea timestamp întârziat; interpretăm ordinea secvențelor împreună cu octeții brut, nu ordonăm CSV-ul numai după timp.
      Jurnalul RAM reține ultimele 2048 evenimente pe partea BMW. Pentru sesiuni complete folosește lin_collect.py pe laptop. Testează cu mașina staționată.</div>
    <div class="card" style="margin-top:12px;border:1px solid #a66b23">
    <b>LIN2 · PROXY DE TEST (experimental)</b>
    <p>Propagă tranzițiile electrice CAR ↔ PANEL. Nu reprezintă încă transparență validată și nu simulează butoane.</p>
    <div><b>Bridge:</b> <span id="lin2BridgeState">—</span> · pornire/recuperare automată</div>
    <div><b>Reactivări automate:</b> <span id="lin2AutoStarts">—</span> | <b>Așteptări magistrală:</b> <span id="lin2AutoWaits">—</span></div>
    <div><b>CAR → PANEL:</b> <span id="lin2CarOut">—</span> | <b>PANEL → CAR:</b> <span id="lin2PanelOut">—</span></div>
    <div><b>Evenimente RX CAR / PANEL:</b> <span id="lin2InputEdges">—</span></div>
    <div><b>Eliberări de protecție:</b> <span id="lin2Forced">—</span></div>
    <div class="small" style="margin-top:7px">Mod permanent AUTO. Nu necesită apăsare din interfață.</div>
    <div class="msg" id="lin2Msg"></div>
  </div>
  <div class="card" style="margin-top:12px;border:1px solid #b57635">
  <b>LIN3 · răspuns PID 0x08 — TEST STAȚIONAR</b>
  <p>Stare virtuală de test: maximum 5 secunde, apoi revenire la panou. La schimbarea stării fizice, prioritate panoului; detectare PID și transmisie GPTimer + UART1. Necesită BRIDGE ACTIV, K-CAN4 cu viteză validă 0 km/h și master LIN dinspre CAR. Nu testa în mers!</p>
  <div><b>Stare:</b> <span id="lin3State">—</span> | <b>Master LIN:</b> <span id="lin3Master">—</span></div>
  <div><b>Cadre 0x49 observate:</b> <span id="lin3Seen">—</span> | <b>Încercări TX fără eroare locală:</b> <span id="lin3Sent">—</span> | <b>Anulate:</b> <span id="lin3Abort">—</span></div>
  <div><b>Header 0x49 recunoscut rapid:</b> <span id="lin3FastPid">—</span> | <b>Fronturi respinse:</b> <span id="lin3FastReject">—</span> | <b>Fereastră ratată:</b> <span id="lin3FastMissed">—</span> | <b>Prea târziu:</b> <span id="lin3FastLate">—</span> | <b>Jitter maxim (µs):</b> <span id="lin3FastJitter">—</span></div>
  <div class="card" style="margin:10px 0;padding:12px;border:1px solid #d5ac52">
    <div class="k">AUTO-LIN 2.7.4 — ACTIV AUTOMAT, FARA EXPIRARE</div>
    <div style="margin:6px 0">Activ: <b id="auto_enabled">—</b> · Stare: <b id="auto_state">—</b></div>
    <div style="margin:6px 0">Țintă: <b id="auto_desired">—</b> · Comenzi LIN: <b id="auto_transmitted">—</b> · Eșecuri: <b id="auto_failures">—</b></div>
    <div class="small" id="auto_note">—</div>
    <div style="margin-top:8px"><button onclick="autoLinAction('start')">REIA AUTO (opțional, după STOP)</button>
      <button onclick="autoLinAction('stop')">OPREȘTE AUTOMAT</button></div>
    <div class="msg" id="autoMessage"></div>
    <div class="small">AUTO-LIN pornește singur după boot și se reia după repaus / întreruperi CAN, când datele sunt valide.
    Nu expiră după 30 de minute. ECO PRO fizic suspendă controlul; butoanele fizice au prioritate.
    STOP dezactivează automatizarea intenționat (până la REIA AUTO sau repornirea ESP32).
    Defectul LIN real sau timeoutul injecției oprește automatizarea până la repornire sau REIA AUTO după verificare.
    Comenzile sunt preferințe SPORT/COMFORT, nu comenzi directe asupra propulsiei.
    TX local nu dovedește singur selectarea modului de către BMW.</div>
  </div>
  <div style="margin-top:8px"><button onclick="lin3Press('sport')">SPORT</button>
    <button onclick="lin3Press('comfort')">COMFORT</button>
    <button onclick="lin3Press('eco')">ECO PRO</button>
    <button onclick="lin3Press('stop')">ANULEAZĂ</button></div>
  <div class="msg" id="lin3Message"></div>
  <div style="font-size:12px;opacity:.85;margin-top:6px">Test staționar: cel mult 5 secunde; captură și control al răspunsului panoului. Nu comandă în mers și nu modifică algoritmul EV/ICE. „TX fără eroare locală” nu dovedește confirmarea BMW.</div>
</div>
<div style="margin-top:10px"><b>Stare:</b> <span id="linStudioState">—</span>
      | <b>Baud:</b> <span id="linStudioBaud">—</span>
      | <b>Ultimul RX:</b> <span id="linStudioLastRx">—</span></div>
    <div class="grid" style="margin-top:10px">
      <div class="card"><div class="k">Octeți UART</div><div class="v" id="linStudioBytes">—</div></div>
      <div class="card"><div class="k">SYNC 0x55 / BREAK</div><div class="v" id="linStudioSync">—</div></div>
      <div class="card"><div class="k">Erori framing / buffer</div><div class="v" id="linStudioErrors">—</div></div>
      <div class="card"><div class="k">Evenimente / pierdute RAM</div><div class="v" id="linStudioStored">—</div></div>
    </div>
    <div style="margin-top:10px">
      <label for="linBaudSelect">Viteza recepției: </label>
      <select id="linBaudSelect">
        <option value="19200">19200 bps</option><option value="9600">9600 bps</option>
        <option value="10400">10400 bps</option><option value="20000">20000 bps</option>
      </select>
      <button onclick="linStudioAction('start')">START CAPTURĂ</button>
      <button onclick="linStudioAction('stop')">STOP</button>
      <a style="display:inline-block;margin-left:6px" href="/lin/export">Descarcă RAM CSV (după STOP)</a>
    </div>
    <div style="margin-top:10px"><b>Marcaj manual:</b>
      <button onclick="linStudioMark('REPAUS')">REPAUS</button>
      <button onclick="linStudioMark('SPORT')">SPORT</button>
      <button onclick="linStudioMark('COMFORT')">COMFORT</button>
      <button onclick="linStudioMark('ECO_PRO')">ECO PRO</button>
      <button onclick="linStudioMark('EDRIVE')">eDRIVE</button>
      <button onclick="linStudioMark('FINAL')">FINAL</button>
    </div>
    <div class="msg" id="linStudioMsg"></div>
    <pre id="linStudioTail" style="white-space:pre-wrap;max-height:185px;overflow:auto;font:11px/1.4 monospace;background:#090c10;padding:8px;margin-top:9px">—</pre>
    <div class="small">Evenimente D=octet, B=BREAK (timp aproximativ), F=framing, O=overflow, M=marcaj.
      Marcajele indică momentul apăsării butonului în interfață, nu durata mecanică exactă.
      Nu deducem semantica PID-urilor înainte de capturile BMW.</div>
  </details>

  <div class="reason" style="margin-top:12px">
    <div class="k">CONTROL / LIN — detalii tehnice</div>
    <div style="margin-top:6px"><b>Poartă control:</b> <span id="controlgate">—</span></div>
    <div style="margin-top:6px"><b>Algoritmul dorește:</b> <span id="linintent">—</span></div>
    <div style="margin-top:6px"><b>Cache panou N-1:</b> <span id="panelcached">—</span></div>
    <div style="margin-top:6px"><b>Răspuns către master N:</b> <span id="masterresponse">—</span></div>
    <div style="margin-top:6px"><b>ECO PRO latch:</b> <span id="ecopro">—</span></div>
    <div style="margin-top:6px"><b>Ultimul buton real:</b> <span id="driverbutton">—</span></div>
    <div style="margin-top:6px"><b>Stare bridge:</b> <span id="linstatus">—</span></div>
    <div class="k" style="margin-top:6px">ECO source: <span id="ecoprosource">—</span></div>
    <div class="k">Panel source: <span id="driverinputsource">—</span></div>
    <div class="k">Poll-uri logice: <span id="linpolls">—</span></div>
    <div class="k">Pini rezervați: <span id="linpins">—</span></div>
  </div>

  <div class="reason" style="margin-top:12px">
    <div class="k">TIME BMW — STUB; PROBE ACTIV DEZACTIVAT PE K-CAN4</div>
    <div id="timeprobe">—</div>
    <div class="k" style="margin-top:6px">
      v2.7.14 nu transmite UDS; ceasul rămâne momentan stub.
    </div>
  </div>

  <div class="warn">
    v2.7.16: plan SOC continuu (10% dupa 100 km). SPORT normal: maxim
    35 km/h la aer exterior peste 10°C, altfel 32 km/h; sub SOC target
    pragul poate cobori pana la pragul adaptiv de demaraj (15..30 km/h).
    La SOC <=5% doar injectarea AUTO-LIN este inhibata (reluare >=8%);
    analiza continua in permanenta.
    Consumul mediu zilnic foloseste litrii CAN 0x2C4 si D_cycle corectat cu 0x330.
    Excepțiile JAM, EV START și vale economică rămân. Test vale după 15 s de comandă SPORT transmisă local, cu ICE
    efectiv pornit, consum CAN 0x2C4 sub 2 l/100 km și evoluția vitezei;
    nu mai folosește consumul zero acumulat anterior în EV.
    SPORT→EV se confirmă pe 7 s EV real sub 3 kWh/100 km, după 15 s de test.
    Păstrarea EV la viteză mare: sub 3 kWh/100 km, revenire la pragurile
    normale după peste 5 kWh/100 km timp de 9 s. Pauza de 60 s împiedică
    doar retestarea văii. Oprirea acordă EV START adaptiv 15–30 km/h, apoi
    reevaluăm traficul/SOC, fără restaurare SPORT automată. Când SOC este
    sub țintă nu mai există bonus HV; la deficit de 10 puncte, V_SPORT normal
    se plafonează la 25 km/h (cu excepția EV cu consum mic verificat).
  </div>

  <div class="ota" style="margin-top:16px">
    <div class="k">NETWORKING BMW — TEST / NUMAI TELEMETRIE</div>
    <div>Stare: <b id="netstate">—</b> | MQTT: <b id="netmqtt">—</b></div>
    <div>Parolă MQTT configurată: <b id="netconfigured">—</b></div>
    <div>LED verde: <b id="ledstatus">—</b></div>
    <div>Pachete telemetrie trimise: <b id="nettx">0</b></div>
    <div class="small">
      Conectarea la Internet începe imediat după boot, în paralel cu AP-ul OTA
      local de 3 minute, inclusiv în starea PENDING_VERIFY. Nu există comenzi
      remote către mașină în NET2. Un hotspot pe alt canal Wi-Fi poate provoca
      reconectarea scurtă a telefonului la AP-ul local.
    </div>
    <div id="netConfigBox" style="display:none;margin-top:12px">
      <div class="k">CONFIGURARE LOCALĂ — în primele 3 minute</div>
      <label>Wi-Fi (SSID)<br>
        <input id="netssid" value="[private configuration removed]" autocomplete="off" maxlength="32">
      </label><br>
      <label>Parola Wi-Fi (gol = păstrează actuala)<br>
        <input id="netwpass" type="password" autocomplete="new-password" maxlength="63">
      </label><br>
      <label>Parola MQTT pentru configured account (gol = păstrează actuala)<br>
        <input id="netmpass" type="password" autocomplete="new-password" maxlength="128">
      </label><br>
      <button onclick="saveNetConfig()">SALVEAZĂ REȚEAUA ȘI MQTT</button>
      <div id="netConfigMsg" class="msg"></div>
      <div class="small">Parola MQTT nu apare în pagina API și nu este inclusă
        în firmware. Se salvează local în memoria NVS a ESP32.</div>
    </div>
  </div>

  <div class="ota" style="margin-top:22px">
    <div class="k">FIRMWARE / OTA LOCAL SEMNAT — SERVICE</div>
    <div>Versiune: <b id="fwversion">—</b></div>
    <div>Stare firmware: <b id="otaStateText">—</b></div>
    <div>Partiție activă: <b id="otaPartitionText">—</b></div>
    <div>OTA local: <b id="otaWindowText">—</b></div>

    <div id="otaUploadBox" style="display:none;margin-top:10px">
      <input id="fwfile" type="file" accept=".bin,application/octet-stream">
      <br>
      <button onclick="uploadFirmware()">ÎNCARCĂ FIRMWARE SEMNAT</button>
      <div class="small">
        Se acceptă numai fișierul *_signed.bin produs de scriptul nostru de semnare.
        Uploadul local este permis numai în primele 3 minute după boot.
      </div>
    </div>

    <button id="confirmBtn"
            onclick="confirmVersion()"
            style="display:none;margin-top:10px;font-weight:700">
      CONFIRMĂ VERSIUNEA
    </button>

    <div id="otaMsg" class="msg"></div>
  </div>
</div>

<script>
async function saveNetConfig(){
  const msg = document.getElementById('netConfigMsg');
  const form = new URLSearchParams({
    ssid: document.getElementById('netssid').value,
    wpass: document.getElementById('netwpass').value,
    mpass: document.getElementById('netmpass').value
  });
  msg.textContent = 'Salvare în curs...';
  try{
    const r = await fetch('/net/save', {
      method:'POST',
      headers:{'Content-Type':'application/x-www-form-urlencoded'},
      body:form
    });
    msg.textContent = await r.text();
    if(r.ok){
      document.getElementById('netwpass').value='';
      document.getElementById('netmpass').value='';
      refresh();
    }
  }catch(e){ msg.textContent = 'Nu am putut salva setările.'; }
}

function updateOtaUi(d){
  const uploadBox = document.getElementById('otaUploadBox');
  const confirmBtn = document.getElementById('confirmBtn');
  const stateText = document.getElementById('otaStateText');
  const partitionText = document.getElementById('otaPartitionText');
  const windowText = document.getElementById('otaWindowText');

  stateText.textContent = d.otastate +
    (d.otapending ? ' — NECONFIRMAT' : '');
  partitionText.textContent = d.otarunning + ' (boot: ' + d.otaboot + ')';

  if(!d.otarollback){
    windowText.textContent = 'EROARE: rollback nu este activ în build';
    uploadBox.style.display = 'none';
  } else if(d.otapending){
    windowText.textContent = d.otawindow
      ? 'PENDING_VERIFY — confirmă înainte de alt update'
      : 'PENDING_VERIFY — fereastra de upload este închisă';
    uploadBox.style.display = 'none';
  } else if(d.otawindow){
    windowText.textContent = 'DESCHIS — ' + d.otaseconds + ' s rămase';
    uploadBox.style.display = 'block';
  } else {
    windowText.textContent = 'ÎNCHIS — repornește ESP32 pentru o nouă fereastră de 3 minute';
    uploadBox.style.display = 'none';
  }

  document.getElementById('netConfigBox').style.display = d.otawindow ? 'block' : 'none';
  document.getElementById('netmqtt').textContent = d.netmqtt ? 'Conectat' : 'Deconectat';
  document.getElementById('netconfigured').textContent = d.netconfigured ? 'DA' : 'NU';
  document.getElementById('ledstatus').textContent = d.ledstatus || '—';

  // Confirmation is intentionally independent of the 3-minute upload window.
  confirmBtn.style.display = d.otapending ? 'inline-block' : 'none';
}

async function uploadFirmware(){
  const input = document.getElementById('fwfile');
  const msg = document.getElementById('otaMsg');

  if(!input.files || input.files.length !== 1){
    msg.textContent = 'Alege mai întâi fișierul *_signed.bin.';
    return;
  }

  const fd = new FormData();
  fd.append('firmware', input.files[0]);

  msg.textContent = 'Upload OTA în curs. Nu întrerupe alimentarea...';

  try{
    const r = await fetch('/ota/upload', {method:'POST', body:fd});
    const t = await r.text();
    msg.textContent = t;
  }catch(e){
    msg.textContent = 'Conexiunea s-a întrerupt; ESP32 se poate fi restartat după update.';
  }
}

async function confirmVersion(){
  const msg = document.getElementById('otaMsg');

  try{
    const r = await fetch('/ota/confirm', {method:'POST'});
    const t = await r.text();
    msg.textContent = t;
    refresh();
  }catch(e){
    msg.textContent = 'Nu am putut trimite confirmarea.';
  }
}

let linStudioAfter = 0;
let linStudioShown = [];
async function linStudioAction(action){
  const p = new URLSearchParams();
  if(action==='start') p.set('baud', document.getElementById('linBaudSelect').value);
  try{
    const r = await fetch('/lin/'+action, {method:'POST', body:p});
    document.getElementById('linStudioMsg').textContent = await r.text();
    if(r.ok && action==='start'){linStudioAfter=0;linStudioShown=[];}
    refreshLinStudio();
  }catch(e){document.getElementById('linStudioMsg').textContent='LIN: rețeaua nu răspunde.';}
}
async function linStudioMark(label){
  try{
    const r=await fetch('/lin/mark',{method:'POST',body:new URLSearchParams({label})});
    document.getElementById('linStudioMsg').textContent=await r.text();
  }catch(e){document.getElementById('linStudioMsg').textContent='Marcaj netrimis.';}
}
async function refreshLin2(){
  try{
    const r=await fetch('/lin2/status',{cache:'no-store'});
    if(!r.ok)return;
    const d=await r.json();
    document.getElementById('lin2BridgeState').textContent=d.ready?(d.active?'ACTIV · AUTO':'AȘTEAPTĂ REPORNIRE AUTO'):'EROARE INITIALIZARE';
    document.getElementById('lin2AutoStarts').textContent=d.autoActivations;
    document.getElementById('lin2AutoWaits').textContent=d.autoIdleWaits;
    document.getElementById('lin2CarOut').textContent=d.carToPanel;
    document.getElementById('lin2PanelOut').textContent=d.panelToCar;
    document.getElementById('lin2InputEdges').textContent=d.carEdges+' / '+d.panelEdges;
    document.getElementById('lin2Forced').textContent=d.forcedReleases;
  }catch(e){}
}
async function refreshLin3(){
  try{
    const r=await fetch('/lin3/status',{cache:'no-store'}); if(!r.ok) return;
    const d=await r.json();
    document.getElementById('lin3State').textContent=d.pending ? 'CERERE '+d.mode : (d.ready?'PREGATIT':'INDISPONIBIL');
    document.getElementById('lin3Master').textContent=d.master;
    document.getElementById('lin3Seen').textContent=d.pid49;
    document.getElementById('lin3Sent').textContent=d.sent;
    document.getElementById('lin3Abort').textContent=d.aborted;
    document.getElementById('lin3FastPid').textContent=d.fastPid49;
    document.getElementById('lin3FastReject').textContent=d.fastRejects;
    document.getElementById('lin3FastMissed').textContent=d.fastMissed;
    document.getElementById('lin3FastLate').textContent=d.late;
    document.getElementById('lin3FastJitter').textContent=d.maxJitterUs;
    if(d.note) document.getElementById('lin3Message').textContent=d.note + ' | Gate: '+(d.lastGateBits||0)+'; carLow='+d.rejectCarLow+'; uartBusy='+d.rejectUartBusy+'; state='+d.rejectNotStationary+'; physical='+d.panelMode+' ('+d.panelOk+')';
  }catch(e){}
}
async function autoLinAction(mode){
  try{
    const r=await fetch('/auto/'+mode,{method:'POST'});
    document.getElementById('autoMessage').textContent=(r.ok?'OK: ':'BLOCAT: ')+await r.text();
    refresh();
  }catch(e){document.getElementById('autoMessage').textContent='Eroare conexiune: '+e;}
}
async function lin3Press(mode){
  if(mode!=='stop' && !confirm('TEST STAȚIONAR: Ești sigur că mașina este în P, cu viteză 0?')) return;
  try{
    const r=await fetch('/lin3/'+mode,{method:'POST'});
    document.getElementById('lin3Message').textContent=await r.text();
    refreshLin3();
  }catch(e){document.getElementById('lin3Message').textContent='LIN3: fără conexiune.';}
}
async function refreshLinStudio(){
  try{
    const r=await fetch('/lin/status',{cache:'no-store'});
    if(!r.ok)return;
    const d=await r.json();
    document.getElementById('linStudioState').textContent=!d.ready?'UART INDISPONIBIL':(d.recording?'CAPTURĂ':'RX PASIV / STOP');
    document.getElementById('linStudioBaud').textContent=d.baud+' bps';
    document.getElementById('linStudioLastRx').textContent=d.lastRxAgeMs===4294967295?'niciun semnal':d.lastRxAgeMs+' ms';
    document.getElementById('linStudioBytes').textContent=d.rx;
    document.getElementById('linStudioSync').textContent=d.sync55+' / '+d.breaks;
    document.getElementById('linStudioErrors').textContent=d.frameErrors+' / '+d.bufferErrors;
    document.getElementById('linStudioStored').textContent=d.stored+' / '+d.overwritten;
    if(d.seq<linStudioAfter){linStudioAfter=0;linStudioShown=[];}
    const e=await fetch('/lin/events?after='+linStudioAfter+'&max=80',{cache:'no-store'});
    if(!e.ok)return;
    const v=await e.json();
    if(linStudioAfter && v.oldest>linStudioAfter+1){
       linStudioShown.push('*** buffer RAM suprascris: activează logger-ul Python ***');
       linStudioAfter=v.oldest-1;
    }
    for(const a of v.events){
      linStudioAfter=a[0];
      const hex=a[3].toString(16).toUpperCase().padStart(2,'0');
      linStudioShown.push('#'+a[0]+' '+(a[1]/1000).toFixed(1)+'ms '+a[2]+' '+hex);
    }
    if(linStudioShown.length>70)linStudioShown=linStudioShown.slice(-70);
    document.getElementById('linStudioTail').textContent=linStudioShown.join('\n')||'Fără date înregistrate';
  }catch(e){}
}
setInterval(refreshLinStudio, 1000);
setInterval(refreshLin2, 1000);
refreshLin2();
setInterval(refreshLin3, 1000);
refreshLin3();
refreshLinStudio();

async function refresh(){
  try{
    const r = await fetch('/api', {cache:'no-store'});
    const d = await r.json();

    for(const k in d){
      const e=document.getElementById(k);
      if(e) e.textContent=d[k];
    }

    const eo=document.getElementById('day_hv_out_kwh');
    if(eo) eo.textContent = d.day_hv_out_kwh != null && Number.isFinite(Number(d.day_hv_out_kwh))
      ? Number(d.day_hv_out_kwh).toFixed(2) : '—';
    const ei=document.getElementById('day_hv_in_drive_kwh');
    if(ei) ei.textContent = d.day_hv_in_drive_kwh != null && Number.isFinite(Number(d.day_hv_in_drive_kwh))
      ? Number(d.day_hv_in_drive_kwh).toFixed(2) : '—';
    for(const [id,key] of [['day_hv_recovery_kwh','day_hv_recovery_kwh'],
                            ['day_hv_ice_charge_kwh','day_hv_ice_charge_kwh']]) {
      const el=document.getElementById(id);
      if(el) el.textContent=(d[key] != null && Number.isFinite(Number(d[key])))
        ? Number(d[key]).toFixed(2) : '—';
    }
    const mh=document.getElementById('movinghours');
    if(mh) mh.textContent = Number.isFinite(Number(d.day_moving_s))
      ? (Number(d.day_moving_s)/3600).toFixed(2) : '—';
    updateOtaUi(d);
  }catch(e){}
}

setInterval(refresh, 500);
refresh();
</script>
</body>
</html>
)rawliteral";

// Local direct archive export is independent of MQTT availability.
// 45 archived days + active day. No implicit erase on download.
static void handleDayPlanCsv() {
  String csv="day_key,weekday,holiday,weekend,start_minute,urban_km,total_km,moving_minutes\n";
  csv.reserve(1800);
  for(uint8_t i=0;i<bmwAdaptiveDay.count;++i){
    const auto& r=bmwAdaptiveDay.history[i];
    const auto c=bmwContextForDayKey(r.key);
    csv+=String(r.key)+","+String((unsigned)c.weekday)+","+String(c.holiday?1:0)+","+
      String(c.weekend?1:0)+","+
      (r.startMinute==BmwDailyPlan::UNKNOWN_MINUTE?String(""):String((unsigned)r.startMinute))+","+
      String(r.urbanKm,3)+","+(isfinite(r.totalKm)?String(r.totalKm,3):String(""))+","+
      (r.movingMinutes==BmwDailyPlan::UNKNOWN_MOVING?String(""):String((unsigned)r.movingMinutes))+"\n";
  }
  server.send(200,"text/csv",csv);
}
void handleDailyStatsCsv() {
  String csv;
  csv.reserve(11000);
  csv = "zi_ciclu,distanta_km,timp_miscare_ore,viteza_medie_miscare_kmh,benzina_l,consum_l_100km,energie_hv_extrasa_kwh,energie_hv_intrata_in_mers_kwh,recuperare_estimata_kwh,incarcare_ice_estimata_kwh,energie_neclasificata_kwh,impartire_partial,energie_partial,date_hv_incomplete,energie_in_mers_kwh,energie_stationare_kwh,energie_miscare_neclasificata_kwh,consum_electric_brut_kwh_100km,temperatura_medie_c,ore_temperatura_observata,impartire_consum_partial,temperatura_partial,partial,date_can_incomplete,stare\n";
  for (uint16_t i=0; i<=bmwDayStats.archivedCount(); ++i) {
    const bool active = i == bmwDayStats.archivedCount();
    const BmwDailyRecord r = active
      ? bmwDayStats.snapshot(algo.dCycle,bmwDailyFuel.fuelUl)
      : bmwDayStats.history.days[i];
    if (r.dayKey == INT32_MIN) continue;
    const float avg=r.movingAvgKmh(), fuelAvg=r.fuelL100();
    csv += String(r.dayKey) + "," + String(r.distanceKm,3) + "," +
           String((double)r.movingMs/3600000.0,3) + "," +
           (isfinite(avg)?String(avg,2):String("")) + "," +
           String((double)r.fuelUl/1000000.0,4) + "," +
           (isfinite(fuelAvg)?String(fuelAvg,2):String("")) + "," +
           (isfinite(r.hvDrawKwh)?String(r.hvDrawKwh,4):String("")) + "," +
           (isfinite(r.hvChargeDriveKwh)?String(r.hvChargeDriveKwh,4):String("")) + "," +
           (isfinite(r.hvRecoveryKwh)?String(r.hvRecoveryKwh,4):String("")) + "," +
           (isfinite(r.hvIceChargeKwh)?String(r.hvIceChargeKwh,4):String("")) + "," +
           (isfinite(r.hvUnknownKwh)?String(r.hvUnknownKwh,4):String("")) + "," +
           String((r.flags & BMW_STATS_CLASS_PARTIAL)?1:0) + "," +
           String((r.flags & BMW_STATS_ENERGY_PARTIAL)?1:0) + "," +
           String((r.flags & BMW_STATS_HV_GAPS)?1:0) + "," +
           (isfinite(r.hvDrawMovingKwh)?String(r.hvDrawMovingKwh,4):String("")) + "," +
           (isfinite(r.hvDrawStoppedKwh)?String(r.hvDrawStoppedKwh,4):String("")) + "," +
           (isfinite(r.hvDrawUnknownKwh)?String(r.hvDrawUnknownKwh,4):String("")) + "," +
           (isfinite(r.electricGrossKwh100())?String(r.electricGrossKwh100(),2):String("")) + "," +
           (isfinite(r.ambientMeanC)?String(r.ambientMeanC,2):String("")) + "," +
           String((double)r.ambientObservedMs/3600000.0,3) + "," +
           String((r.flags & BMW_STATS_DRAW_PARTIAL)?1:0) + "," +
           String((r.flags & BMW_STATS_TEMP_PARTIAL)?1:0) + "," +
           String((r.flags & BMW_STATS_PARTIAL)?1:0) + "," +
           String((r.flags & BMW_STATS_CAN_GAPS)?1:0) + "," +
           (active?"in_curs":"incheiat") + "\n";
  }
  server.sendHeader("Content-Disposition", "attachment; filename=BMW530e_statistici_zilnice.csv");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200,"text/csv; charset=utf-8",csv);
}

void setupWeb() {
  // Public snapshot: no AP, station, local web server or OTA endpoints.
  WiFi.mode(WIFI_OFF);
  return;
  // OTA AP and Internet STA run concurrently from boot (ESP32-C6 AP+STA).
  // The AP channel can follow the STA hotspot channel; local phone may reconnect.
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    server.sendHeader("Pragma", "no-cache");
    server.sendHeader("Expires", "0");
    server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
  });

  server.on("/api", HTTP_GET, handleApi);
  server.on("/daily.csv", HTTP_GET, handleDailyStatsCsv);
  server.on("/dayplan.csv", HTTP_GET, handleDayPlanCsv);
  linStudioRegisterRoutes();
  lin2RegisterRoutes();
  server.on("/lin/measure",HTTP_GET,[](){
    server.sendHeader("Cache-Control","no-store");
    server.send(200,"application/json",linMeterJson(lin2ForcedReleases,lin08HeadCount,lin08Good,lin08Bad,lin08Overruns));
  });
  lin3RegisterRoutes();
  autoLinRegisterRoutes();
  server.on("/mode/urban", HTTP_POST, handleModeUrban);
  server.on("/mode/long", HTTP_POST, handleModeLong);

  // Local OTA endpoint. The upload callback checks the 3-minute window
  // on START and on every data chunk; after expiry no firmware is written.
  server.on(
      "/ota/upload",
      HTTP_POST,
      handleOtaUploadFinish,
      handleOtaUploadData);

  // Confirmation is intentionally NOT time-limited.
  server.on("/ota/confirm", HTTP_POST, handleOtaConfirm);

  // Network credentials can be provisioned only via local AP during OTA window.
  server.on("/net/save", HTTP_POST, handleNetworkSave);

  server.begin();
}

// -------------------------- Setup / Loop --------------------
void setup() {
  bmwBootResetReason = (int)esp_reset_reason();
  otaBootStartedMs = millis();

  Serial.begin(115200);
  setenv("TZ", "EET-2EEST,M3.5.0/3,M10.5.0/4", 1);
  tzset();
  delay(500);

  Serial.printf("BOOT %s: reset_reason=%d heap=%lu stack_free=%u B\n",
                FW_VERSION, bmwBootResetReason,
                (unsigned long)ESP.getFreeHeap(),
                (unsigned)uxTaskGetStackHighWaterMark(nullptr));
  prefs.begin("bmw530e", false);
  loadPersistentState();
  loadAdaptiveDay();
  persistAdaptiveDay(); // commit current state before driving
  Serial.printf("BOOT: before daily archive: heap=%lu stack_free=%u B\n",
                (unsigned long)ESP.getFreeHeap(),
                (unsigned)uxTaskGetStackHighWaterMark(nullptr));
  loadDailyStatistics();
  captureWakeBaseline(persistedOdoCheckpoint);
  Serial.printf("BOOT: daily archive loaded: heap=%lu stack_free=%u B\n",
                (unsigned long)ESP.getFreeHeap(),
                (unsigned)uxTaskGetStackHighWaterMark(nullptr));

  refreshOtaRunningState();

  // U2 powers up in STANDBY via R5. Enable its CAN receiver BEFORE TWAI.
  bmwCanTransceiverNormal();
  Serial.println("CAN transceiver MCP2562FD: STBY GPIO22 commanded LOW (NORMAL)");

  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT(
          CAN_TX,
          CAN_RX,
          TWAI_MODE_LISTEN_ONLY);

  // Passive logger/controller: no transmit queue, larger receive queue.
  g_config.tx_queue_len = 0;
  g_config.rx_queue_len = 64;

  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t err = twai_driver_install(&g_config, &t_config, &f_config);
  if (err != ESP_OK) {
    Serial.printf("TWAI install error: %d\n", err);
  } else {
    err = twai_start();
    Serial.printf("TWAI start: %d\n", err);
  }

  // LIN1 RX-only UART: GPIO19 forced HIGH, GPIO10 enables U3; GPIO11/U4 OFF.
  // UART never owns GPIO19 and no data are sent to the BMW LIN bus.
  linStudioSetup();
  lin2BridgeSetup();  // AUTO bridge at boot and at every later opportunity; no user button.
  lin3Setup();  // Original UART1/GPTimer TX must get its resource first.
  linPanelUartSetup(); // UART0 RX-only PANEL + independent RX snapshot timer.

  setupWeb();
  // Public snapshot: no outbound telemetry queue or task.
  can10Setup();
  logicTraceSetup();
  linTraceSetup();
  remoteLinSetup();
  autoLinStart(); // Automatic at every boot; WAIT_OTA/WAIT_SLEEP/WAIT_CAN suppress TX.
  startBmwStatusLed();
  // Public snapshot: no remote OTA.
  networkStartIfReady();  // Internet immediately; independent of OTA 3-minute window.

  Serial.println();
  Serial.println("BMW 530e Hybrid Controller - offline public candidate");

  Serial.print("Firmware: ");
  Serial.println(FW_VERSION);
  Serial.print("OTA partition state: ");
  Serial.println(otaStateName(otaRunningState));
  Serial.print("Rollback build support: ");
  Serial.println(otaRollbackBuildEnabled() ? "YES" : "NO");

  DateTimeValue bootDt;
  getDateTime(bootDt);
  Serial.print("Clock: ");
  Serial.print(dateTimeText(bootDt));
  Serial.print(" ["); Serial.print(bmwClockSource); Serial.println("]");

  Serial.println(
      "TIME: Internet NTP first; ATM02 D0E1 UTC fallback after real CAN speed zero");
  Serial.println(
      "CAN: K-CAN4 500 kbit/s, passive except bounded ATM02 D0E1 probe");

  Serial.println(
      "LIN08 INTERCEPT1 WD1: auto physical bridge + PID08 PANEL response substitution / GPTimer+UART1");
  Serial.printf(
      "LIN gateway pins reserved: CAR RX=%d TX=%d | BUTTON RX=%d TX=%d\n",
      (int)LIN_CAR_RX,
      (int)LIN_CAR_TX,
      (int)LIN_BUTTON_RX,
      (int)LIN_BUTTON_TX);
  Serial.println(
      "LIN08 Virtual SPORT/COMFORT/ECO PRO: CAR master, valid physical PANEL, movement-independent (manual tests only)");

  // Public snapshot is USB-flash only; do not install as an OTA update.
}

void loop() {
  expireStaleRpm(millis()); // before manual/remote LIN and local API
  linTraceAutoStop();
  lin3Tick(); // Restore an interrupted UART TX before relaunching the physical bridge.
  lin08Tick(); // Decode genuine PANEL 0x08 responses / plan next virtual slot.
  autoLinPhysicalTick(millis()); // Before remote/manual requests, physical priority wins.
  // Public snapshot: no remote LIN commands.
  // Public snapshot: no MQTT command queue.
  // Public snapshot: no remote reboot requests.
  lin2BridgeTick(); // AUTO bridge startup/recovery plus stuck-pulse release.
  // Captura LIN este strict pasiva: NU oprim la mers, la lipsa CAN
  // sau la reinitializarea BRIDGE. Doar STOP explicit sau limita buffer/timp.
  linStudioTick(); // LIN3 high-priority task now owns the UART queue and logs raw data.
  // Public snapshot: no HTTP listener.

  if (otaRestartAtMs != 0 &&
      (int32_t)(millis() - otaRestartAtMs) >= 0) {
    delay(50);
    ESP.restart();
  }

  can10MainTick();
  acquireVehicleData();
  bmwTimeGpsTick();
  expireStaleRpm(millis()); // ATM02/GPS may have taken longer than 500 ms
  updateHvPowerStats();

  // Session boundary must run before traffic/energy logic.
  updateVehicleSession();
  processWakeEvents();

  updateCycleDistance();
  observeDailyMovingTime();
  updateAdaptiveDay();

  updateTraffic();
  expireStaleRpm(millis());
  runDecisionEngine();
  // Passive post-decision snapshot: its results are never read by runDecisionEngine.
  // A stale candidate becomes NaN, not a held pedal/torque value.
  {
    const uint32_t shadowNow=millis();
    const float pedal=(lastPedalOk && (uint32_t)(shadowNow-lastPedalOk)<=FRESH_PEDAL_MS)
      ? car.acceleratorPedalCandidatePct : NAN;
    const float torque1=(lastEngineTorqueOk && (uint32_t)(shadowNow-lastEngineTorqueOk)<=FRESH_GEARBOX_TORQUE_MS)
      ? car.engineTorqueCandidateNm : NAN;
    const float torque2=(lastGearboxTorqueOk && (uint32_t)(shadowNow-lastGearboxTorqueOk)<=FRESH_GEARBOX_TORQUE_MS)
      ? car.gearboxTorqueNm : NAN;
    if(vehicleSession==SESSION_AWAKE && car.speedValid && car.hvValid && car.rpmValid)
      bmwShadowMonitor.observe(shadowNow,car.speed,car.hvPowerKw,algo.iceOn,
        algo.request==REQUEST_EV,algo.request==REQUEST_SPORT,pedal,torque1,torque2);
    else bmwShadowMonitor.reset();
  }
  expireStaleRpm(millis());
  autoLinTick(); // AUTO always enabled at boot; only send with valid CAN/LIN.
  logicTraceMainTick(); // 1Hz continuous + changes; 100ms during CAN60.

  // AUTO-LIN needs no manual activation; only the physical gesture toggles authority.
  // ATM02 D0E1 time probe is separately bounded; no A0B8 routine is run.
  savePersistentState(false);
  // Public snapshot: remote installation disabled.

  // Nonblocking: snapshot once per second, queue to dedicated low-priority
  // networking task. Never perform TLS/MQTT operations in the CAN loop.
  expireStaleRpm(millis());
  // Public snapshot: no outbound telemetry.
  // Public snapshot: no remote status.
  networkStartIfReady();

  delay(2);
}
