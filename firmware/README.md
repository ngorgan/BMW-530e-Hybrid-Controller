# Firmware 2.9.35 — offline review candidate

The sketch directory contains the project-owned source and host tests. It is based on the 24 December 2026 candidate, not a released binary. The original source version identifier is preserved for test compatibility. Do not use it as an OTA update to an existing installation.

Changes in this snapshot: removed private Wi-Fi/broker/default OTA URL and original OTA trust key; disabled local AP, web service, network task startup, telemetry and network-driven LIN/OTA commands; removed the private dated driving-history seed and migration. Existing local CAN acquisition, LIN bridge, driver gesture, mode feedback, timing gates and decision logic are otherwise retained. Wi-Fi is explicitly put in OFF mode. Stale credentials in ESP32 NVS do not enable the network task. The local timezone and city calibration still reflect the original Bucharest use case; do not assume optimal behavior elsewhere. Online weather and local web configuration are not available in this snapshot. No private server or remote-control setup is included.

## Build prerequisites (not yet a reproducible build)

- ESP32-C6, Arduino-ESP32 custom SDK 3.3.12 BMW-IRAM, 160 MHz, 8 MB flash, project partition table; PubSubClient v2.8+ (dependency retained by dormant networking types).
- Rebuild/obtain the matching Arduino/ESP-IDF SDK with GPTimer control functions and ISR safety in IRAM, as described in `sdkconfig.iram.defaults` and `BMW_LinIram.h`. Merely defining these configuration macros on the sketch command line does **not** make the linked SDK cache-safe.
- The original build used a separate local build script and a custom SDK not included in the source ZIP. The compile-only wrapper succeeded on the author’s machine with the existing custom SDK; rebuilding the SDK on another machine and validating the runtime interrupt timing are still pending. Use USB for bench development; no unsigned OTA bypass is provided. No firmware image is supplied here.

Host tests are not a substitute for an ESP32 target compile, hardware timing verification, bus simulation, or vehicle tests. Python tests that inspect C++ use host g++ and mocks. Dependencies are not vendored and retain their original licenses.

## Compile-only wrapper

`build_public.sh` is a portable adaptation of the author's working build procedure. It uses the project sketch by default, pins the original FQBN, verifies the complete partition layout, requires the pinned Arduino core and a supplied custom SDK, and saves the application binary and audit outputs (ELF/MAP) to a fresh local build directory. It does not sign, install or transmit anything. It fails instead of silently falling back to the standard SDK. Example after the compatible custom SDK is built:

```sh
BMW_SDK_PATH=/path/to/esp32-c6-iram-sdk bash firmware/build_public.sh
```

Install Arduino core `esp32:esp32` version 3.3.12 and PubSubClient v2.8+ using Arduino's package tools before compiling. This wrapper does not download tools or change the device. For the SDK construction investigation see [SDK.md](SDK.md). The wrapper was successfully run with the author’s existing SDK, producing a 1,180,574-byte application. The archive contains no binary. The linked ELF underwent a limited static IRAM review documented separately. A partition-size guard was subsequently added to the wrapper and tested with mocked output; the firmware source is unchanged.
