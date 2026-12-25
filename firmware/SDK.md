# Custom SDK construction — reproduction still pending

The working private build uses Arduino-ESP32 **3.3.12**, a project-specific precompiled ESP32-C6 SDK selected through `compiler.sdk.path`, and ESP32-C6 options fixed by the compile wrapper. This SDK must be rebuilt from matching Espressif package sources; editing `sdkconfig.h` by hand does not rebuild static libraries. Espressif explains this in its [FAQ on custom sdkconfig options](https://docs.espressif.com/projects/arduino-esp32/en/latest/faq.html) and maintains the [Arduino ESP32 library builder](https://github.com/espressif/esp32-arduino-lib-builder).

## Recovered build inputs

| Input | Recovered value |
|---|---|
| Espressif Library Builder checkout | `5a3e8902334ef9d028194901ba863d704fdeafb4` |
| Arduino core release | `3.3.12` (original build script requirement and tag checkout) |
| ESP-IDF release | `v5.5.5` (string present in archived 2.9.1 audit ELF, consistent with Espressif's 3.3.12 release notes) |
| Target | ESP32-C6 |
| Flash | 8 MB, QIO, 80 MHz |
| Builder changes | [`sdk-rebuild/bmw-iram.patch`](sdk-rebuild/bmw-iram.patch) |
| Builder's partition input | [`sdk-rebuild/partitions_bmw_sdk.csv`](sdk-rebuild/partitions_bmw_sdk.csv) |
| Full recovered generated configuration | [`sdk-rebuild/sdkconfig.reference`](sdk-rebuild/sdkconfig.reference) |

The patch is a reconstruction from the author's actual local diffs, and contains the ESP32-C6 defconfig additions, the Arduino tag checkout change and target-limited ESP-IDF toolchain installation change. The patch parses correctly, but has not yet been applied against an independently downloaded copy of the exact upstream checkout. Upstream files and patches remain subject to Espressif's respective license terms. The removed builder components listed by git after local disk cleanup are not treated as intentional SDK source changes or reproduced in this patch.

## Recovering the build checkout

Start in a fresh directory, not in the Arduino installation or the author's existing working environment. Clone Espressif's Library Builder and check out the pinned commit. Verify the patch with `git apply --check` before applying it, then copy `partitions_bmw_sdk.csv` to the root of the Library Builder checkout. The original invocation, exact IDF commit, component resolutions, and the final library-copy step still require confirmation before this can be described as a reproducible SDK build. The release tag alone does not establish that a specific local or dependency checkout matches it. Do not select the current master by default.

**Important:** the small factory partition CSV above is the SDK library builder's input. It is not the sketch's original 8 MB, dual-OTA partition table. Keep the separately supplied `BMW530e_Controller_2_9_35/partitions.csv` unchanged when compiling the firmware.

## Recovered full SDK configuration

`SDKconfig.reference` (file name in this repository: `sdkconfig.reference`) is the exact user-supplied generated `sdkconfig` for ESP-IDF 5.5.5, ESP32-C6, 8 MB, the custom library-build partition table and all four relevant GPTimer ISR/control/cache-safe/object-cache-safe flags. The default Wi-Fi SSID and password are empty; review found no private server or account references. Use this file as an input/reference for reproducing and comparing the SDK configuration, not as a substitute for rebuilding the SDK libraries. The precise build invocation and dependency revisions still need independent validation.

## Independent verification

The original comparison of SDK-generated configuration headers recorded these material differences:

- Flash size: 8 MB instead of 4 MB.
- Custom partition table file `partitions_bmw_sdk.csv` instead of the single-application/coredump table, partition table offset `0x8000`.
- `CONFIG_GPTIMER_CTRL_FUNC_IN_IRAM` and `CONFIG_GPTIMER_ISR_CACHE_SAFE` enabled. The generated header also aliases the legacy `CONFIG_GPTIMER_ISR_IRAM_SAFE` name to the cache-safe configuration. The pre-existing GPTimer ISR-handler-in-IRAM and object-cache-safe definitions remained enabled.
- The comparison also recorded unrelated option changes in RainMaker, TFLite Micro and Modbus; these should be checked when reproducing the exact dependency versions rather than guessed or applied as arbitrary flags.

A header diff is evidence of the resulting configuration, not a complete reproduction recipe. Do **not** substitute a stock SDK, use `-D` to fake config macros, or flash a candidate before verifying the relevant linked ISR call graph and data against IRAM/DRAM placement, then measuring on hardware. No original private signing key is needed for compiling this review snapshot.
