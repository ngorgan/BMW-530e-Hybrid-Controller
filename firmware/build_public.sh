#!/usr/bin/env bash
# Offline public review candidate: compile only, no signing, no upload.
set -Eeuo pipefail
fail() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }
BASE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SKETCH="${1:-$BASE/BMW530e_Controller_2_9_35}"
[[ -d "$SKETCH" ]] || fail "Sketch directory missing: $SKETCH"
SKETCH="$(cd "$SKETCH" && pwd)"
NAME="$(basename "$SKETCH")"
[[ -f "$SKETCH/$NAME.ino" && -f "$SKETCH/partitions.csv" ]] || fail 'Sketch or partition table missing.'
[[ -n "${BMW_SDK_PATH:-}" && -d "$BMW_SDK_PATH" ]] || fail 'Set BMW_SDK_PATH to a previously rebuilt ESP32-C6 IRAM SDK directory.'
SDK="$(cd "$BMW_SDK_PATH" && pwd)"
CLI="${ARDUINO_CLI:-arduino-cli}"
command -v "$CLI" >/dev/null 2>&1 || fail 'arduino-cli not found. Set ARDUINO_CLI if necessary.'
command -v python3 >/dev/null 2>&1 || fail 'Python 3 is required for partition validation.'
if ! "$CLI" core list | awk '$1 == "esp32:esp32" && $2 == "3.3.12" {ok=1} END {exit !ok}'; then
  fail 'Required Arduino core: esp32:esp32 3.3.12.'
fi
python3 - "$SKETCH/partitions.csv" <<'PY'
import csv, sys
from pathlib import Path
rows = {}
for row in csv.reader(Path(sys.argv[1]).read_text(encoding='utf-8-sig').splitlines()):
    if not row or not row[0].strip() or row[0].lstrip().startswith('#'):
        continue
    if len(row) < 5:
        raise SystemExit('Invalid partition table row')
    name, typ, subtype, offset, size = (x.strip() for x in row[:5])
    if name in rows:
        raise SystemExit('Duplicate partition name: '+name)
    rows[name] = (typ, subtype, int(offset, 0), int(size, 0))
expected = {
    'nvs': ('data','nvs',0x9000,0x5000),
    'otadata': ('data','ota',0xe000,0x2000),
    'app0': ('app','ota_0',0x10000,0x330000),
    'app1': ('app','ota_1',0x340000,0x330000),
    'spiffs': ('data','spiffs',0x670000,0x190000),
}
if rows != expected:
    raise SystemExit('Partition layout differs from the original 8 MB controller design.')
print('Partition layout: OK')
PY
FQBN='esp32:esp32:esp32c6:CDCOnBoot=cdc,CPUFreq=160,FlashFreq=80,FlashMode=qio,FlashSize=8M,PartitionScheme=custom,DebugLevel=none,EraseFlash=none,JTAGAdapter=default,ZigbeeMode=default'
SDK_ARGS=(--build-property "compiler.sdk.path=$SDK")
PROPS="$("$CLI" compile --fqbn "$FQBN" "${SDK_ARGS[@]}" --show-properties=expanded "$SKETCH")"
grep -Fxq "compiler.sdk.path=$SDK" <<< "$PROPS" || fail 'Arduino did not select the supplied SDK.'
MEMTYPE="$(sed -n 's/^build.memory_type=//p' <<< "$PROPS")"
[[ -n "$MEMTYPE" && "$MEMTYPE" != *'..'* && "$MEMTYPE" != *$'\n'* ]] || fail 'Missing or invalid SDK memory type.'
CONFIG="$SDK/$MEMTYPE/include/sdkconfig.h"
[[ -f "$CONFIG" ]] || fail "Missing SDK configuration: $CONFIG"
grep -Eq '^#define[[:space:]]+CONFIG_GPTIMER_CTRL_FUNC_IN_IRAM[[:space:]]+1([[:space:]]|$)' "$CONFIG" || fail 'SDK lacks GPTimer control in IRAM.'
grep -Eq '^#define[[:space:]]+CONFIG_GPTIMER_ISR_(CACHE|IRAM)_SAFE[[:space:]]+1([[:space:]]|$)' "$CONFIG" || fail 'SDK lacks cache/IRAM-safe GPTimer ISR.'
# These header checks are necessary, not sufficient: the linked ELF must be audited.
OUT_ROOT="${BMW_BUILD_DIR:-$BASE/build-public}"
mkdir -p "$OUT_ROOT"
OUT_ROOT="$(cd "$OUT_ROOT" && pwd)"
OUT="$(mktemp -d "$OUT_ROOT/${NAME}.XXXXXXXX")"
printf 'Compiling review candidate with %s\nOutput: %s\n' "$SDK" "$OUT"
mkdir -p "$OUT/build" "$OUT/out"
"$CLI" compile --fqbn "$FQBN" "${SDK_ARGS[@]}" --clean --build-path "$OUT/build" --output-dir "$OUT/out" "$SKETCH"
for path in "$OUT/out/$NAME.ino.bin" "$OUT/build/$NAME.ino.elf" "$OUT/build/$NAME.ino.map"; do
  [[ -s "$path" ]] || fail "Expected compile output missing: $path"
done
APP_BYTES=$(wc -c < "$OUT/out/$NAME.ino.bin")
APP_LIMIT=$((0x330000))
(( APP_BYTES <= APP_LIMIT )) || fail "Application exceeds actual 0x330000-byte slot: $APP_BYTES bytes."
printf 'Application slot: %s / %s bytes (%.1f%%)\n' "$APP_BYTES" "$APP_LIMIT" "$(awk -v n="$APP_BYTES" -v d="$APP_LIMIT" 'BEGIN {printf "%.1f",100*n/d}')"
printf '\nCOMPILE COMPLETED. Unvalidated bench candidate only.\nApplication: %s\nELF: %s\nMAP: %s\nNo signing or upload performed. Linked IRAM audit and hardware tests are still required.\n' "$OUT/out/$NAME.ino.bin" "$OUT/build/$NAME.ino.elf" "$OUT/build/$NAME.ino.map"
