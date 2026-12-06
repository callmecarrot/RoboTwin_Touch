#!/usr/bin/env bash
# Build libtouch_shim.so against the OpenHaptics SDK (3.4).
#
#   bash haptics/build.sh                          # SDK installed system-wide (/usr/include/HD, /usr/lib/libHD.so*)
#   OH_SDK=/path/to/openhaptics_3.4-0-developer-edition-amd64 bash haptics/build.sh   # unpacked SDK
#
# libHD and its old ncurses5 dependency are linked through symlinks in haptics/lib/ (created here),
# so nothing in system directories has to be changed. DT_RPATH (not RUNPATH) makes libHD's own
# dependencies resolve from lib/ as well.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OH_SDK="${OH_SDK:-/}"

INC="$OH_SDK/usr/include"; [[ -f "$INC/HD/hd.h" ]] || INC="$OH_SDK/include"
LIBHD="$(ls "$OH_SDK"/usr/lib/libHD.so.* "$OH_SDK"/lib/libHD.so.* 2>/dev/null | head -1 || true)"
if [[ ! -f "$INC/HD/hd.h" || -z "$LIBHD" ]]; then
  echo "OpenHaptics SDK not found under '$OH_SDK' (need include/HD/hd.h and lib/libHD.so.*)." >&2
  echo "Set OH_SDK to the SDK folder, e.g. OH_SDK=~/openhaptics_3.4-0-developer-edition-amd64" >&2
  exit 1
fi

mkdir -p "$HERE/lib"
ln -sfn "$(readlink -f "$LIBHD")" "$HERE/lib/libHD.so"
ln -sfn "$(readlink -f "$LIBHD")" "$HERE/lib/libHD.so.3.4"
LDCACHE="$(ldconfig -p)"
for n in ncurses tinfo; do   # libHD wants the .so.5 versions, which current distros no longer ship
  if ! grep -q "lib$n.so.5 " <<<"$LDCACHE"; then
    so6="$(awk -v n="lib$n.so.6" '$1 == n && !f {print $NF; f = 1}' <<<"$LDCACHE")"
    if [[ -n "$so6" ]]; then ln -sfn "$so6" "$HERE/lib/lib$n.so.5"; fi
  fi
done

gcc -O2 -fPIC -shared -Wall -Wno-unknown-pragmas -Wno-attributes \
    -I"$INC" \
    "$HERE/touch_shim.c" \
    -L"$HERE/lib" -lHD -lpthread -lm \
    -Wl,--disable-new-dtags,-rpath,'$ORIGIN/lib',-rpath,/usr/lib \
    -o "$HERE/libtouch_shim.so"
echo "built $HERE/libtouch_shim.so"
