#!/bin/bash
# Sequoia build of patched AirportMarvell (V1.1.0 + IFF_RUNNING fix), clang only.
# Runs on a GitHub macos-15 runner or on the target Mac.
set -uo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
UP=${UP:-$ROOT/upstream-itlwm}
SDKROOT=${SDKROOT:-$ROOT/MacKernelSDK}
SRC=$ROOT
WORK=${WORK:-$ROOT/out/work}
OUT=$ROOT/out
VER=1.1.0
MARK=${MARK:-_20261222-local}
SDK=${SDK:-$(xcrun --show-sdk-path)}

rm -rf "$WORK"; mkdir -p "$WORK" "$OUT"
ln -s "$SDKROOT" "$WORK/MacKernelSDK"
cd "$SRC"
python3 tools/import_shared.py "$UP" "$WORK" || exit 1
cp -R kext/Marvell8897AirportNative/overlay/. "$WORK/"
cp -R kext/Marvell8897AirportNative/hal_mw8897/. "$WORK/include/HAL/"
python3 tools/generate_fw_image.py firmware/pcie8897_uapsta.bin "$WORK/include/HAL/FwImage.cpp" || exit 1
cp "$ROOT/ci/kmod_info.cpp" "$WORK/kmod_info.cpp"
python3 - "$SRC/kext/Marvell8897AirportNative/overlay/AirportMarvell/AirportMarvell-Sequoia-Info.plist" "$WORK/Info.plist" "$VER" "$MARK" <<'PY'
import sys
src, dst, ver, mark = sys.argv[1:5]
s = open(src, encoding='utf-8').read()
values = {
    'MODULE_VERSION': ver, 'AIRPORTMARVELL_BUILD': mark,
    'DEVELOPMENT_LANGUAGE': 'English', 'EXECUTABLE_NAME': 'AirportMarvell',
    'PRODUCT_BUNDLE_IDENTIFIER': 'com.xiufeng-dev.AirportMarvell',
    'PRODUCT_NAME': 'AirportMarvell', 'PRODUCT_BUNDLE_PACKAGE_TYPE': 'KEXT',
}
for key, value in values.items():
    s = s.replace('$(' + key + ')', value)
if '$(' in s:
    raise SystemExit('Unresolved Info.plist build variable')
open(dst, 'w', encoding='utf-8').write(s)
PY
plutil -lint "$WORK/Info.plist" || exit 1
cd "$WORK"
BASE="-arch x86_64 -mmacosx-version-min=15.2 -isysroot $SDK -mkernel -fno-builtin -fno-common -fno-exceptions -fno-rtti -fno-threadsafe-statics -Wno-deprecated-register"
INC="-isystem $WORK/MacKernelSDK/Headers -I$WORK/include/Airport -I$WORK/include/HAL -I$UP/include/HAL -I$WORK/itl80211/linux -I$WORK/itl80211/openbsd/sys -I$WORK/itl80211/openbsd/crypto -I$WORK/itl80211/openbsd/net80211 -I$WORK/AirportMarvell -isystem $WORK/itl80211/openbsd -I$WORK/itl80211 -I$WORK/include"
DEFS="-DKERNEL -DKERNEL_PRIVATE -DDRIVER_PRIVATE -DAPPLE -DNeXT -DAIRPORT -D__IO80211_TARGET=__MAC_15_2 -D__PRIVATE_SPI__ -DAIRPORT_WCL -DAIRPORT_VTD -DIO80211FAMILY_V2 -DITL_AWDL_TARGET -DITLWM_VERSION=\"$VER\" -DGIT_COMMIT=\"local\" -DAIRPORTMARVELL_BUILD=\"$MARK\""
mkdir -p obj
fail=0; n=0
for f in $(find . -name "*.cpp" -o -name "*.c" | grep -v zutil | grep -v -E '(AirportAWDL|AirportMarvell|AirportMarvellInterface|AirportSTAIOCTL|AirportVirtualIOCTL)\.cpp$' | grep -v -E '^\./itl80211/ItlDma\.cpp$' | sort); do
  o="obj/$(echo "$f" | sed 's|^\./||; s|/|_|g').o"
  if ! clang++ -x c++ -std=gnu++14 -fapple-kext $BASE $INC $DEFS -c "$f" -o "$o" 2> "obj/$(basename "$o").err"; then
    fail=$((fail+1)); echo "FAIL $f"; grep -m 3 "error:" "obj/$(basename "$o").err" | sed 's/^/    /'
  fi
  n=$((n+1))
done
echo "compiled $n files, $fail failed"
[ "$fail" -eq 0 ] || exit 1
LD=$(xcrun -f ld-classic 2>/dev/null || xcrun -f ld)
mkdir -p build
"$LD" -arch x86_64 -macos_version_min 15.2 -kext \
  -sectcreate __TEXT __info_plist "$WORK/Info.plist" \
  -exported_symbols_list "$WORK/AirportMarvell/Kext.exports" \
  -o build/AirportMarvell obj/*.o MacKernelSDK/Library/x86_64/libkmod.a || exit 1
rm -rf build/AirportMarvell.kext
mkdir -p build/AirportMarvell.kext/Contents/MacOS
cp build/AirportMarvell build/AirportMarvell.kext/Contents/MacOS/AirportMarvell
cp "$WORK/Info.plist" build/AirportMarvell.kext/Contents/Info.plist
chmod 755 build/AirportMarvell.kext/Contents/MacOS/AirportMarvell
cd build
rm -f "$OUT/AirportMarvell-Sequoia11-patched.zip"
zip -q -X -r "$OUT/AirportMarvell-Sequoia11-patched.zip" AirportMarvell.kext
ls -l "$OUT/AirportMarvell-Sequoia11-patched.zip"
md5 "$OUT/AirportMarvell-Sequoia11-patched.zip" "$WORK/build/AirportMarvell"
echo BUILD_DONE
