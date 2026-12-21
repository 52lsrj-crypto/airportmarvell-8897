#!/bin/bash
# Build identity follows Eric-AirportItlwm scripts/build.sh.
set -euo pipefail
cd "$(dirname "$0")/.."
root=$PWD
src=kext/Marvell8897AirportNative
upstream=$(cd "${1:?Pass the path to itlwm v2.2.0 with MacKernelSDK}" && pwd)
target=${AM_TARGET:-AirportMarvell-Monterey}
case "$target" in
    AirportMarvell-Monterey) osdir=Monterey; tag=macOS12-Monterey; profile=legacy; osname="macOS Monterey 12"; darwin="21.0.0-21.99.99" ;;
    AirportMarvell-Ventura) osdir=Ventura; tag=macOS13-Ventura; profile=legacy; osname="macOS Ventura 13"; darwin="22.0.0-22.99.99" ;;
    AirportMarvell-Sonoma14.0) osdir=Sonoma14.0; tag=macOS14.0-Sonoma; profile=skywalk; osname="macOS Sonoma 14.0-14.3"; darwin="23.0.0-23.3.99" ;;
    AirportMarvell-Sonoma14.4) osdir=Sonoma14.4; tag=macOS14.4-Sonoma; profile=skywalk; osname="macOS Sonoma 14.4+"; darwin="23.4.0-23.99.99" ;;
    AirportMarvell-Sequoia) osdir=Sequoia; tag=macOS15.2-Sequoia; profile=skywalk; osname="macOS Sequoia 15.2+"; darwin="24.2.0-24.99.99" ;;
    AirportMarvell-Tahoe) osdir=Tahoe; tag=macOS26-Tahoe; profile=skywalk; osname="macOS Tahoe 26"; darwin="25.0.0-25.99.99" ;;
    *) echo "Unknown AM_TARGET $target" >&2; exit 1 ;;
esac
test -d "$upstream/MacKernelSDK/Headers"
test -z "$(git status --porcelain -- kext scripts tools firmware)" || { echo "Commit the build inputs first" >&2; exit 1; }
commit=$(git rev-parse --short=9 HEAD)
day=$(TZ=UTC git show -s --format=%cd --date=format-local:%Y%m%d HEAD)
marker="_$day-$commit"
version=$(awk '/MODULE_VERSION = [0-9]+[.]/ {print $3}' "$src/overlay/AirportMarvell.xcodeproj/project.pbxproj" | tr -d ';' | sort -u)
[[ $version =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]]
work=$(mktemp -d "/private/tmp/mw-build.XXXXXXXX")
echo "Build directory $work"
ln -s "$upstream/MacKernelSDK" "$work/MacKernelSDK"
python3 tools/import_shared.py "$upstream" "$work"
cp -R "$src/overlay/." "$work/"
cp -R "$src/hal_mw8897/." "$work/include/HAL/"
python3 tools/generate_fw_image.py firmware/pcie8897_uapsta.bin "$work/include/HAL/FwImage.cpp"
cd "$work"
echo "Toolchain: ${DEVELOPER_DIR:-$(xcode-select -p)} ($(xcodebuild -version | head -1))"
xcodebuild -project AirportMarvell.xcodeproj -target "$target" \
    -configuration Release -arch x86_64 SYMROOT="$work/build" \
    GIT_COMMIT="$commit" GIT_COMMIT_DATE="$day" AIRPORTMARVELL_BUILD="$marker" \
    clean build >build.log 2>&1 || { grep -m 10 "error:" build.log || tail -20 build.log; exit 1; }
python3 "$root/scripts/verify-layout.py" "$osdir"
bundle=build/Release/$osdir/AirportMarvell.kext
info="$bundle/Contents/Info.plist"
bin="$bundle/Contents/MacOS/AirportMarvell"
plutil -lint "$info"
for key in CFBundleVersion CFBundleShortVersionString; do
    test "$(/usr/libexec/PlistBuddy -c "Print :$key" "$info")" = "$version"
done
test "$(/usr/libexec/PlistBuddy -c 'Print :AirportMarvellBuild' "$info")" = "$marker"
grep -aqF "$marker" "$bin"
dwarfdump --uuid "$bin"
nm -gU "$bin" | awk '{print $NF}' | LC_ALL=C sort > exported.txt
LC_ALL=C sort AirportMarvell/Kext.exports | diff -u - exported.txt
shasum -a 256 "$bin" "$info"
archive="AirportMarvell-88W8897-$tag-$day-V$version-Release.zip"
cp "$root/LICENSE" "$root/THIRD_PARTY_NOTICES.md" "build/Release/$osdir/"
sed -e "s/@VERSION@/$version/g" -e "s/@BUILD@/$marker/g" "$root/scripts/README.in" >"build/Release/$osdir/README.txt"
python3 "$root/scripts/readme-target.py" "$root/scripts/README.in" "build/Release/$osdir/README.txt" \
    "$version" "$marker" "$target" "$osname" "$darwin"
(cd "build/Release/$osdir" && zip -q -X -r "$work/$archive" AirportMarvell.kext README.txt LICENSE THIRD_PARTY_NOTICES.md)
python3 "$root/scripts/verify-package.py" "$archive" "$version" "$marker" "$osdir" "$tag" "$profile"
mkdir -p "$root/release"
cp "$archive" "$root/release/"
echo "AirportMarvell V$version$marker $tag"
