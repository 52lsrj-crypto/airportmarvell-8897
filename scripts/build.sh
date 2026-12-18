#!/bin/bash
# Build identity follows Eric-AirportMarvell scripts/build.sh.
set -euo pipefail
cd "$(dirname "$0")/.."
root=$PWD
src=kext/Marvell8897AirportNative
upstream=$(cd "${1:?Pass the path to itlwm v2.2.0 with MacKernelSDK}" && pwd)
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
xcodebuild -project AirportMarvell.xcodeproj -target AirportMarvell-Monterey \
    -configuration Release -arch x86_64 SYMROOT="$work/build" \
    GIT_COMMIT="$commit" GIT_COMMIT_DATE="$day" AIRPORTMARVELL_BUILD="$marker" \
    clean build >build.log 2>&1 || { grep -m 10 "error:" build.log || tail -20 build.log; exit 1; }
python3 "$root/scripts/verify-layout.py"
bundle=build/Release/Monterey/AirportMarvell.kext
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
archive="AirportMarvell-88W8897-macOS12-Monterey-$day-V$version-Release.zip"
cp "$root/LICENSE" "$root/THIRD_PARTY_NOTICES.md" build/Release/Monterey/
sed -e "s/@VERSION@/$version/g" -e "s/@BUILD@/$marker/g" "$root/scripts/README.in" >build/Release/Monterey/README.txt
(cd build/Release/Monterey && zip -q -X -r "$work/$archive" AirportMarvell.kext README.txt LICENSE THIRD_PARTY_NOTICES.md)
python3 "$root/scripts/verify-package.py" "$archive" "$version" "$marker"
mkdir -p "$root/release"
cp "$archive" "$root/release/"
echo "AirportMarvell V$version$marker"
