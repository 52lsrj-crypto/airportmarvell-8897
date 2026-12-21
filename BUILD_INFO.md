# Building

## V1.1.0 · macOS 12–26

Use macOS with Xcode 26.6 (macOS 26.5 SDK) and Python 3. Start from a clean checkout of the Marvell source.

macOS 12 and 13 build against itlwm v2.2.0. macOS 14, 15 and 26 build against the laobamac fork, which carries the V2/Skywalk front end, the WCL layer and the per-system ABI headers. Both use the same MacKernelSDK commit.

```sh
git clone --depth 1 --filter=blob:none --sparse --branch v2.2.0 https://github.com/OpenIntelWireless/itlwm ~/p4-itlwm
git -C ~/p4-itlwm sparse-checkout set include/Airport include/HAL itl80211
git clone https://github.com/acidanthera/MacKernelSDK.git ~/p4-itlwm/MacKernelSDK
git -C ~/p4-itlwm/MacKernelSDK checkout --detach 3f750085caa17ec3a7880f11c11bf4f48cd6a164
git clone https://github.com/laobamac/itlwm ~/p4-itlwm-v2
git -C ~/p4-itlwm-v2 checkout --detach 83c423ec5e9791d4f0a5a42cc97e98133642230a
ln -s ~/p4-itlwm/MacKernelSDK ~/p4-itlwm-v2/MacKernelSDK

AM_TARGET=AirportMarvell-Monterey    bash scripts/build.sh ~/p4-itlwm
AM_TARGET=AirportMarvell-Ventura     bash scripts/build.sh ~/p4-itlwm
AM_TARGET=AirportMarvell-Sonoma14.0  bash scripts/build.sh ~/p4-itlwm-v2
AM_TARGET=AirportMarvell-Sonoma14.4  bash scripts/build.sh ~/p4-itlwm-v2
AM_TARGET=AirportMarvell-Sequoia     bash scripts/build.sh ~/p4-itlwm-v2
AM_TARGET=AirportMarvell-Tahoe       bash scripts/build.sh ~/p4-itlwm-v2
```

`AM_TARGET` defaults to `AirportMarvell-Monterey`. Each run copies the shared HAL contract, network stack and Airport headers to a fresh temporary directory, applies the overlay, generates the firmware wrapper and builds that target for x86_64. It checks the HAL layout against the dSYM and verifies the archive before copying it to `release/`.

| Target | Darwin range | `__IO80211_TARGET` | Extra defines | Info.plist |
|---|---|---|---|---|
| `AirportMarvell-Monterey` | 21.0.0–21.99.99 | `__MAC_12_0` | — | `AirportMarvell-Monterey-Info.plist` |
| `AirportMarvell-Ventura` | 22.0.0–22.99.99 | `__MAC_13_0` | — | `AirportMarvell-Monterey-Info.plist` |
| `AirportMarvell-Sonoma14.0` | 23.0.0–23.3.99 | `__MAC_14_0` | `IO80211FAMILY_V2` | `AirportMarvell-Sonoma-Info.plist` |
| `AirportMarvell-Sonoma14.4` | 23.4.0–23.99.99 | `__MAC_14_4` | `IO80211FAMILY_V2` | `AirportMarvell-Sonoma-Info.plist` |
| `AirportMarvell-Sequoia` | 24.2.0–24.99.99 | `__MAC_15_2` | `IO80211FAMILY_V2`, `AIRPORT_WCL`, `AIRPORT_VTD` | `AirportMarvell-Sequoia-Info.plist` |
| `AirportMarvell-Tahoe` | 25.0.0–25.99.99 | `__MAC_26_0` | `IO80211FAMILY_V2`, `AIRPORT_WCL`, `AIRPORT_VTD` | `AirportMarvell-Tahoe-Info.plist` |

macOS 14, 15 and 26 do not compile `AirportMarvell.cpp`, `AirportMarvellInterface.cpp`, `AirportSTAIOCTL.cpp`, `AirportVirtualIOCTL.cpp` or `AirportAWDL.cpp`; they compile the V2 units instead. `hal_mw8897/` is shared by every target and unchanged.

## Versioning

| Location | Format |
|---|---|
| Release | `V1.1.0` |
| CFBundleVersion and CFBundleShortVersionString | `1.1.0` |
| AirportMarvellBuild | `_YYYYMMDD-commit` |
| Driver banner | `1.1.0_YYYYMMDD-commit` |

The date is the UTC commit date. The revision comes from the Marvell checkout, independently of the upstream version. Set MODULE_VERSION consistently in both Xcode configurations. The Release ZIP contains the driver, installation guide, license and third-party notices.

Intel controller sources, firmware and fw_gen are excluded. The package verifier checks the sole PCI ID, driver classes, firmware bytes, revision marker and the dependency set each target declares. The build compares all exported symbols with Kext.exports.

## V1.0.0 · Monterey

Use macOS Monterey, Xcode 14.2 and Python 3. Start from a clean checkout of the Marvell source.

`main` contains post-V1.0.0 source refactoring that is not part of the published V1.0.0 package. Use tag `V1.0.0` to reproduce the published driver.

The V1.0.0 ZIP contains the driver tested on a Surface Pro 4. Its build marker is `_20261218-7eb795903`. The release tag adds documentation and updates the packaged `README.txt`. The executable and `Info.plist` are unchanged.

To reproduce the driver marker, run `git switch --detach 7eb795903` before building. For the updated package guide, render `scripts/README.in` from the V1.0.0 tag with that marker and version `1.0.0`. Building directly from the tag uses the tag commit’s own marker.

```sh
git clone --depth 1 --filter=blob:none --sparse --branch v2.2.0 https://github.com/OpenIntelWireless/itlwm ~/p4-itlwm
git -C ~/p4-itlwm sparse-checkout set include/Airport include/HAL itl80211
git clone https://github.com/acidanthera/MacKernelSDK.git ~/p4-itlwm/MacKernelSDK
git -C ~/p4-itlwm/MacKernelSDK checkout --detach 3f750085caa17ec3a7880f11c11bf4f48cd6a164
bash scripts/build.sh ~/p4-itlwm
```

Use a new path if the upstream folder already exists. The only target on that tag is AirportMarvell-Monterey.
