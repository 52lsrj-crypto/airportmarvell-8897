# Building V1.0.0

Use macOS Monterey, Xcode 14.2 and Python 3. Start from a clean checkout of the Marvell source.

`main` contains post-V1.0.0 source refactoring that is not part of the published V1.0.0 package. Use tag `V1.0.0` to reproduce the published driver; builds from `main` keep version `1.0.0` and carry their own commit marker.

The V1.0.0 ZIP contains the driver tested on a Surface Pro 4. Its build marker is `_20261218-7eb795903`. The release tag adds documentation and updates the packaged `README.txt`. The executable and `Info.plist` are unchanged.

To reproduce the driver marker, run `git switch --detach 7eb795903` before building. For the updated package guide, render `scripts/README.in` from the V1.0.0 tag with that marker and version `1.0.0`. Building directly from the tag uses the tag commit’s own marker.

```sh
git clone --depth 1 --filter=blob:none --sparse --branch v2.2.0 https://github.com/OpenIntelWireless/itlwm ~/p4-itlwm
git -C ~/p4-itlwm sparse-checkout set include/Airport include/HAL itl80211
git clone https://github.com/acidanthera/MacKernelSDK.git ~/p4-itlwm/MacKernelSDK
git -C ~/p4-itlwm/MacKernelSDK checkout --detach 3f750085caa17ec3a7880f11c11bf4f48cd6a164
bash scripts/build.sh ~/p4-itlwm
```

Use a new path if the upstream folder already exists. The script copies the shared HAL contract, network stack and Airport headers to a fresh temporary directory, applies the overlay, generates the firmware wrapper and builds AirportMarvell-Monterey for x86_64. It checks the HAL layout against the dSYM and verifies the archive before copying it to `release/`.

## Versioning

| Location | Format |
|---|---|
| Release | `V1.0.0` |
| CFBundleVersion and CFBundleShortVersionString | `1.0.0` |
| AirportMarvellBuild | `_YYYYMMDD-commit` |
| Driver banner | `1.0.0_YYYYMMDD-commit` |

The date is the UTC commit date. The revision comes from the Marvell checkout, independently of the upstream version. Set MODULE_VERSION consistently in both Xcode configurations. The Release ZIP contains the driver, installation guide, license and third-party notices.

The only target is AirportMarvell-Monterey. Intel controller sources, firmware and fw_gen are excluded. The package verifier checks the sole PCI ID, driver classes, firmware bytes and revision marker. The build compares all exported symbols with Kext.exports.
