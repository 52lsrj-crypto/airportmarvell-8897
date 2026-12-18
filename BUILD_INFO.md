# Building V1.0.0

Use macOS Monterey, Xcode 14.2 and Python 3. Start from a clean checkout of the Marvell source. The [source revision used for the V1.0.0 binary](https://github.com/Xiufeng-dev/AirportMarvell/tree/8b0395aa3104179b988a6db40f85bd8e24ca4856) contains all build inputs. The release tag adds documentation. To reproduce the original build marker, check out that source revision before running the script.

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
