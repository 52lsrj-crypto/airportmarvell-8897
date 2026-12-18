# Building V1.0.0

Use macOS Monterey, Xcode 14.2 and Python 3. Start from a clean checkout of the Marvell source. The [source revision used for the V1.0.0 binary](https://github.com/Xiufeng-dev/Marvell8897AirportItlwm/tree/526c9b863afd8b82f670c0e6434a572bdc92a2c4) contains all build inputs. The release tag adds documentation. To reproduce the original build marker, check out that source revision before running the script.

```sh
git clone --depth 1 --branch v2.2.0 --recurse-submodules https://github.com/OpenIntelWireless/itlwm ~/p4-itlwm
bash scripts/build.sh ~/p4-itlwm
```

Use a new path if the upstream folder already exists. The script copies the upstream tree to a fresh temporary directory, applies the overlay, generates the firmware wrapper and builds AirportItlwm-Monterey for x86_64. It checks the HAL layout against the dSYM and verifies the archive before copying it to `release/`.

## Versioning

| Location | Format |
|---|---|
| Release | `V1.0.0` |
| CFBundleVersion and CFBundleShortVersionString | `1.0.0` |
| AirportItlwmBuild | `_YYYYMMDD-commit` |
| Driver banner | `1.0.0_YYYYMMDD-commit` |

The date is the UTC commit date. The revision comes from the Marvell checkout, independently of the upstream version. Set MODULE_VERSION consistently in both Xcode configurations. The Release ZIP contains the driver, installation guide, license and third-party notices.
