# V1.1.0 · AirportMarvell for macOS 12–26

V1.1.0 ships one driver per system range. Install only the build that matches the Darwin range; the macOS 14, 15 and 26 builds use the `IO80211Family` and `IOSkywalkFamily` stack instead of `IO80211FamilyLegacy` and are not interchangeable with the 12 and 13 ones.

## Download

| System | Darwin range | Release asset |
|---|---|---|
| macOS 12 Monterey · x86_64 | 21.0.0–21.99.99 | `AirportMarvell-88W8897-macOS12-Monterey-20261221-V1.1.0-Release.zip` |
| macOS 13 Ventura · x86_64 | 22.0.0–22.99.99 | `AirportMarvell-88W8897-macOS13-Ventura-20261221-V1.1.0-Release.zip` |
| macOS 14.0–14.3 Sonoma · x86_64 | 23.0.0–23.3.99 | `AirportMarvell-88W8897-macOS14.0-Sonoma-20261221-V1.1.0-Release.zip` |
| macOS 14.4+ Sonoma · x86_64 | 23.4.0–23.99.99 | `AirportMarvell-88W8897-macOS14.4-Sonoma-20261221-V1.1.0-Release.zip` |
| macOS 15.2+ Sequoia · x86_64 | 24.2.0–24.99.99 | `AirportMarvell-88W8897-macOS15.2-Sequoia-20261221-V1.1.0-Release.zip` |
| macOS 26 Tahoe · x86_64 | 25.0.0–25.99.99 | `AirportMarvell-88W8897-macOS26-Tahoe-20261221-V1.1.0-Release.zip` |

[Source and build instructions](../BUILD_INFO.md) · [Changelog](../CHANGELOG.md)

## Current implementation

AirportMarvell brings native macOS Wi-Fi to the PCIe Marvell AVASTAR 88W8897 (`11ab:2b38`). WPA2-Personal and WPA2-Enterprise use CCMP. macOS manages enterprise credentials and certificate validation.

## V1.1.0 changes

- **Per-system builds** — Six targets replace the single Monterey one, each with its own sources phase, Info.plist and Darwin range.
- **macOS 14, 15 and 26 front end** — The V2 controller, Skywalk interface, BSD Ethernet interface and PCI wrapper come from the laobamac itlwm fork. macOS 15.2 and 26 add the WCL layer and the DMA arena. The 88W8897 HAL is shared by every target and unchanged.
- **Build toolchain** — Xcode 26.6 with the macOS 26.5 SDK. The Xcode 14.2 path for V1.0.0 is unchanged.
- **OpenCore** — Add one `Kernel > Add` entry per build with non-overlapping `MinKernel` and `MaxKernel`, and a distinct `BundlePath` per build.

## Test status

| Build | Status |
|---|---|
| macOS 12 Monterey | Built with Xcode 26.6. Controller and interface vtables match the released V1.0.0 binary slot for slot, imports are identical at 734 symbols, and all 45 controller and 4 interface overrides bind to the same methods in the shipping `IO80211FamilyLegacy` image. Not re-run on hardware since the rebuild. |
| macOS 13 Ventura | Build, layout, symbol and package checks only. |
| macOS 14.0 / 14.4 Sonoma | Build, layout, symbol and package checks only. |
| macOS 15.2 Sequoia | Build, layout, symbol and package checks only. |
| macOS 26 Tahoe | Build, layout, symbol and package checks, plus a slot-by-slot comparison against the shipping macOS 26 kernel collection: 48 controller and 205 Skywalk overrides bind to the same methods, and the three vtables match the upstream Tahoe build exactly. Not loaded on hardware. |

## On hardware so far

Surface Pro 4 · macOS Monterey 12.7.6 · OpenCore 1.0.8 · V1.0.0

| Test | Observation |
|---|---|
| Boot and WPA2-Personal | OpenCore loaded the driver. DHCP and gateway connectivity worked. |
| Single transfer | 32 MiB each way, 68.39 Mbps down and 217.07 Mbps up. |
| Sustained downloads | Six concurrent downloads completed 333 of 333 requests in 60 seconds (1,332 MiB, 186.23 Mbps combined). All three scans returned cached lists. Firmware scanning resumed when traffic eased. |
| Block Ack | No TX BA protection trips. One DELBA completed with no failures or pending requests. |
| Switch to WPA2-Enterprise | CoreWLAN joined a saved network, completed 802.1X and key installation, and obtained a DHCP lease. All five Wi-Fi-bound HTTPS requests returned HTTP 200. Gateway ping received no reply, so the full connectivity check did not pass. |

One disconnect command returned late during a Wi-Fi power cycle. The driver recovered automatically. Three frames were dropped while the interface was down. Sleep/wake cycles, extended use and simultaneous operation with an Intel card remain untested.

WPA3-SAE, mandatory PMF, TKIP group keys and AWDL are unsupported.

## Sources and credits

- [OpenIntelWireless/itlwm](https://github.com/OpenIntelWireless/itlwm/tree/v2.2.0) provides the native Wi-Fi integration for macOS 12 and 13.
- [laobamac/itlwm](https://github.com/laobamac/itlwm) provides the V2 front end, the WCL layer and the per-system ABI headers for macOS 14, 15 and 26.
- [Linux mwifiex](https://github.com/torvalds/linux/tree/master/drivers/net/wireless/marvell/mwifiex) provides the hardware reference.
- [Eric-AirportItlwm](https://github.com/Ersiter/Eric-AirportItlwm) inspired the build identifier and release layout.
- Thanks to Eric Chan ([Ersiter](https://github.com/Ersiter)) for macOS interface guidance and development direction.

## Install and feedback

Back up a bootable EFI. When upgrading the former Marvell port, replace its `AirportItlwm.kext` entry and executable path. Leave genuine Intel drivers in place. Follow the [OpenCore instructions](../README.md#install) and read the included [firmware terms](../THIRD_PARTY_NOTICES.md). Keep only one matching driver enabled.

[Report issues](https://github.com/Xiufeng-dev/AirportMarvell/issues) with your hardware, macOS version and steps to reproduce. Remove network identifiers and credentials first.
