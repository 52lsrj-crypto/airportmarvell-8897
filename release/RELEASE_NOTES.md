# V1.0.0 · AirportMarvell · WPA2-Enterprise on Monterey

V1.0.0 brings WPA2-Enterprise to the native macOS Wi-Fi menu and moves installation to OpenCore. On a Surface Pro 4 running Monterey 12.7.6, the earlier LINK40 build authenticated, obtained a DHCP lease and completed HTTPS requests over Wi-Fi.

## Download

| System | Release |
|---|---|
| macOS 12 Monterey · x86_64 | [AirportMarvell-88W8897-macOS12-Monterey-20261218-V1.0.0-Release.zip](https://github.com/Xiufeng-dev/AirportMarvell/releases/download/V1.0.0/AirportMarvell-88W8897-macOS12-Monterey-20261218-V1.0.0-Release.zip) |

[Source and build instructions](../BUILD_INFO.md) · [Changelog](../CHANGELOG.md)

Build `_20261218-8b0395aa3` · ZIP SHA-256 `e50c184afc5113dba8fbd14f4c70317823ebbd385e7a8012747e07a4d0d7eafd`

## Current implementation

AirportMarvell matches only 88W8897. Its identifier is `com.xiufeng-dev.AirportMarvell`. The Monterey BootKC prelinked successfully with each of AirportItlwm and itlwm v2.2.0 in both orders. Dual-card runtime testing remains pending.


- **Wi-Fi** — AirportMarvell connects the macOS network stack to the 88W8897 PCIe firmware.
- **WPA2** — macOS handles enterprise credentials and certificate checks. The driver also supports WPA2-Personal. Both paths require CCMP.

## V1.0.0 changes

- **Identity** — The controller and network interface use the hardware address reported by the card.
- **Link information** — The driver reports channel width and firmware rate samples separately.
- **Installation** — OpenCore injects one AirportMarvell.kext. The old AuxKC installer is retired.
- **Build information** — The driver banner and Info.plist identify the same source revision.

**On hardware so far** · LINK40 reported VHT40 transmit rates of 360 and 400 Mbps. Gateway ping went unanswered despite successful HTTPS. The V1.0.0 binary passed build and layout checks. Boot, sleep and sustained traffic tests remain pending for this binary.

## Sources and credits

- [OpenIntelWireless/itlwm](https://github.com/OpenIntelWireless/itlwm/tree/v2.2.0) provides the native Wi-Fi integration.
- [Linux mwifiex](https://github.com/torvalds/linux/tree/master/drivers/net/wireless/marvell/mwifiex) provides the hardware reference.
- [Eric-AirportItlwm](https://github.com/Ersiter/Eric-AirportItlwm) inspired the build identifier and release layout.

## Install and feedback

Back up a bootable EFI. Follow the [OpenCore instructions](../README.md#install) and read the included [firmware terms](../THIRD_PARTY_NOTICES.md). Keep only one matching driver enabled.

[Report issues](https://github.com/Xiufeng-dev/AirportMarvell/issues) with your hardware, macOS version and steps to reproduce. Remove network identifiers and credentials first.
