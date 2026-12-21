<p align="center"><img src="Assets/Marvell8897.svg" width="160" alt="Marvell 88W8897"></p>

<h1 align="center">AirportMarvell</h1>
<p align="center"><b>Use the Marvell AVASTAR 88W8897 from the native macOS Wi-Fi menu.</b><br>
Surface Pro 4 · macOS 12–26 · x86_64</p>

<p align="center">
  <a href="release/RELEASE_NOTES.md"><img src="https://img.shields.io/badge/version-V1.1.0-176ca3" alt="V1.1.0"></a>
  <img src="https://img.shields.io/badge/PCIe-11ab%3A2b38-146c66" alt="PCIe 11ab:2b38">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-GPL--2.0--only-43536a" alt="GPL-2.0-only"></a>
</p>

<p align="center"><a href="README.zh-CN.md">简体中文</a></p>

---

[V1.1.0](release/RELEASE_NOTES.md) ships one build per system range: macOS 12, 13, 14.0, 14.4, 15.2 and 26. Install only the build that matches your Darwin range.

| System | Darwin range | Status |
|---|---|---|
| macOS 12 Monterey | 21.0.0–21.99.99 | Tested on a Surface Pro 4 with V1.0.0; V1.1.0 matches it slot for slot |
| macOS 13 Ventura | 22.0.0–22.99.99 | Built and checked offline |
| macOS 14.0–14.3 Sonoma | 23.0.0–23.3.99 | Built and checked offline |
| macOS 14.4+ Sonoma | 23.4.0–23.99.99 | Built and checked offline |
| macOS 15.2+ Sequoia | 24.2.0–24.99.99 | Built and checked offline |
| macOS 26 Tahoe | 25.0.0–25.99.99 | Built, and checked against the shipping macOS 26 kernel collection |

## Tested on Surface Pro 4

V1.0.0 booted through OpenCore 1.0.8 on macOS Monterey 12.7.6. Both WPA2 networks used CCMP.

| Test | Result |
|---|---|
| WPA2-Personal | The adapter obtained a DHCP lease and reached the gateway. |
| Switch to WPA2-Enterprise | CoreWLAN joined the saved network. 802.1X authentication, key installation and DHCP succeeded. All 5 HTTPS requests over Wi-Fi returned HTTP 200. The gateway did not reply to ping. |
| Single transfer | A 32 MiB transfer in each direction measured 68.39 Mbps down and 217.07 Mbps up. |
| Six concurrent downloads | All 333 transfers of 4 MiB completed in 60 seconds, averaging 186.23 Mbps in total. TX Block Ack protection never triggered. |
| Scanning under load | All three requests returned cached networks. Firmware scanning resumed after traffic subsided. |

One delayed disconnect command recovered automatically during a Wi-Fi power cycle. Sleep/wake cycles and long-term stability remain untested on this build.

WPA3-SAE, mandatory PMF and TKIP group keys are unsupported.

## Supported cards

| Device | Card | PCI ID | HAL / firmware |
|---|---|---|---|
| Surface Pro 4 | AVASTAR 88W8897 | `11ab:2b38` | `hal_mw8897` / `pcie8897_uapsta.bin` |

## Install

The bundle ID is `com.xiufeng-dev.AirportMarvell`. Only `11ab:2b38` matches. When migrating from the previous Marvell port, replace its `AirportItlwm.kext` entry and executable path. Keep genuine Intel drivers separate. An earlier build passed offline prelink tests with each Intel v2.2.0 driver in both injection orders. Simultaneous operation on two cards remains untested.

1. Extract the ZIP for your system from the [release notes](release/RELEASE_NOTES.md). Back up a bootable EFI and keep a recovery connection. Remove any legacy AuxKC installation using its rollback instructions.
2. Copy `AirportMarvell.kext` to `EFI/OC/Kexts`. Enable one **Kernel → Add** entry with `Contents/MacOS/AirportMarvell`, `Contents/Info.plist` and the `MinKernel` / `MaxKernel` range printed in the package `README.txt`. Disable competing drivers.
3. Validate with the matching `ocvalidate` and reboot. If startup fails, boot the backup EFI and restore both the kext and configuration.

Keep only one build in `Kexts` per entry. The 14 and 15 builds depend on `IO80211Family` and `IOSkywalkFamily`; the 12 and 13 builds depend on `IO80211FamilyLegacy`. Mixing them on one system will not load.

## Continuity

AWDL, AirDrop and Handoff are unsupported.

## Reporting a problem

[Open an issue](https://github.com/Xiufeng-dev/AirportMarvell/issues) with your model, macOS version, package version and steps to reproduce. Remove SSIDs, addresses, usernames and credentials from logs.

## Build

Use Xcode 26.6, [itlwm v2.2.0 for macOS 12 and 13, laobamac/itlwm for macOS 14, 15 and 26, and MacKernelSDK](BUILD_INFO.md). `AM_TARGET` selects the build. The script builds in a fresh directory and verifies the HAL layout and ZIP. Xcode 14.2 still reproduces V1.0.0 from its tag.

```sh
bash scripts/build.sh ~/p4-itlwm
```

## Lineage

AirportItlwm supplies the native Wi-Fi interface. The Marvell backend handles PCIe, firmware commands and WPA2.

<details>
<summary>Prior work and the scope of the native Wi-Fi claim</summary>

As of **2026-12-03**, our search of publicly indexed projects found no earlier hardware-tested 88W8897 implementation for macOS that exposes the adapter through the native Wi-Fi/AirPort interface. On that limited basis, this is, to our knowledge, the **first publicly documented and hardware-tested native Wi-Fi/AirPort implementation we found for the 88W8897**. This is not a claim to be the first macOS driver of any kind, and it cannot rule out private, unindexed, or unpublished work.

One related project, [samjay22/MarvellW8897](https://github.com/samjay22/MarvellW8897), reports WPA2 association, DHCP, and packet traffic in macOS Sequoia Recovery. Its README describes an `IOEthernetController`-style interface, says native Wi-Fi menu integration remains open work, and notes that installed macOS operation is not yet verified. It is a separate 88W8897 bring-up effort using a different interface path.

</details>

## Credits

- [OpenIntelWireless/itlwm v2.2.0](https://github.com/OpenIntelWireless/itlwm/tree/v2.2.0) · IO80211Controller / itl80211
- [Linux mwifiex](https://github.com/torvalds/linux/tree/master/drivers/net/wireless/marvell/mwifiex) · Firmware protocol and data path

## Acknowledgements

- Eric Chan ([Ersiter](https://github.com/Ersiter), [Eric-AirportItlwm](https://github.com/Ersiter/Eric-AirportItlwm)) · macOS interface guidance and development direction

## License

Project code uses [GPL-2.0-only](LICENSE). Upstream notices remain in place. [Marvell firmware terms](THIRD_PARTY_NOTICES.md) permit binary redistribution for Marvell silicon only.
