<p align="center"><img src="Assets/Marvell8897.svg" width="160" alt="Marvell 88W8897"></p>

<h1 align="center">AirportMarvell</h1>
<p align="center"><b>Use the Marvell AVASTAR 88W8897 from the native macOS Wi-Fi menu.</b><br>
Surface Pro 4 · macOS Monterey 12.7.6 · x86_64</p>

<p align="center">
  <a href="https://github.com/Xiufeng-dev/AirportMarvell/releases/tag/V1.0.0"><img src="https://img.shields.io/badge/version-V1.0.0-176ca3" alt="V1.0.0"></a>
  <img src="https://img.shields.io/badge/PCIe-11ab%3A2b38-146c66" alt="PCIe 11ab:2b38">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-GPL--2.0--only-43536a" alt="GPL-2.0-only"></a>
</p>

<p align="center"><a href="README.zh-CN.md">简体中文</a></p>

---

[V1.0.0](https://github.com/Xiufeng-dev/AirportMarvell/releases/tag/V1.0.0) adds WPA2-Enterprise and OpenCore installation. This Release build passed clean compilation and HAL layout checks. Hardware observations below come from earlier builds on one Surface Pro 4 running Monterey 12.7.6.

## What works

| Feature | Build | Observation |
|---|---|---|
| WPA2-Enterprise · CCMP | LINK40 | ✅ Authentication, DHCP and interface-bound HTTPS succeeded. Gateway ping received no reply. |
| WPA2-Personal · CCMP | fix20 | ✅ The system key completed the four-way handshake. DHCP and HTTP worked. |
| Connected scanning | MAIN37 | ✅ Three scans completed while connected. |
| 802.11ac | LINK40 | 🧪 VHT40 reported 360 and 400 Mbps transmit rates. These are PHY rates. |
| Sleep and wake | fix19 | 🧪 One cycle restored connectivity. Repeated cycles remain untested. |

V1.0.0 still needs boot and sustained traffic tests. WPA3-SAE, mandatory PMF and TKIP group keys are unsupported.

## Supported cards

| Device | Card | PCI ID | HAL / firmware |
|---|---|---|---|
| Surface Pro 4 | AVASTAR 88W8897 | `11ab:2b38` | `hal_mw8897` / `pcie8897_uapsta.bin` |

## Install

The bundle ID is `com.xiufeng-dev.AirportMarvell`. Only `11ab:2b38` matches. When migrating from the previous Marvell port, replace its `AirportItlwm.kext` entry and executable path. Keep genuine Intel drivers separate. Both injection orders passed offline prelink tests with each Intel v2.2.0 driver. Simultaneous operation on two cards remains untested.

1. Extract the [Monterey Release](https://github.com/Xiufeng-dev/AirportMarvell/releases/tag/V1.0.0). Back up a bootable EFI and keep a recovery connection. Remove any legacy AuxKC installation using its rollback instructions.
2. Copy `AirportMarvell.kext` to `EFI/OC/Kexts`. Enable one **Kernel → Add** entry with `Contents/MacOS/AirportMarvell` and `Contents/Info.plist`. Disable competing drivers.
3. Validate with the matching `ocvalidate` and reboot. If startup fails, boot the backup EFI and restore both the kext and configuration.

## Continuity

AWDL, AirDrop and Handoff are unsupported.

## Reporting a problem

[Open an issue](https://github.com/Xiufeng-dev/AirportMarvell/issues) with your model, macOS version, package version and steps to reproduce. Remove SSIDs, addresses, usernames and credentials from logs.

## Build

Use Xcode 14.2 and [itlwm v2.2.0 with MacKernelSDK](BUILD_INFO.md). The script builds in a fresh directory and verifies the HAL layout and ZIP.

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

## License

Project code uses [GPL-2.0-only](LICENSE). Upstream notices remain in place. [Marvell firmware terms](THIRD_PARTY_NOTICES.md) permit binary redistribution for Marvell silicon only.
