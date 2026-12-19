# V1.0.0 · AirportMarvell for macOS Monterey

V1.0.0 improves switching between WPA2 networks and keeps the Wi-Fi menu responsive during downloads. On a Surface Pro 4, the driver switched from a personal network to a saved enterprise network and completed all five HTTPS requests over Wi-Fi.

## Download

| System | Release asset |
|---|---|
| macOS 12 Monterey · x86_64 | `AirportMarvell-88W8897-macOS12-Monterey-20261218-V1.0.0-Release.zip` |

[Source and build instructions](../BUILD_INFO.md) · [Changelog](../CHANGELOG.md)

## Current implementation

AirportMarvell brings native macOS Wi-Fi to the PCIe Marvell AVASTAR 88W8897 (`11ab:2b38`). WPA2-Personal and WPA2-Enterprise use CCMP. macOS manages enterprise credentials and certificate validation.

## V1.0.0 changes

- **Network switching** — Cancel superseded joins, retire the original access point and time out stalled authentication sessions.
- **Block Ack** — Track negotiation and retries per peer and traffic identifier. Handle transmit and receive teardown independently, including timeouts and failed requests.
- **Traffic recovery** — Distinguish a stalled DMA ring from one-way traffic and a quiet receiver. Record where received frames were dropped.
- **Scanning** — Return cached networks during sustained traffic and resume firmware scans when traffic subsides. Discard stale results when a request expires.
- **Installation** — OpenCore loads `AirportMarvell.kext` under its own identifier, `com.xiufeng-dev.AirportMarvell`. The driver uses the card’s hardware address.

## On hardware so far

Surface Pro 4 · macOS Monterey 12.7.6 · OpenCore 1.0.8

| Test | Observation |
|---|---|
| Boot and WPA2-Personal | OpenCore loaded the driver. DHCP and gateway connectivity worked. |
| Single transfer | 32 MiB each way, 68.39 Mbps down and 217.07 Mbps up. |
| Sustained downloads | Six concurrent downloads completed 333 of 333 requests in 60 seconds (1,332 MiB, 186.23 Mbps combined). All three scans returned cached lists. Firmware scanning resumed when traffic eased. |
| Block Ack | No TX BA protection trips. One DELBA completed with no failures or pending requests. |
| Switch to WPA2-Enterprise | CoreWLAN joined a saved network, completed 802.1X and key installation, and obtained a DHCP lease. All five Wi-Fi-bound HTTPS requests returned HTTP 200. Gateway ping received no reply, so the full connectivity check did not pass. |

One disconnect command returned late during a Wi-Fi power cycle. The driver recovered automatically. Three frames were dropped while the interface was down. Sleep/wake cycles, extended use and simultaneous operation with an Intel card remain untested on this build.

WPA3-SAE, mandatory PMF, TKIP group keys and AWDL are unsupported.

## Sources and credits

- [OpenIntelWireless/itlwm](https://github.com/OpenIntelWireless/itlwm/tree/v2.2.0) provides the native Wi-Fi integration.
- [Linux mwifiex](https://github.com/torvalds/linux/tree/master/drivers/net/wireless/marvell/mwifiex) provides the hardware reference.
- [Eric-AirportItlwm](https://github.com/Ersiter/Eric-AirportItlwm) inspired the build identifier and release layout.
- Thanks to Eric Chan ([Ersiter](https://github.com/Ersiter)) for macOS interface guidance and development direction.

## Install and feedback

Back up a bootable EFI. When upgrading the former Marvell port, replace its `AirportItlwm.kext` entry and executable path. Leave genuine Intel drivers in place. Follow the [OpenCore instructions](../README.md#install) and read the included [firmware terms](../THIRD_PARTY_NOTICES.md). Keep only one matching driver enabled.

[Report issues](https://github.com/Xiufeng-dev/AirportMarvell/issues) with your hardware, macOS version and steps to reproduce. Remove network identifiers and credentials first.
