# fix20 · WPA2-Personal on Monterey

fix20 corrects the handling of empty association keys. After reboot, one Surface Pro 4 running macOS 12.7.6 joined a 5 GHz network using the system PMK, obtained a DHCP lease and received HTTP 200.

## Download

| System | Experimental package | Revision |
|---|---|---|
| Monterey 12.7.6 · x86_64 | [Marvell8897AirportItlwm-fix20.zip](https://github.com/Xiufeng-dev/Marvell8897AirportItlwm/releases/tag/fix20) | 2026-12-10 · includes `install.sh` |

Build `fix20` · [Build guide](../BUILD_INFO.md) · [Package history](RELEASES.md)

## Current implementation

Only WPA2-Personal with CCMP is implemented; WPA3-SAE, networks requiring PMF/802.11w, TKIP group ciphers and 802.1X/enterprise authentication are not supported. These results are from one machine and do not establish long-term stability or compatibility with other hardware or macOS releases.

## fix20 fixes

- **Installer · December 10** — The repack adds backup and installation checks with the same driver binary. Manual installation now removes the old bundle before copying and omits `-z` to preserve approval checks.
- **WPA2 · December 7** — The driver now treats the association key from airportd as a PMK only when `key_len` is 32 bytes. An empty or other-length key clears the PSK flag and falls back to the PSK file or boot-arg, and an all-zero system PMK is ignored. Previously the empty buffer was used as the PMK, the AP rejected the resulting msg2, msg3 never arrived, and DHCP could not start.

**On hardware** · The system key completed the four-way handshake after reboot. All three gateway pings returned. Long-term stability remains unverified.

## Sources and credits

- [OpenIntelWireless/itlwm v2.2.0](https://github.com/OpenIntelWireless/itlwm/tree/v2.2.0) provides the AirportItlwm integration.
- [Linux mwifiex](https://github.com/torvalds/linux/tree/master/drivers/net/wireless/marvell/mwifiex) documents the Marvell data path.
- [Marvell firmware](../THIRD_PARTY_NOTICES.md) is restricted to Marvell silicon. The archive includes its notice, bilingual instructions and changelog.

## Install and feedback

Read the bundled rollback instructions first. Follow the [fix20 installation steps](https://github.com/Xiufeng-dev/Marvell8897AirportItlwm/releases/tag/fix20) using the repack above. Keep only one matching driver active. For recovery use the backup created by the installer. Include the package revision in [an anonymized report](../README.md#reporting-a-problem).
