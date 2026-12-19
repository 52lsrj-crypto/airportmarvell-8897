# Changelog

## Unreleased

- Split the 88W8897 HAL into per-subsystem translation units under `hal_mw8897/` and compile the WPA units independently in the Xcode project.
- Scope net80211 callbacks, scan scratch buffers, freeze snapshots, WPA credentials and Enterprise queues to each adapter.
- Remove duplicate join BSS matching and network identity and IE dumps.

## V1.0.0 · 2026-12-19

- Separate the Marvell driver identity, PCI match, registered classes and exported symbols. Remove the Intel firmware generator and hardware backends.
- Support WPA2-Enterprise with CCMP through the macOS supplicant.
- Use the hardware address across the controller and network interface.
- Report firmware rate samples and serve cached scan results under sustained load. Expire stale requests and resume firmware scans when idle.
- Cancel superseded joins and retire the original peer before switching networks. Bound enterprise authentication timeouts.
- Track Block Ack replacement and retries per peer and traffic identifier. Handle DELBA completion and failure in each direction.
- Separate DMA stalls from receive silence during one-way traffic and count receive drops by processing stage.
- Install through OpenCore and identify each build by its source revision.

See the [release notes](release/RELEASE_NOTES.md) for hardware evidence and outstanding tests.

## fix20 · 2026-12-07

### Summary

Fix WPA2 key entry for the Marvell 88W8897. The driver copied 32 bytes from airportd's `ad_key` and marked them as a PMK without checking `key_len`. A preliminary association, or a join with no keychain entry for the SSID, delivers an empty buffer; the HAL then answered the AP's msg1 with an all-zero PMK, the msg2 MIC was rejected, msg3 never arrived, and DHCP could not start.

### Changes

- Accept `ad_key` only when `key_len == 32`; otherwise clear `IEEE80211_F_PSK` and `ic_psk` so the HAL falls back to the PSK file or boot-arg.
- Ignore an all-zero system PMK even when the flag is set, and log it.
- Keep passphrases (8–63 bytes) on the PSK-file/boot-arg path, where PBKDF2 over the SSID derives the PMK.

### Validation recorded by the project

- On one Surface Pro 4 running macOS 12.7.6, the rebooted system associated on 5 GHz and completed the handshake with the system key: `wpa.src=3`, `msg1=1`, `msg2ok=2`, `msg3=1`, `keyptk=0`, `keygtk=0`, `installed=1`.
- `port.open=1`, `cmd.timeouts=0`, `link.datalost=0`; DHCP BOUND, gateway ping 3/3, HTTP 200.

These results are from one machine and do not establish compatibility or long-term stability on other systems. The notes omit private addresses, SSIDs and credential values.

### Package update (2026-12-10)

The package was repacked with the same kext binary and a corrected installer:

- `install.sh` backs up an existing bundle, installs it, waits for the privacy approval, commits the auxiliary collection and offers to reboot.
- The manual commands now remove the old bundle first. `cp -R` over an existing bundle nested the new kext inside it, so the old binary kept loading.
- `kmutil load -p` no longer uses `-z`; that flag skipped the approval check.
- Quarantine is cleared and the executable bit is set explicitly.
- Rollback uses the script's own backup directory instead of a developer path.

See the fix20 ZIP's README for installation, verification and rollback commands.

## fix19 · 2026-11-24

### Summary

Fix the RX ring rollover-phase encoding for the Marvell 88W8897 PCIe data path. The firmware and host use opposite rollover phases when the ring is empty. The previous host-side equality check treated the initial empty ring as non-empty and consumed zero-length descriptors, which could leave the receive ring running in the wrong phase.

### Changes

- Use the mwifiex-style not-empty predicate in `hwPollRx()`.
- Publish the opposite-phase empty value in `mwRxNudge()` and `mwRxResync()`.
- Keep RX draining bounded to a fixed maximum of 32 descriptors per service pass.

### Validation recorded by the project

- A 45-minute single-stream test completed without an observed RX stall.
- A one-hour local HTTP load recorded 7,157,879 RX frames at approximately 2.5–2.7 MB/s, with no observed RX stall.
- Sleep testing was not performed.

These results are from one Surface Pro 4 running macOS 12.7.6 and do not establish compatibility or long-term stability on other systems.

See the fix19 ZIP's README for the installation and rollback commands.
