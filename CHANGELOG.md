# Changelog

## V1.1.0 · 2026-12-21

- Build one driver per system range instead of one for Monterey: `AirportMarvell-Monterey`, `-Ventura`, `-Sonoma14.0`, `-Sonoma14.4`, `-Sequoia` and `-Tahoe`. Each target has its own sources phase, Info.plist and output directory.
- Build with Xcode 26.6 and the macOS 26.5 SDK. `scripts/build.sh` selects the target through `AM_TARGET`; the Xcode 14.2 path for V1.0.0 is unchanged.
- Add the V2 front end for macOS 14, 15 and 26: `AirportMarvellV2`, `AirportMarvellSkywalkInterface`, `AirportMarvellEthernetInterface` and `IOPCIEDeviceWrapper`, taken from the laobamac itlwm fork with the Intel HAL replaced by `hal_mw8897`. macOS 15.2 and 26 add `WCL/` and the `ItlDma` arena under `AIRPORT_WCL` and `AIRPORT_VTD`.
- Provide the four HAL callbacks and defer interface publication to the firmware worker on the V2 front end, as the legacy front end already did.
- Accept hexadecimal immediates and `testb` guard reads in the layout gate; the Xcode 26 objdump output no longer matches the old decimal `cmpb` pattern.
- Compare overrides by demangled signature. `IO80211Controller` does not redeclare everything it inherits, so requiring the base class name reported false mismatches.
- Check the V2 front end and the Skywalk Info.plist in the static pre-flight gate.
- Read a class vtable out of a macOS kernel collection and compare the Tahoe build against the shipping macOS 26 image and against the upstream Tahoe build slot by slot.

Only the macOS 12 build has run on hardware. The 13, 14, 15 and 26 builds passed build, layout, symbol and package checks; the 26 build was also compared slot by slot against the shipping macOS 26 kernel collection. See the [release notes](release/RELEASE_NOTES.md).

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
